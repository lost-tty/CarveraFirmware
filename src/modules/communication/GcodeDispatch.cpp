/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "GcodeDispatch.h"

#include "libs/Kernel.h"
#include "libs/Logging.h"
#include "PlayerTask.h"
#include "libs/Settings.h"
#include "Robot.h"
#include "Conveyor.h"
#include "MachineTask.h"
#include "utils/Gcode.h"
#include "libs/SerialMessage.h"
#include "libs/StreamOutput.h"
#include "checksumm.h"
#include "Program.h"
#include "BlockActions.h"
#include "Script.h"

#include <cctype>
#include <cstdlib>
#include <cstring>

// RS274 execution order of the commands in one block
// Smoothie-specific M codes (OTHER_M) keep their traditional place after the motion
enum Rank : uint8_t { FEED_MODE, TOOL_CHANGE, SPINDLE, COOLANT, DWELL, PLANE, UNITS, CUTTER_COMP,
                      TOOL_OFFSET, WCS, PATH, STROKE, DISTANCE, RETRACT, NON_MODAL, MOTION, OTHER_M, STOP };

enum Flag : uint8_t {
    AXIS_WORDS = 1,   // takes the axis words itself, so it cannot share a block with a motion word
    NEEDS_HOMED = 2,  // probing, tool change and the ATC moves: refused on an unhomed machine
    WHEN_HALTED = 4,  // still runs while halted: status queries and things that turn stuff off
    DRAINS = 8,       // reads or sets where the machine is, so the queue has to be empty first
};

struct Class { uint8_t group; Rank rank; uint8_t flags; };  // group 0: may be combined freely

static bool is_command(const gcode::Word &w) { return w.letter == 'G' || w.letter == 'M'; }
static bool is_axis(char letter) { return strchr("XYZABC", letter) != nullptr; }
static bool is_move_word(char letter) { return strchr("XYZABCIJKRF", letter) != nullptr; }

static Class classify(const gcode::Word &w)
{
    unsigned n= w.value;
    if(w.letter == 'G') {
        if(n <= 3 || n == 73 || (n >= 80 && n <= 89)) return {1, MOTION, 0};
        if(n == 38) return {1, MOTION, uint8_t(NEEDS_HOMED | DRAINS)};
        switch(n) {
            case 4: return {0, DWELL, DRAINS};
            case 10: return {0, NON_MODAL, AXIS_WORDS};
            case 17: case 18: case 19: return {2, PLANE, 0};
            case 20: case 21: return {6, UNITS, 0};
            case 22: return {16, STROKE, AXIS_WORDS};
            case 23: return {16, STROKE, 0};
            case 28: return {0, NON_MODAL, uint8_t(AXIS_WORDS | DRAINS)};
            case 30: return {0, NON_MODAL, uint8_t(AXIS_WORDS | NEEDS_HOMED | DRAINS)};
            case 29: case 31: case 32: return {0, NON_MODAL, uint8_t(AXIS_WORDS | NEEDS_HOMED | DRAINS)};
            case 40: case 41: case 42: return {7, CUTTER_COMP, 0};
            case 43: case 49: return {8, TOOL_OFFSET, 0};
            case 52: return {0, NON_MODAL, uint8_t(AXIS_WORDS | DRAINS)};
            case 54: case 55: case 56: case 57: case 58: case 59: return {12, WCS, 0};
            case 61: case 64: return {13, PATH, 0};
            case 90: case 91: return {uint8_t(w.subcode == 0 ? 3 : 4), DISTANCE, 0};
            case 92: return {0, NON_MODAL, uint8_t((w.subcode == 0 ? AXIS_WORDS : 0) | DRAINS)};
            case 93: case 94: case 95: return {5, FEED_MODE, 0};
            case 98: case 99: return {10, RETRACT, 0};
        }
        return {0, NON_MODAL, 0};
    }
    switch(n) {
        case 0: case 1: case 60: return {14, STOP, 0};
        case 2: case 30: return {14, STOP, WHEN_HALTED};
        case 6: return {15, TOOL_CHANGE, NEEDS_HOMED};
        case 3: case 4: return {16, SPINDLE, 0};
        case 5: return {16, SPINDLE, WHEN_HALTED};
        case 7: case 8: return {0, COOLANT, 0};
        case 9: return {0, COOLANT, WHEN_HALTED};
        case 48: case 49: return {17, OTHER_M, 0};
        case 80: case 81: case 105: case 106: case 107: case 114: case 119: case 503: case 911:
            return {0, OTHER_M, WHEN_HALTED};
        case 491: case 495: case 496: return {0, OTHER_M, NEEDS_HOMED};
    }
    return {0, OTHER_M, 0};
}

// a cycle keeps the Z it started at
bool GcodeDispatch::set_modal_command(unsigned g)
{
    if(g >= 81 && g <= 89) {
        modal_cycle= g;
        return true;
    }
    if(g > 3)
        return false;

    modal_motion= g;
    modal_cycle= 0;
    return true;
}

// a mode setting: axis words next to it are a move in the modal motion (G90 X10), unlike settings M codes (M92 X80)
static bool is_modal_setting(Class c) {
    return c.rank != DWELL && c.rank != NON_MODAL && c.rank != OTHER_M && c.rank != STOP && c.rank != TOOL_CHANGE && c.rank != MOTION;
}

Module *GcodeDispatch::handlers = nullptr;

bool GcodeDispatch::run_mcode(Gcode &gcode)
{
    const McodeRegistry::Mcode *m= McodeRegistry::find(gcode.m(), gcode.subcode());
    if(m == nullptr) return false;

    uint8_t when= m->when & ~McodeRegistry::MID_JOB;
    if(m->when & McodeRegistry::MID_JOB)
        when= gcode.mark == 0 ? McodeRegistry::IMMEDIATE : McodeRegistry::ACTION;

    if(when == McodeRegistry::IMMEDIATE) {
        m->handler(m->owner, &gcode);
        return true;
    }

    // an ACTION waits for the moves written before it, a BARRIER for all of them
    MachineTask::Job job= when == McodeRegistry::ACTION ? hold_or_run : run_barrier;

    if(machine_task.on_task()) {
        job(gcode, machine_task.proof());
        return true;
    }

    gcode_dispatch.place(job, gcode);
    return true;
}

// The gcode to the machine task. Without a slot while nothing is halted, the line parks until
// one is free: a command of the player's is waiting behind it.
void GcodeDispatch::place(MachineTask::Job job, Gcode &gcode)
{
    if(machine_task.post(job, gcode))
        return;

    if(machine_task.is_halted()) {
        gcode.error_text= "machine busy";
        return;
    }
    parked= true;
}

// an empty queue has nothing to wait behind
void GcodeDispatch::hold_or_run(Gcode &gcode, OnMachine)
{
    const McodeRegistry::Mcode *m= McodeRegistry::find(gcode.m(), gcode.subcode());
    if(m == nullptr) return;
    if(THECONVEYOR.hold_action(m, gcode)) return;
    if(machine_task.is_halted()) return;
    m->handler(m->owner, &gcode);
}

void GcodeDispatch::run_barrier(Gcode &gcode, OnMachine on)
{
    const McodeRegistry::Mcode *m= McodeRegistry::find(gcode.m(), gcode.subcode());
    if(m == nullptr) return;
    if(!THECONVEYOR.wait_for_idle()) return;
    m->handler(m->owner, &gcode);
}

void GcodeDispatch::broadcast(Gcode &gcode, OnMachine)
{
    for (Module *m = handlers; m != nullptr; m = m->next_gcode_handler) m->on_gcode_received(&gcode);

    // the posting line has already returned, so the error is reported from here
    if(gcode.error_text.empty()) return;
    THEROBOT.flush_smoothing();
    printk("error:%s\n", gcode.error_text.c_str());
    if(!program.stop_after_queued(gcode.mark))
        program.stop();
}

// G4 and G92 read or set where the machine is, so the queue has to run out first
void GcodeDispatch::broadcast_drained(Gcode &gcode, OnMachine on)
{
    if(!THECONVEYOR.wait_for_idle()) return;
    broadcast(gcode, on);
}

void GcodeDispatch::run_gcode(Gcode &gcode, uint8_t flags)
{
    MachineTask::Job job= (flags & DRAINS) ? broadcast_drained : broadcast;

    if(!machine_task.on_task()) {
        place(job, gcode);
        return;
    }

    job(gcode, machine_task.proof());
}

void GcodeDispatch::add_handler(Module *module)
{
    module->next_gcode_handler = handlers;
    handlers = module;
}

void GcodeDispatch::cleanup()
{
    if(player_task.on_task()) {
        drop_buffered();
        return;
    }
    drop_pending= true;
    player_task.wake();
}

void GcodeDispatch::drain_pending()
{
    if(drop_pending) {
        drop_pending= false;
        drop_buffered();
    }
    if(end_pending) {
        end_pending= false;
        program_end();
    }
}

void GcodeDispatch::service()
{
    drain_pending();
    program.poll_fence();

    if(machine_task.full())
        return;

    // nothing overtakes a line that waits for the machine
    if(params.behind()) {
        if(!machine_task.idle())
            return;

        params.clear_behind();
    }

    if(!program.suspended() && (rest.for_room || rest.from != 0) && (rest.for_room || !program.in_sub())) {
        if(rest.for_drain && !machine_task.idle())
            return;

        size_t from= rest.from;
        rest.from= 0;
        rest.for_room= false;
        rest.for_drain= false;
        uint32_t mark= rest.plan.mark;
        if(!run(rest.plan, from) && mark != 0)
            program.refused(mark);

        player_task.wake();
        return;
    }
    if(buffered_n != 0 && program.yields()) {
        // run in place: this does not nest, but a halt inside the line may drop the queue
        uint8_t at= buffered_at;
        const Buffered &b= buffered[at];
        if(!run_line(SerialMessage{b.stream, b.text, 0, nullptr}) && params.behind())
            return;

        if(buffered_n != 0 && buffered_at == at)
            pop_buffered();
        player_task.wake();

        return;
    }
    SerialMessage &msg= program_line;
    msg.stream= &THEKERNEL->streams;
    msg.message.clear();
    msg.mark= 0;
    msg.params= nullptr;
    Program::Next next= program.step(msg);
    if(next == Program::MORE)
        player_task.wake();

    if(next != Program::LINE)
        return;

    if(run_line(msg)) {
        player_task.wake();
        return;
    }

    if(params.behind()) {
        program.park(msg);
    } else {
        program.refused(msg.mark);
    }
}

bool GcodeDispatch::buffer(const std::string &line, StreamOutput *stream, std::string &err)
{
    drain_pending();
    if(buffered_n >= BUFFER_LIMIT) {
        err= "busy, queue full, an abort clears it";
        return false;
    }
    Buffered &b= buffered[(buffered_at + buffered_n) % BUFFER_LIMIT];
    b.text= line;
    b.stream= stream;
    buffered_n++;
    return true;
}

void GcodeDispatch::init()
{
    Parameters::init();
    program_line.message.reserve(script::MAX_TEXT);
    modal_motion= 0;
    modal_cycle= 0;
    cycle_initial= 0;
    homed_check= true;

    ADD_MCODE(m500, 500, IMMEDIATE, GcodeDispatch::report_settings);
    ADD_MCODE(m503, 503, BESIDE_JOB, GcodeDispatch::report_settings);
    ADD_SUBCODE(m118, 118, 0, ACTION, GcodeDispatch::say);
}

// no module writes the config, so M500 has always only reported, like M503
void GcodeDispatch::report_settings(Gcode *)
{
    Settings::report_all();
}

// an error goes to every console; a line that waits is none
bool GcodeDispatch::fail(const char *msg)
{
    if(!params.behind())
        printk("error:%s\n", msg);

    return false;
}


bool GcodeDispatch::safe_while_running(const gcode::Words &words)
{
    bool found_one= false;
    for (const gcode::Word &w : words) {
        if(w.letter == 'G') return false;   // a G code moves the machine or changes how it moves
        if(w.letter != 'M') continue;

        const McodeRegistry::Mcode *m= McodeRegistry::find(w.value, w.subcode);
        if(m == nullptr || !(m->when & McodeRegistry::MID_JOB)) return false;
        found_one= true;
    }
    return found_one;
}

// $H: an alarm does not stand in the way of homing
void GcodeDispatch::home(StreamOutput *stream)
{
    machine_task.unlock(stream);
    run_mdi(SerialMessage{stream, "G28.2", 0, nullptr});
}

// lines safe beside a running program go at once, the rest is queued
void GcodeDispatch::run_mdi(const SerialMessage &msg)
{
    if(machine_task.is_jogging()) {
        printk("error:busy, jogging\r\n");
        return;
    }

    // no parameters: reading a machine one waits for the motion to finish
    const char *text= msg.message.c_str();
    gcode::skip_space(text);
    gcode::Line parsed;
    bool now= !script::is_control(text) && parsed.parse(text, nullptr)
              && safe_while_running(parsed.words());
    if(now) {
        run_line(msg);
        return;
    }
    if(!program.takes_console()) {
        printk("error:busy, a job or script is running\r\n");
        return;
    }
    std::string err;
    if(!buffer(msg.message, msg.stream, err))
        printk("error:%s\r\n", err.c_str());
}

bool GcodeDispatch::remap(const Gcode &gcode, std::string &err)
{
    const gcode::Word &c= gcode.command;
    if(c.letter == 0)
        return false;

    char sub[16];
    int n= snprintf(sub, sizeof(sub), "%c%u", c.letter, unsigned(c.value));
    if(c.subcode != 0)
        snprintf(sub + n, sizeof(sub) - n, ".%u", c.subcode);

    return program.remap(sub, gcode.get_words(), err);
}

bool GcodeDispatch::run_line(const SerialMessage &msg)
{
    const string &s= msg.message;

    size_t i= s.find_first_not_of(" \t");
    if(i == string::npos) {
        return true;
    }

    char c= s[i];
    if(c == '$' || (islower((unsigned char)c) && !script::is_control(s.c_str() + i))) return true; // simpleshell command

    size_t j= i;
    if(c == 'N') {
        j++;
        while(j < s.size() && isdigit(s[j])) j++;
        while(j < s.size() && s[j] == ' ') j++;
    }
    if(j < s.size() && s[j] == '#') return parameter_statement(s.c_str() + j);

    if(script::is_control(s.c_str() + j)) {
        if(machine_task.is_halted()) {
            printk("error:Alarm lock\n");
            return false;
        }
        std::string err;
        if(!program.call_line(s.substr(j), msg.stream, err))
            return fail(err.c_str());

        return true;
    }

    const gcode::ParamStore *store= msg.params != nullptr ? msg.params : &params;

    // M118 carries free text; M118.1 P#<n> prints "#<n> = <value>"
    if(s.size() - j >= 4 && memcmp(s.data() + j, "M118", 4) == 0) {
        bool sub1= s.size() - j >= 6 && s[j + 4] == '.' && s[j + 5] == '1'
                   && (j + 6 == s.size() || s[j + 6] == ' ' || s[j + 6] == '\t');
        bool sub0= j + 4 == s.size() || s[j + 4] == ' ' || s[j + 4] == '\t';
        if(sub0 || sub1) {
            if(machine_task.is_halted()) {
                printk("error:Alarm lock\n");
                return false;
            }
            if(sub1) {
                const char *p= s.c_str() + j + 6;
                while(*p == ' ' || *p == '\t') p++;
                if((*p == 'P' || *p == 'p') && p[1] == '#') {
                    char *end;
                    int n= strtol(p + 2, &end, 10);
                    if(end != p + 2) {
                        char buf[32];
                        snprintf(buf, sizeof(buf), "#%d = [#%d]", n, n);
                        return announce(buf, 0, msg.mark, store);
                    }
                }
                return fail("M118.1 needs P#<n>");
            }
            return announce(s, j + 4, msg.mark, store);
        }
    }

    gcode::Line parsed; // local: modules may dispatch console lines while a line executes
    if(!parsed.parse(s.c_str() + i, store))
        return fail(parsed.error_text().c_str());

    return execute(parsed.words(), msg.mark);
}

void GcodeDispatch::program_end()
{
    if(!player_task.on_task()) {
        end_pending= true;
        player_task.wake();
        return;
    }
    rest.from= 0;
    rest.for_room= false;
    rest.for_drain= false;
    params.clear_behind();
    modal_motion= 0;
    modal_cycle= 0;
    cycle_initial= 0;
}

static float wcs_z()
{
    Robot::wcs_t pos= THEROBOT.mcs2wcs(THEROBOT.get_axis_position());
    return THEROBOT.from_millimeters(std::get<Z_AXIS>(pos));
}

void GcodeDispatch::say(Gcode *gcode)
{
    printk("%s\r\n", gcode->text.c_str());
}

bool GcodeDispatch::announce(const string &line, size_t from, uint32_t mark,
                            const gcode::ParamStore *store)
{
    string out;
    while(from < line.size() && (line[from] == ' ' || line[from] == '\t')) from++;

    for (size_t i= from; i < line.size(); i++) {
        char c= line[i];
        if(c == ';' || c == '\r' || c == '\n') {
            break;
        }
        if(c == '(') {
            while(i < line.size() && line[i] != ')') i++;
            continue;
        }
        if(c == '[') {
            const char *p= line.c_str() + i;
            float v;
            string err;
            if(!gcode::operand(p, v, store, err))
                return fail(err.c_str());

            out+= plain_number(v);
            i= (p - line.c_str()) - 1;
            continue;
        }
        out+= c;
    }

    size_t end= out.find_last_not_of(" \t");
    if(end == string::npos) {
        out.clear();
    }else{
        out.erase(end + 1);
    }
    // to what a pending action can hold, so the length never depends on what is queued
    if(out.size() >= BlockActions::k_max_text) {
        out.erase(BlockActions::k_max_text - 1);
    }

    gcode::Words words;
    words.push_back(gcode::Word{.letter= 'M', .subcode= 0, .has_value= true, .value= 118.0F});
    Gcode gcode(words, 0, mark);
    gcode.text= out;
    run_mcode(gcode);
    parked= false;
    return true;
}

// "#n = expr" assigns, "#n" prints
bool GcodeDispatch::parameter_statement(const char *p)
{
    std::string err;
    if(strchr(p, '=') != nullptr) {
        if(!gcode::assign(p, params, err)) return fail(err.c_str());
    } else {
        char *end;
        int n= strtol(p + 1, &end, 10);
        float v;
        if(end == p + 1) return fail("bad parameter number");
        if(params.get(n, v)) printk("#%d = %.4f\r\n", n, v);
        else printk("#%d not set\r\n", n);
    }
    return true;
}

// M999 is the only way out of a halt, so it is handled before the alarm lock refuses everything else
GcodeDispatch::Gate GcodeDispatch::allowed_while_halted(const gcode::Words &words)
{
    if(!machine_task.is_halted()) return PASS;

    for (const gcode::Word &w : words) {
        if(w.letter == 'M' && w.value == 999) {
            machine_task.unlock(&THEKERNEL->streams);
            return HANDLED;
        }
    }
    for (const gcode::Word &w : words) {
        if(!is_command(w)) {
            if(!is_axis(w.letter)) continue;
            printk("error:Alarm lock\n");
            return REFUSED;
        }
        if(classify(w).flags & WHEN_HALTED) continue;
        printk("error:Alarm lock\n");
        return REFUSED;
    }
    return PASS;
}

GcodeDispatch::Gate GcodeDispatch::homed_enough(const gcode::Words &words)
{
    for (const gcode::Word &w : words) {
        if(w.letter == 'M' && (w.value == 887 || w.value == 888)) {
            homed_check= (w.value == 887);
            printk("Homed check %s\n", homed_check ? "enabled" : "disabled");
            return HANDLED;
        }
        if(!homed_check || !is_command(w)) continue;
        if((classify(w).flags & NEEDS_HOMED) && !THEROBOT.is_homed_all_axes()) {
            fail("Machine has not been homed, home first (M888 disables this check)");
            return REFUSED;
        }
    }
    return PASS;
}

bool GcodeDispatch::execute(const gcode::Words &words, uint32_t mark)
{
    if(words.empty()) {
        return true;
    }

    Gate gate= allowed_while_halted(words);
    if(gate == PASS) gate= homed_enough(words);
    if(gate != PASS) return gate == HANDLED;

    return plan(words, mark, current) && run(current, 0);
}

void GcodeDispatch::insert_cmd(Plan &p, size_t pos, const Plan::Cmd &c)
{
    memmove(p.order + pos + 1, p.order + pos, (p.n_order - pos) * sizeof(Plan::Cmd));
    p.order[pos]= c;
    p.n_order++;
}

bool GcodeDispatch::plan(const gcode::Words &words, uint32_t mark, Plan &p)
{
    // A line holds one or more blocks: a repeated modal group, or a G53 after a motion word, starts
    // the next one (Smoothie lines like "G0 A90 G53 G0 Z-2"). Words belong to the block they appear in.
    struct Blk { bool mcs; bool motion; bool axis_code; bool axis; bool feed; bool settings_only; };
    Blk blocks[MAX_BLOCKS];
    size_t n_blocks= 1;
    blocks[0]= Blk{false, false, false, false, false, true};
    Plan::Cmd *order= p.order;
    uint8_t *block_of= p.block_of;
    p.n_order= 0;
    p.all= words; // synthesized motion words are appended
    p.mark= mark;
    memset(block_of, 0, sizeof(p.block_of));
    uint32_t groups= 0;
    for (size_t i= 0; i < words.size(); i++) {
        const gcode::Word &w= words[i];
        Blk *b= &blocks[n_blocks - 1];
        if(!is_command(w)) {
            if(is_axis(w.letter)) b->axis= true;
            if(w.letter == 'F') b->feed= true;
            block_of[i]= n_blocks - 1;
            continue;
        }
        Class c= classify(w);
        bool g53= w.letter == 'G' && w.value == 53;
        if((g53 && b->motion) || (c.group != 0 && (groups & (1u << c.group)))) {
            if(n_blocks == MAX_BLOCKS)
                return fail("too many blocks in one line");

            blocks[n_blocks++]= Blk{false, false, false, false, false, true};
            b= &blocks[n_blocks - 1];
            groups= 0;
        }
        block_of[i]= n_blocks - 1;
        if(g53) {
            b->mcs= true;
            continue;
        }
        groups|= 1u << c.group;
        if(c.rank == MOTION) b->motion= true;
        if(c.flags & AXIS_WORDS) b->axis_code= true;
        if(!is_modal_setting(c) || (c.flags & AXIS_WORDS)) b->settings_only= false;
        size_t pos= p.n_order;
        while(pos > 0 && (order[pos - 1].block > block_of[i] || (order[pos - 1].block == block_of[i] && order[pos - 1].rank > c.rank))) pos--;
        insert_cmd(p, pos, Plan::Cmd{uint8_t(i), block_of[i], c.rank, false, false});
    }

    // a block whose commands are only mode settings moves with the modal motion when it has axis words or G53 (F alone: G1)
    for (size_t k= 0; k < n_blocks; k++) {
        Blk &b= blocks[k];
        if(b.motion || !(b.mcs || (b.settings_only && (b.axis || b.feed)))) continue;
        uint8_t modal= b.axis || b.mcs ? modal_cycle != 0 ? modal_cycle : modal_motion : 1;
        if(!p.all.push_back(gcode::Word{.letter= 'G', .subcode= 0, .has_value= true,
                                        .value= float(modal)}))
            return fail("too many words");

        block_of[p.all.size() - 1]= k;
        size_t pos= p.n_order;
        while(pos > 0 && (order[pos - 1].block > k || (order[pos - 1].block == k && order[pos - 1].rank > MOTION))) pos--;
        insert_cmd(p, pos, Plan::Cmd{uint8_t(p.all.size() - 1), uint8_t(k), MOTION, false, true});
        b.motion= true;
    }

    for (size_t n= 0; n < p.n_order; n++) {
        const Plan::Cmd &c= order[n];
        const gcode::Word &w= p.all[c.index];
        Blk &b= blocks[c.block];
        if(c.rank == MOTION && b.mcs && w.value > 1) return fail("G53 needs G0 or G1");
        if(c.rank == MOTION && b.axis_code) return fail("G10/G22/G28/G30/G52/G92 cannot share a line with a motion word");
    }
    for (size_t i= 0; i < words.size(); i++) {
        const gcode::Word &w= words[i];
        if(!w.has_value && (blocks[block_of[i]].motion || blocks[block_of[i]].axis_code) && is_move_word(w.letter)) {
            char buf[24];
            snprintf(buf, sizeof(buf), "%c needs a value", w.letter);
            return fail(buf);
        }
    }

    // T or S alone
    if(p.n_order == 0)
        insert_cmd(p, 0, Plan::Cmd{uint8_t(words.size()), 0, OTHER_M, false, true});

    for (size_t n= 0; n < p.n_order; n++) {
        order[n].mcs= blocks[order[n].block].mcs;
    }
    return true;
}

bool GcodeDispatch::run(Plan &p, size_t from)
{
    gcode::Words block_words;
    int current= -1;
    for (size_t n= from; n < p.n_order; n++) {
        const Plan::Cmd &c= p.order[n];
        if(c.block != current) {
            current= c.block;
            block_words.clear();
            for (size_t i= 0; i < p.all.size(); i++) {
                if(p.block_of[i] == c.block)
                    block_words.push_back(p.all[i]);
            }
        }
        size_t index= block_words.size();
        for (size_t i= 0, k= 0; i < p.all.size(); i++) {
            if(p.block_of[i] != c.block)
                continue;

            if(i == c.index)
                index= k;

            k++;
        }
        Gcode gcode(block_words, index, p.mark);

        if(c.rank == MOTION) {
            gcode.mcs= c.mcs;
            gcode.no_smooth= program.stepping() ||
                (p.mark != 0 && (p.mark >> 24) == 0 && program.has_breakpoint(p.mark & 0xFFFFFF));
            if(!c.implied) {
                uint8_t g= gcode.g();
                if(g < 4) {
                    modal_motion= g;
                    modal_cycle= 0;
                }else if(g == 80) {
                    modal_cycle= 0;
                }else if(g >= 81 && g <= 89) {
                    if(modal_cycle == 0) {
                        if(!machine_task.on_task() && !machine_task.idle()) {
                            if(!machine_task.is_halted()) machine_task.ask_drain();
                            if(&rest.plan != &p) rest.plan= p;
                            rest.from= n;
                            rest.for_room= true;
                            rest.for_drain= true;
                            return true;
                        }
                        cycle_initial= wcs_z();
                    }
                    modal_cycle= g;
                }
            }
        }

        bool claimed= true;
        if(gcode.has_m()) {
            claimed= run_mcode(gcode);
        } else if(c.implied) {
            run_gcode(gcode, 0);
        } else {
            run_gcode(gcode, c.rank == MOTION ? 0 : classify(p.all[c.index]).flags);
        }

        if(parked) {
            parked= false;
            if(&rest.plan != &p)
                rest.plan= p;

            rest.from= n;
            rest.for_room= true;
            return true;
        }

        // a scripted code runs its sub after the modules have seen it, so their handlers still apply
        std::string err;
        if(remap(gcode, err)) {
            if(!err.empty())
                return fail(err.c_str());

            if(n + 1 < p.n_order) {
                if(&rest.plan != &p)
                    rest.plan= p;

                rest.from= n + 1;
            }

            return true;
        }

        if(!claimed) {
            char buf[24];
            snprintf(buf, sizeof(buf), "unsupported M%u", gcode.m());
            return fail(buf);
        }

        if(!gcode.error_text.empty()) return fail(gcode.error_text.c_str());
    }
    return true;
}
