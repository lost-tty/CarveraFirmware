#include "Program.h"

#include "libs/StreamOutputPool.h"
#include "libs/JobFlags.h"
#include "libs/MachineExec.h"
#include "libs/StreamOutput.h"
#include "libs/Logging.h"
#include "Player.h"
#include "PlayerTask.h"
#include "MacroFS.h"
#include "Script.h"
#include "ScriptsPublicAccess.h"
#include "utils/Parameters.h"
#include "utils.h"

#include <cstdio>
#include <cstdlib>
#include "semphr.h"


static SemaphoreHandle_t guard;
static StaticSemaphore_t guard_store;

Program::Guard::Guard()
{
    if(guard != nullptr)
        xSemaphoreTakeRecursive(guard, portMAX_DELAY);
}

Program::Guard::~Guard()
{
    program.publish_state();
    if(guard != nullptr)
        xSemaphoreGiveRecursive(guard);
}

void Program::publish_state() const
{
    if(runner == nullptr)
        return;

    uint8_t hs= (running() ? HOST_RUNNING : 0)
              | ((suspended() && !loaded()) ? HOST_PAUSED : 0);
    published_host_state.store(hs, std::memory_order_release);

    uint8_t flags= pack_job_flags(playing(), running(),
                                  waits_for_blocks(), takes_console());
    if(flags != last_job_flags) {
        last_job_flags= flags;
        machine_exec.set_job_flags(flags);
    }
}

void Program::on_module_loaded()
{
    guard= xSemaphoreCreateRecursiveMutexStatic(&guard_store);
    files.load();
    printk("%u macros found\n", files.count());
    library.source= &source;
    library.resolver= &files;
    static script::Runner the_runner(library, params);
    runner= &the_runner;
    line_buf.text.reserve(script::MAX_TEXT);
    static const SimpleShell::Command k_cmds[] = {
        { "macro", &Program::macro_shell, "macro list | params", SimpleShell::ACTION },
        { "trace", &Program::trace_shell, "trace on|off - echo every line with its file and number", SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_slot, k_cmds, this);
}

bool Program::remap(const char *sub, const gcode::Plan &plan, uint8_t block, std::string &err)
{
    Guard g;
    // a sub's own lines keep the codes' built-in meaning
    if(in_sub() || !files.has(sub))
        return false;

    if(call(sub, nullptr, 0, &console_bus, err)) {
        for (size_t i= 0; i < plan.all.size(); i++) {
            if(plan.block_of[i] != block)
                continue;
            const gcode::Word &w= plan.all[i];
            char local[2]= {(char)tolower(w.letter), 0};
            if(w.letter != 'G' && w.letter != 'M' && !runner->set_local(local, w.value)) {
                finish();
                err= "too many named parameters";
                break;
            }
        }
    }
    return true;
}

bool Program::run_sub(const char *sub)
{
    Guard g;
    if(!files.has(sub))
        return false;

    std::string err;
    if(call(sub, nullptr, 0, nullptr, err))
        return true;

    printk("error:script %s %s\n", sub, err.c_str());
    return false;
}

bool Program::set_modal_command(unsigned g)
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

void Program::file_changed(const char *path)
{
    Guard g;
    files.file_changed(path);
}

bool Program::load_job(const std::string &path, std::string &err)
{
    Guard g;
    if(path.size() >= script::Source::MAX_PATH) {
        err= "Path too long: " + path;
        return false;
    }
    if(!script::Source::exists(path.c_str())) {
        err= "File not found: " + path;
        return false;
    }

    const char *prev= playing() ? job_name() : name;
    bool same_job= strncmp(prev, path.c_str(), sizeof(name)) == 0;

    if(loaded()) {
        runner->stop();
        reset_run_state();
    }

    script::Source &src= source;
    library.reset();
    if(!src.add_job(path.c_str())) {
        reset_run_state();
        name[0]= '\0';
        err= "File not found: " + path;
        return false;
    }
    if(!runner->start_main(src.segment(src.job()).base, err)) {
        runner->stop();
        src.remove_job();
        reset_run_state();
        name[0]= '\0';
        return false;
    }
    if(!same_job)
        clear_breakpoints();

    strncpy(name, path.c_str(), sizeof(name) - 1);
    name[sizeof(name) - 1]= '\0';
    played= 0;
    stale_executed= machine_exec.progress().executed_mark;
    pause= JOB;
    waiting= true;
    return true;
}

bool Program::unload()
{
    Guard g;
    if((playing() && !loaded()) || in_sub())
        return false;

    if(loaded()) {
        runner->stop();
        source.remove_job();
        forget();
    }
    reset_run_state();
    name[0]= '\0';
    clear_breakpoints();
    return true;
}

bool Program::can_call(std::string &err) const
{
    if(holding() || full_rest.active || remap_rest.active || remap_pending) {
        err= (params.behind() || full_rest.active || remap_rest.active || remap_pending)
                 ? "a line waits for the machine"
                 : "paused before a line, step or resume first";
        return false;
    }
    if(!in_sub())
        return true;

    err= "script running";
    return false;
}

bool Program::called(const char *sub, StreamOutput *stream, bool on_job)
{
    nested= on_job;
    strncpy(name, sub, sizeof(name) - 1);
    name[sizeof(name) - 1]= '\0';
    reply= stream;
    return true;
}

bool Program::call(const char *sub, const float *args, unsigned nargs, StreamOutput *stream,
                   std::string &err)
{
    if(player_task.stack_low()) {
        err= "macro stack limit";
        return false;
    }
    Guard g;
    bool on_job= runner->at_main();
    return can_call(err) && runner->call(sub, args, nargs, err) && called(sub, stream, on_job);
}

bool Program::call_line(const std::string &text, StreamOutput *stream, std::string &err)
{
    if(player_task.stack_low()) {
        err= "macro stack limit";
        return false;
    }
    Guard g;
    bool on_job= runner->at_main();
    char sub[script::MAX_LABEL + 1];
    return can_call(err) && runner->call_line(text.c_str(), sub, sizeof(sub), err)
           && called(sub, stream, on_job);
}

bool Program::buffer_line(const std::string &line, StreamOutput *stream, std::string &err)
{
    Guard g;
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

void Program::drop_buffered()
{
    Guard g;
    while(buffered_n != 0)
        pop_buffered();
}

void Program::unlock()
{
    drain_halt_cleanup();
    if(machine_exec.progress().halted) {
        gcode::Words m999;
        m999.push_back(gcode::Word{'M', 0, true, 999.0f});
        ExecCmd ec{&m999, 0, modal_motion, 0, false, false, false, false, true};
        machine_exec.submit_cmd(ec);
    }
}

void Program::home(StreamOutput *stream)
{
    unlock();
    run_mdi("G28.2", 5, stream);
}

static void cmd_sub_name(const gcode::Word &w, char *buf, size_t room)
{
    int sn= snprintf(buf, room, "%c%u", w.letter, unsigned(w.value));
    if(w.subcode != 0)
        snprintf(buf + sn, room - sn, ".%u", w.subcode);
}

static size_t skip_line_number(const std::string &s, size_t i)
{
    if(i < s.size() && s[i] == 'N') {
        i++;
        while(i < s.size() && isdigit((unsigned char)s[i])) i++;
        while(i < s.size() && s[i] == ' ') i++;
    }
    return i;
}

void Program::run_mdi(const char *text, size_t len, StreamOutput *stream)
{
    drain_halt_cleanup();
    if(machine_exec.progress().jogging) {
        printk("error:busy, jogging\r\n");
        return;
    }

    std::string line(text, len);
    const char *p= line.c_str();
    while(*p == ' ' || *p == '\t')
        p++;

    if(!script::is_control(p)) {
        gcode::Line parsed;
        if(parsed.parse(p, nullptr) && !parsed.words().empty()) {
            bool remapped= false;
            if(!in_sub()) {
                for(const gcode::Word &w : parsed.words()) {
                    if(!gcode::is_command(w)) continue;
                    char sub[16];
                    cmd_sub_name(w, sub, sizeof(sub));
                    if(files.has(sub)) {
                        remapped= true;
                        break;
                    }
                }
            }
            if(!remapped) {
                bool halted= machine_exec.progress().halted;
                if(!halted && parsed.words().size() == 1
                   && parsed.words()[0].letter == 'M' && parsed.words()[0].subcode == 0) {
                    unsigned m= unsigned(parsed.words()[0].value);
                    if(m == 27 || m == 601) {
                        player.run_host_mcode(m);
                        return;
                    }
                }
                if((!halted || gcode::allowed_when_halted(parsed.words()))
                   && machine_exec.try_immediate_mdi(parsed.words()))
                    return;
            }
        }
    }

    if(!takes_console()) {
        printk("error:busy, a job or script is running\r\n");
        return;
    }
    std::string err;
    if(!buffer_line(line, stream, err))
        printk("error:%s\r\n", err.c_str());
}

// "#n = expr" assigns, "#n" prints
bool Program::parameter_statement(const char *p)
{
    std::string err;
    if(strchr(p, '=') != nullptr) {
        if(!gcode::assign(p, params, err)) {
            if(!params.behind()) printk("error:%s\n", err.c_str());
            return false;
        }
    } else {
        char *end;
        int n= strtol(p + 1, &end, 10);
        float v;
        if(end == p + 1) {
            printk("error:bad parameter number\n");
            return false;
        }
        if(params.get(n, v)) printk("#%d = %.4f\r\n", n, v);
        else if(!params.behind()) printk("#%d not set\r\n", n);
        else return false;
    }
    return true;
}

bool Program::expand_announce(const std::string &line, size_t from, const gcode::ParamStore *store,
                              std::string &out)
{
    out.clear();
    while(from < line.size() && (line[from] == ' ' || line[from] == '\t')) from++;

    for (size_t i= from; i < line.size(); i++) {
        char c= line[i];
        if(c == ';' || c == '\r' || c == '\n')
            break;
        if(c == '(') {
            while(i < line.size() && line[i] != ')') i++;
            continue;
        }
        if(c == '[') {
            const char *p= line.c_str() + i;
            float v;
            std::string err;
            if(!gcode::operand(p, v, store, err)) {
                if(!params.behind()) printk("error:%s\n", err.c_str());
                return false;
            }
            out+= plain_number(v);
            i= (p - line.c_str()) - 1;
            continue;
        }
        out+= c;
    }
    size_t end= out.find_last_not_of(" \t");
    if(end == std::string::npos)
        out.clear();
    else
        out.erase(end + 1);
    return true;
}

Program::EvalResult Program::run_plan(gcode::Plan &p, size_t from)
{
    gcode::Words block_words;
    int current_block= -1;
    for(size_t n= from; n < p.n_order; n++) {
        const gcode::Plan::Cmd &c= p.order[n];
        if(c.block != current_block) {
            current_block= c.block;
            block_words.clear();
            for(size_t i= 0; i < p.all.size(); i++) {
                if(p.block_of[i] == c.block)
                    block_words.push_back(p.all[i]);
            }
        }
        size_t index= block_words.size();
        for(size_t i= 0, k= 0; i < p.all.size(); i++) {
            if(p.block_of[i] != c.block)
                continue;
            if(i == c.index)
                index= k;
            k++;
        }

        const gcode::Word *cmd_word= index < block_words.size() ? &block_words[index] : nullptr;
        uint8_t flags= cmd_word != nullptr && !c.implied ? gcode::classify(*cmd_word).flags : 0;

        // Capture cycle_initial (WCS Z after drain) when starting a canned cycle G81..G89
        if(c.rank == gcode::MOTION && !c.implied && cmd_word != nullptr && cmd_word->letter == 'G') {
            uint8_t g= uint8_t(cmd_word->value);
            if(g >= 81 && g <= 89 && modal_cycle == 0) {
                ExecProgress ep= machine_exec.progress();
                if(ep.halted) {
                    printk("error:Alarm lock\n");
                    return EvalResult::FAILED;
                }
                float z= 0;
                ParamResult r= machine_exec.read_param(5043, z);
                if(r == ParamResult::WAIT) {
                    full_rest.save(p, n, true);
                    return EvalResult::SENT;
                }
                if(r != ParamResult::OK)
                    return EvalResult::FAILED;
                cycle_initial= z;
            }
        }

        auto apply_modal = [&]() {
            if(c.rank == gcode::MOTION && !c.implied && cmd_word != nullptr && cmd_word->letter == 'G') {
                uint8_t g= uint8_t(cmd_word->value);
                if(g < 4) { modal_motion= g; modal_cycle= 0; }
                else if(g == 80) { modal_cycle= 0; }
                else if(g >= 81 && g <= 89) { modal_cycle= g; }
            }
            if(cmd_word != nullptr && cmd_word->letter == 'M'
               && (unsigned(cmd_word->value) == 2 || unsigned(cmd_word->value) == 30)) {
                modal_motion= 0;
                modal_cycle= 0;
                cycle_initial= 0;
            }
        };

        // Host-side macro remap: check before sending to LPC so the LPC only sees primitive commands
        if(!in_sub() && cmd_word != nullptr) {
            char sub[16];
            cmd_sub_name(*cmd_word, sub, sizeof(sub));

            if(files.has(sub)) {
                ExecProgress ep= machine_exec.progress();
                if(ep.halted && !(flags & gcode::WHEN_HALTED)) {
                    printk("error:Alarm lock\n");
                    return EvalResult::FAILED;
                }
                if(ep.homed_check && (flags & gcode::NEEDS_HOMED) && !ep.homed) {
                    printk("error:Machine has not been homed, home first (M888 disables this check)\n");
                    return EvalResult::FAILED;
                }
                // Defer the macro call to Program::service() so eval_and_submit/run_plan unwind
                // their stack frames before Library::find/check parses the macro file.
                apply_modal();
                remap_ok= true;
                remap_rest.save(p, n + 1);
                remap_rest.active= false;
                strncpy(remap_sub, sub, sizeof(remap_sub) - 1);
                remap_sub[sizeof(remap_sub) - 1]= '\0';
                remap_block= c.block;
                remap_pending= true;
                player_task.wake();
                return EvalResult::SENT;
            }
        }

        // Host-side job M-codes (M0, M1, M27, M333, M334, M600, M601) never cross MachineExec
        if(cmd_word != nullptr && cmd_word->letter == 'M') {
            bool needs_drain= false;
            if(player.is_host_mcode(unsigned(cmd_word->value), cmd_word->subcode, needs_drain)) {
                if(needs_drain && !machine_exec.progress().idle) {
                    machine_exec.ask_drain();
                    full_rest.save(p, n, true);
                    return EvalResult::SENT;
                }
                unsigned mc= unsigned(cmd_word->value);
                player.run_host_mcode(mc, pending_pause_msg);
                if(mc == 0 || mc == 1 || mc == 600)
                    pending_pause_msg[0]= '\0';
                if(frozen() && n + 1 < p.n_order) {
                    full_rest.save(p, n + 1);
                    return EvalResult::SENT;
                }
                continue;
            }
        }

        ExecCmd ec{
            &block_words,
            uint8_t(index),
            modal_motion,
            p.mark,
            c.mcs != 0,
            p.no_smooth,
            (c.rank != gcode::MOTION && !c.implied && (flags & gcode::DRAINS) != 0),
            (flags & gcode::NEEDS_HOMED) != 0,
            (cmd_word == nullptr) || ((flags & gcode::WHEN_HALTED) != 0),
        };
        SubmitResult sr= machine_exec.submit_cmd(ec);
        if(sr == SubmitResult::FULL) {
            full_rest.save(p, n);
            return EvalResult::SENT;
        }
        if(sr == SubmitResult::REJECTED)
            return EvalResult::FAILED;
        apply_modal();
    }
    return EvalResult::SENT;
}

namespace {
__attribute__((noinline)) bool extract_pause_comment(const std::string &s, const gcode::ParamStore &ps,
                                                     char *out, size_t cap)
{
    size_t lp= s.find('(');
    size_t rp= lp != std::string::npos ? s.find(')', lp + 1) : std::string::npos;
    if(rp == std::string::npos || rp <= lp + 1) return true;
    std::string expanded, perr;
    if(!script::expand_params(s.data() + lp + 1, s.data() + rp, ps, expanded, perr))
        return false;
    while(!expanded.empty() && expanded.back() == ' ') expanded.pop_back();
    snprintf(out, cap, "%s", expanded.c_str());
    return true;
}
} // namespace

__attribute__((noinline)) Program::EvalResult
Program::eval_announce(const std::string &s, size_t j, uint32_t mark, bool sub1,
                       const gcode::ParamStore *ps)
{
    if(machine_exec.progress().halted) {
        printk("error:Alarm lock\n");
        return EvalResult::FAILED;
    }
    std::string expanded;
    if(sub1) {
        const char *p= s.c_str() + j + 6;
        while(*p == ' ' || *p == '\t') p++;
        if((*p == 'P' || *p == 'p') && p[1] == '#') {
            char *end;
            int n= strtol(p + 2, &end, 10);
            if(end != p + 2) {
                char buf[32];
                snprintf(buf, sizeof(buf), "#%d = [#%d]", n, n);
                if(!expand_announce(buf, 0, ps, expanded))
                    return params.behind() ? EvalResult::WAIT : EvalResult::FAILED;
            } else {
                printk("error:M118.1 needs P#<n>\n");
                return EvalResult::FAILED;
            }
        } else {
            printk("error:M118.1 needs P#<n>\n");
            return EvalResult::FAILED;
        }
    } else if(!expand_announce(s, j + 4, ps, expanded)) {
        return params.behind() ? EvalResult::WAIT : EvalResult::FAILED;
    }

    SubmitResult r= machine_exec.submit_announce(expanded.data(), expanded.size(), mark);
    return r == SubmitResult::ACCEPTED ? EvalResult::SENT
         : r == SubmitResult::FULL     ? EvalResult::WAIT
                                       : EvalResult::FAILED;
}

__attribute__((noinline)) bool
Program::parse_and_plan(const std::string &s, size_t i, uint32_t mark, bool no_smooth,
                        const gcode::ParamStore *ps, gcode::Plan &plan, EvalResult &early)
{
    gcode::Line parsed;
    if(!parsed.parse(s.c_str() + i, ps)) {
        if(params.behind()) {
            early= EvalResult::WAIT;
            return false;
        }
        printk("error:%s\n", parsed.error_text().c_str());
        early= EvalResult::FAILED;
        return false;
    }
    if(parsed.words().empty()) {
        early= EvalResult::SENT;
        return false;
    }

    // Whole-line halt and homing gates match RS274/dev semantics before any word executes.
    ExecProgress ep= machine_exec.progress();
    if(ep.halted) {
        for(size_t k= 0; k < parsed.words().size(); k++) {
            const gcode::Word &w= parsed.words()[k];
            if(w.letter == 'M' && unsigned(w.value) == 999) {
                ExecCmd ec{&parsed.words(), uint8_t(k), modal_motion, mark, false, no_smooth, false, false, true};
                early= machine_exec.submit_cmd(ec) == SubmitResult::ACCEPTED
                    ? EvalResult::SENT : EvalResult::FAILED;
                return false;
            }
        }
        if(!gcode::allowed_when_halted(parsed.words())) {
            printk("error:Alarm lock\n");
            early= EvalResult::FAILED;
            return false;
        }
    }
    for(size_t k= 0; k < parsed.words().size(); k++) {
        const gcode::Word &w= parsed.words()[k];
        if(w.letter == 'M' && (unsigned(w.value) == 887 || unsigned(w.value) == 888)) {
            ExecCmd ec{&parsed.words(), uint8_t(k), modal_motion, mark, false, no_smooth, false, false, false};
            early= machine_exec.submit_cmd(ec) == SubmitResult::ACCEPTED
                ? EvalResult::SENT : EvalResult::FAILED;
            return false;
        }
    }
    if(ep.homed_check && !ep.homed) {
        for(const gcode::Word &w : parsed.words()) {
            if(gcode::is_command(w) && (gcode::classify(w).flags & gcode::NEEDS_HOMED)) {
                printk("error:Machine has not been homed, home first (M888 disables this check)\n");
                early= EvalResult::FAILED;
                return false;
            }
        }
    }

    char err[64];
    if(!gcode::Plan::build(parsed.words(), mark, no_smooth, modal_motion, modal_cycle,
                           plan, err, sizeof(err))) {
        printk("error:%s\n", err);
        early= EvalResult::FAILED;
        return false;
    }
    pending_pause_msg[0]= '\0';
    for(const gcode::Word &w : parsed.words()) {
        if(w.letter == 'M' && w.subcode == 0 &&
           (unsigned(w.value) == 0 || unsigned(w.value) == 1 || unsigned(w.value) == 600)) {
            if(!extract_pause_comment(s, *ps, pending_pause_msg, sizeof(pending_pause_msg)) && params.behind()) {
                early= EvalResult::WAIT;
                return false;
            }
            break;
        }
    }
    return true;
}

Program::EvalResult Program::eval_and_submit(const std::string &s, uint32_t mark, bool no_smooth,
                                             const gcode::ParamStore *store)
{
    if(player_task.stack_low()) {
        printk("error:macro stack limit\n");
        return EvalResult::FAILED;
    }
    size_t i= s.find_first_not_of(" \t");
    if(i == std::string::npos)
        return EvalResult::SENT;

    char c= s[i];
    if(c == '$' || islower((unsigned char)c))
        return EvalResult::SENT;

    size_t j= skip_line_number(s, i);
    if(j < s.size() && s[j] == '#') {
        if(!parameter_statement(s.c_str() + j))
            return params.behind() ? EvalResult::WAIT : EvalResult::FAILED;
        return EvalResult::SENT;
    }

    const gcode::ParamStore *ps= store != nullptr ? store : &params;

    // M118 carries free text with optional [...] expressions; M118.1 P#<n> prints "#<n> = <value>"
    if(s.size() - j >= 4 && memcmp(s.data() + j, "M118", 4) == 0) {
        bool sub1= s.size() - j >= 6 && s[j + 4] == '.' && s[j + 5] == '1'
                   && (j + 6 == s.size() || s[j + 6] == ' ' || s[j + 6] == '\t');
        bool sub0= j + 4 == s.size() || s[j + 4] == ' ' || s[j + 4] == '\t';
        if(sub0 || sub1)
            return eval_announce(s, j, mark, sub1, ps);
    }

    gcode::Plan plan;
    EvalResult early= EvalResult::FAILED;
    if(!parse_and_plan(s, i, mark, no_smooth, ps, plan, early))
        return early;
    return run_plan(plan, 0);
}

void Program::resume_rest(Rest &r)
{
    size_t from= r.from;
    uint32_t mark= r.plan.mark;
    r.clear();
    if(run_plan(r.plan, from) == EvalResult::FAILED && mark != 0)
        refused(mark);
    player_task.wake();
}

bool Program::run_rest()
{
    if(stopping)
        return false;

    if(full_rest.active) {
        if(frozen() && full_rest.plan.mark != 0)
            return false;
        if(full_rest.for_drain && !machine_exec.progress().idle)
            return true;

        resume_rest(full_rest);
        return true;
    }

    if(remap_pending) {
        remap_pending= false;
        uint32_t mark= remap_rest.plan.mark;
        std::string err;
        bool ok= remap(remap_sub, remap_rest.plan, remap_block, err) && err.empty();
        if(!ok) {
            if(!err.empty())
                printk("error:%s\n", err.c_str());
            remap_rest.clear();
            if(mark != 0)
                refused(mark);
        } else if(remap_rest.from < remap_rest.plan.n_order) {
            remap_rest.active= true;
        } else {
            remap_rest.clear();
        }
        player_task.wake();
        return true;
    }

    if(!remap_rest.active || in_sub())
        return false;
    if(suspended() && remap_rest.plan.mark != 0)
        return false;

    if(!remap_ok) {
        remap_rest.clear();
        remap_ok= true;
        return true;
    }

    resume_rest(remap_rest);
    return true;
}

bool Program::run_buffered()
{
    uint8_t at;
    std::string text;
    StreamOutput *stream;
    {
        Guard g;
        if(buffered_n == 0 || in_sub() || full_rest.active)
            return false;

        at= buffered_at;
        text= buffered[at].text;
        stream= buffered[at].stream;
    }

    size_t i= text.find_first_not_of(" \t");
    if(i != std::string::npos) {
        size_t j= skip_line_number(text, i);
        if(j < text.size() && script::is_control(text.c_str() + j)) {
            if(machine_exec.progress().halted) {
                printk("error:Alarm lock\n");
            } else {
                std::string err;
                if(!call_line(text.substr(j), stream, err)) {
                    if(params.behind())
                        return true;
                    printk("error:%s\n", err.c_str());
                }
            }
            Guard g;
            if(buffered_n != 0 && buffered_at == at)
                pop_buffered();
            player_task.wake();
            return true;
        }
    }

    if(eval_and_submit(text, 0, false, nullptr) == EvalResult::WAIT)
        return true;

    Guard g;
    if(buffered_n != 0 && buffered_at == at)
        pop_buffered();
    player_task.wake();
    return true;
}

void Program::service()
{
    drain_halt_cleanup();
    {
        Guard g;
        uint32_t err_mark;
        if(machine_exec.take_error(err_mark))
            refused(err_mark);
        follow_fence();
    }
    ExecProgress ep= machine_exec.progress();
    if(!ep.ready)
        return;

    // nothing overtakes a line that waits for the machine
    if(params.behind()) {
        if(!ep.idle)
            return;

        params.clear_behind();
    }

    if(run_rest())
        return;

    if(run_buffered())
        return;

    line_buf.text.clear();
    line_buf.mark= 0;
    line_buf.params= nullptr;
    line_buf.no_smooth= false;
    Next next= step(line_buf);
    if(next == MORE)
        player_task.wake();

    if(next != LINE)
        return;

    switch(eval_and_submit(line_buf.text, line_buf.mark, line_buf.no_smooth, line_buf.params)) {
        case EvalResult::SENT:
            player_task.wake();
            break;
        case EvalResult::WAIT:
            park(line_buf);
            break;
        case EvalResult::FAILED:
            refused(line_buf.mark);
            break;
    }
}

Program::Next Program::step(SourceLine &msg)
{
    Guard g;
    if(!busy() || frozen())
        return NOTHING;

    // an alarm suspends every level: after the unlock nothing runs on until resumed
    ExecProgress ep= machine_exec.progress();
    if(ep.halted) {
        pause= ALL;
        printk("Suspended by the alarm: resume to continue playing, or abort\n");
        return NOTHING;
    }

    if(!stopping) {
        Next n= advance(msg);
        if(n == LINE) {
            msg.no_smooth= stepping() ||
                           (msg.mark != 0 && call_of(msg.mark) == 0 && has_breakpoint(line_of(msg.mark)));
        }
        return n;
    }

    // the job is over, it just has to finish moving
    if(ep.motion_finished < stop_after)
        return NOTHING;

    stopping= false;
    stop_at(stop_mark);
    return NOTHING;
}

unsigned Program::played_line()
{
    uint32_t exec_mark= machine_exec.progress().executed_mark;
    if(exec_mark == stale_executed)
        exec_mark= 0;
    else
        stale_executed= 0;

    uint32_t at[script::Runner::MAX_DEPTH];
    unsigned n= chain(exec_mark, at);
    if(at[n - 1] != 0)
        played= at[n - 1];

    return played;
}

unsigned Program::heads(Head *out)
{
    Guard g;
    uint32_t at[script::Runner::MAX_DEPTH];
    unsigned depth= shown_chain(at), n= 0;
    for (unsigned i= depth; i-- > 0;) {
        // the outermost is the job's when one plays, even before its first line
        bool job= i == depth - 1 && playing();
        int segment= job ? source.job() : file_of(at[i]);
        if(segment < 0)
            continue;

        const script::Source::Segment &s= source.segment(segment);
        unsigned line= line_of(at[i]);
        out[n++]= Head{s.path, s.size, line, job ? runner->main().line - 1 : line, job,
                       job ? 0 : frame_of(at[i])};
    }
    return n;
}

unsigned Program::chain(uint32_t mark, uint32_t *out) const
{
    unsigned n= 0;
    out[n++]= mark;
    while(n < script::Runner::MAX_DEPTH && call_of(out[n - 1]) != 0) {
        out[n]= calls[call_of(out[n - 1]) % CALLS].from;
        n++;
    }
    return n;
}

uint32_t Program::standing() const
{
    ExecProgress p= machine_exec.progress();
    if(holding() && p.idle)
        return stepper.held.mark;

    uint32_t exec_mark= p.executed_mark == stale_executed ? 0 : p.executed_mark;
    return p.fence_any && p.fenced_mark != 0 && p.fence_reached ? p.fenced_mark : exec_mark;
}

unsigned Program::shown_chain(uint32_t *out)
{
    unsigned n= chain(standing(), out);
    if(out[n - 1] == 0 && playing())
        out[n - 1]= played_line();

    return n;
}

int Program::frame_of(uint32_t at) const
{
    for (unsigned level= 0; level < runner->depth(); level++) {
        uint32_t entered= runner->entered(level);
        if(entered != 0 && (entered & 0xFF) == call_of(at))
            return level;
    }
    return -1;
}

int Program::file_of(uint32_t at) const
{
    int segment= call_of(at) == 0 ? source.job() : calls[call_of(at) % CALLS].segment;
    return at != 0 && source.valid(segment) ? segment : -1;
}

std::string Program::file_line(int segment, unsigned line) const
{
    if(segment < 0)
        return "";

    char buf[16];
    snprintf(buf, sizeof(buf), ":%u", line);
    return std::string(source.basename(segment)) + buf;
}

std::string Program::place(uint32_t at) const
{
    return file_line(file_of(at), line_of(at));
}

void Program::note_calls()
{
    for (unsigned level= 0; level < runner->depth(); level++) {
        uint32_t entered= runner->entered(level);
        Call &c= calls[entered % CALLS];
        if(entered == 0 || c.entered == entered)
            continue;

        c.entered= entered;
        c.segment= source.segment_of(runner->origin(level));
        // the caller's next line follows its call
        c.from= level > 0 ? mark_of(level - 1, runner->next_line(level - 1) - 1) : 0;
    }
}

void Program::park(const SourceLine &msg)
{
    Guard g;
    stepper.held= msg;
}

void Program::refused(uint32_t at)
{
    Guard g;
    // a halt inside stops everything, so nothing is left to stop here
    if(!busy())
        return;

    if(stop_after_queued(at))
        return;

    stop_at(at);
}

void Program::stop_at(uint32_t at)
{
    std::string p= place(at);
    printk("job stopped at %s\n", p.empty() ? "a console line" : p.c_str());
    stop();
}

Program::Next Program::advance(SourceLine &msg)
{
    if(pause_asked && runner->at_main()) {
        pause_asked= false;
        suspend();
        printk("Suspended, resume to continue playing\n");
        return NOTHING;
    }

    if(holding()) {
        msg= stepper.held;
        stepper.held.mark= 0;
        return LINE;
    }

    if(!runner->running()) {
        if(machine_exec.progress().idle) end_job();
        return NOTHING;
    }

    std::string err;
    script::Runner::Result result= runner->step(msg.text, err);
    note_calls();
    switch(result) {
        case script::Runner::LINE: {
            msg.mark= mark_of(runner->depth() - 1, runner->last().line);
            if(trace)
                printk("%s> %s\n", place(msg.mark).c_str(), msg.text.c_str());

            msg.params= &runner->parameters();
            bool hit_bp= runner->at_main() && has_breakpoint(runner->last().line);
            if(stops_before(runner->depth()) || hit_bp) {
                stepper.held= msg;
                pause= ALL;
                if(hit_bp)
                    printk("Breakpoint at line %u\n", (unsigned)runner->last().line);
                return NOTHING;
            }
            return LINE;
        }
        case script::Runner::MESSAGE:
            printk("%s\n", msg.text.c_str());
            return MORE;
        case script::Runner::RETURNED:
            if(nested) {
                finish();
                strncpy(name, job_name(), sizeof(name) - 1);
            }
            return MORE;
        case script::Runner::DONE: {
            float reason= runner->aborted();
            if(reason != 0) remap_ok= false;
            finish();
            ending= playing();
            if(reason != 0) {
                printk("error:script %s aborted (%d)\n", name, (int)reason);
                halt(reason > 0 && reason < 255 ? (int)reason : MachineExec::HALT_SCRIPT);
            }
            return MORE;
        }
        case script::Runner::WAIT:
            return NOTHING;
        case script::Runner::ERROR: {
            remap_ok= false;
            std::string where= file_line(source.segment_of(runner->last().offset),
                                         runner->last().line) + ": " + err;
            finish();
            printk("error:script %s %s\n", name, where.c_str());
            halt(MachineExec::HALT_SCRIPT);
            return NOTHING;
        }
    }
    return NOTHING;
}

const char *Program::job_name() const
{
    Guard g;
    const script::Source &src= source;
    return playing() ? src.segment(src.job()).path : "";
}

unsigned Program::job_size() const
{
    Guard g;
    const script::Source &src= source;
    return playing() ? src.segment(src.job()).size : 0;
}

unsigned Program::job_read() const
{
    Guard g;
    if(!playing())
        return 0;

    const script::Source &src= source;
    return runner->main().offset - src.segment(src.job()).base;
}

// the hold brakes on the path and keeps the queue, so resuming carries on from where it stood
void Program::suspend()
{
    Guard g;
    pause= playing() ? JOB : ALL;
    machine_exec.hold(true);
}

void Program::ask_pause(const char *msg)
{
    Guard g;
    if(!playing()) return;
    if(msg && msg[0]) snprintf(operator_msg, sizeof(operator_msg), "%s", msg);
    pause_asked= true;
}

void Program::pause_all(const char *msg)
{
    Guard g;
    if(msg && msg[0]) snprintf(operator_msg, sizeof(operator_msg), "%s", msg);
    pause= ALL;
    if(operator_msg[0]) printk("%s\n", operator_msg);
    printk("Suspended, resume to continue\n");
}

void Program::resume()
{
    Guard g;
    operator_msg[0]= '\0';
    lift_fence();
    stepper.stop_depth= 0;
    if(loaded() && in_sub()) {
        pause= JOB;
        machine_exec.hold(false);
        return;
    }
    pause= NONE;
    release();
}

size_t Program::pause_message(char *out, size_t cap) const
{
    if(!out || cap == 0) return 0;
    Guard g;
    if(!paused() || operator_msg[0] == '\0') {
        out[0]= '\0';
        return 0;
    }
    size_t n= strlen(operator_msg);
    if(n >= cap) n= cap - 1;
    memcpy(out, operator_msg, n);
    out[n]= '\0';
    return n;
}

void Program::release()
{
    waiting= false;
    machine_exec.hold(false);
}

void Program::lift_fence()
{
    if(!stepper.fencing)
        return;

    machine_exec.ask_fence(MachineExec::FENCE_LIFT);
    stepper.fencing= false;
}

unsigned Program::depth_of(uint32_t mark) const
{
    uint32_t at[script::Runner::MAX_DEPTH];
    unsigned n= chain(mark, at);
    // without a job, a console call has no frame under it
    return at[n - 1] == 0 && !playing() ? n - 1 : n;
}

bool Program::step_running() const
{
    ExecProgress p= machine_exec.progress();
    if(stepper.fencing)
        return !p.fence_settled || !p.fence_reached;

    return holding() && !p.idle;
}

// lines queued before the suspend pass the conveyor's fence one by one
bool Program::step(Step how)
{
    Guard g;
    ExecProgress p= machine_exec.progress();
    if(step_running()) {
        if(!p.feed_hold)
            return false;

        release();
        return true;
    }

    unsigned depth= depth_of(standing());
    if(stepper.fencing || (!holding() && !p.idle)) {
        machine_exec.ask_fence(stepper.fencing ? MachineExec::FENCE_PASS : MachineExec::FENCE_LINE);
        stepper.fencing= true;
        pause= ALL;
        operator_msg[0]= '\0';
        release();
    } else {
        resume();
    }
    stepper.stop_depth= how == INTO ? EVERY : how == OVER ? depth : depth - 1;
    return true;
}

void Program::follow_fence()
{
    ExecProgress p= machine_exec.progress();
    if(!stepper.fencing || !p.fence_settled)
        return;

    if(p.fence_any) {
        bool hit_bp= call_of(p.fenced_mark) == 0 && has_breakpoint(line_of(p.fenced_mark));
        if(hit_bp) {
            if(p.fence_reached && pause == NONE) {
                pause= ALL;
                printk("Breakpoint at line %u\n", line_of(p.fenced_mark));
            }
            return;
        }
        if(pause != NONE) {
            if(!stops_before(depth_of(p.fenced_mark)))
                machine_exec.ask_fence(MachineExec::FENCE_PASS);
        } else {
            lift_fence();
        }
        return;
    }
    if(pause == NONE) {
        stepper.fencing= false;
        return;
    }
    if(p.work_pending)
        return;

    lift_fence();
    pause= NONE;
    operator_msg[0]= '\0';
}

bool Program::toggle_breakpoint(unsigned &line, bool &added, const char **err)
{
    Guard g;
    if(line == 0) {
        if(err) *err= "bad line number";
        return false;
    }

    unsigned snapped= library.next_executable(line);
    if(snapped == 0) {
        if(err) *err= "no executable line at or after target";
        return false;
    }
    line= snapped;

    for (unsigned i= 0; i < n_breakpoints; i++) {
        if(breakpoints[i] == line) {
            breakpoints[i]= breakpoints[--n_breakpoints];
            added= false;
            return true;
        }
    }
    if(n_breakpoints >= MAX_BREAKPOINTS) {
        if(err) *err= "breakpoint table full";
        return false;
    }

    breakpoints[n_breakpoints++]= line;
    added= true;
    // If the line was already read ahead into Conveyor, place a fence right before it so
    // motion decelerates cleanly to a stop at that line without interrupting earlier moves.
    if(playing() && !suspended() && line <= runner->main().line) {
        machine_exec.ask_fence(MachineExec::FENCE_MARK, line);
        stepper.fencing= true;
    }
    return true;
}

void Program::clear_breakpoints()
{
    Guard g;
    n_breakpoints= 0;
}

bool Program::has_breakpoint(unsigned line) const
{
    for (unsigned i= 0; i < n_breakpoints; i++) {
        if(breakpoints[i] == line)
            return true;
    }
    return false;
}

unsigned Program::get_breakpoints(uint32_t *out) const
{
    Guard g;
    for (unsigned i= 0; i < n_breakpoints; i++)
        out[i]= breakpoints[i];
    return n_breakpoints;
}

bool Program::cancel_pause()
{
    Guard g;
    if(!pause_asked)
        return false;

    pause_asked= false;
    operator_msg[0]= '\0';
    return true;
}

bool Program::jump(unsigned to, std::string &err)
{
    Guard g;
    if(!runner->goto_main(to, err))
        return false;

    // the stop that follows drops the queue and the fence with it
    stepper= Stepper{};
    full_rest.clear();
    remap_rest.clear();
    remap_pending= false;
    return true;
}

// false: nothing is queued ahead of it, so the caller stops the job itself
bool Program::stop_after_queued(uint32_t at)
{
    Guard g;
    ExecProgress ep= machine_exec.progress();
    if(ep.motion_finished >= ep.motion_mark)
        return false;

    if(stopping) // the first refusal is the one that stopped the job
        return true;

    stop_after= ep.motion_mark;
    stop_mark= at;
    stopping= true;
    return true;
}

void Program::reset_run_state()
{
    stepper= Stepper{};
    pause= NONE;
    operator_msg[0]= '\0';
    pending_pause_msg[0]= '\0';
    waiting= false;
    stopping= false;
    pause_asked= false;
    played= 0;
    stale_executed= 0;
}

void Program::stop()
{
    Guard g;
    if(runner->running()) {
        runner->stop();
        if(reply != nullptr)
            reply->printf("error:script %s stopped\r\n", name);

        finish();
    }
    end_job();
    reset_run_state();
    full_rest.clear();
    remap_rest.clear();
    remap_pending= false;
    remap_ok= true;
    modal_motion= 0;
    modal_cycle= 0;
    cycle_initial= 0;
    params.clear_behind();
    uint32_t ignored;
    machine_exec.take_error(ignored);
}

void Program::do_cleanup()
{
    drop_buffered();
    if(pause != NONE) {
        resume();
        printk("Suspend cleared\n");
    }
    stop();
}

void Program::drain_halt_cleanup()
{
    if(halt_cleanup.exchange(false, std::memory_order_acq_rel))
        do_cleanup();
}

void Program::cleanup()
{
    if(player_task.on_task()) {
        do_cleanup();
        return;
    }
    halt_cleanup.store(true, std::memory_order_release);
    player_task.wake();
}

// a sub returned or everything ended
void Program::finish()
{
    nested= false;
    machine_exec.end_run(false);
    reply= nullptr;
    forget();
}

// an SD file may change before the next program
void Program::forget()
{
    Guard g;
    operator_msg[0]= '\0';
    pending_pause_msg[0]= '\0';
    if(!runner->running() && !playing())
        library.reset();
}

// the file ended, was stopped or the machine halted: queued motion finishes, then spindle and
// coolant go off as after M2
void Program::end_job()
{
    Guard g;
    Outcome how= ending ? DONE : machine_exec.progress().halted ? HALTED : STOPPED;
    ending= false;
    if(!playing())
        return;

    player.job_ended(how);
    source.remove_job();
    pause_asked= false;
    machine_exec.end_run(true);
    forget();
}

void Program::halt(int reason)
{
    machine_exec.halt(reason, name[0] == '\0' ? "script aborted" : name);
}

void Program::trace_shell(void *self, const char *, std::string cmd, StreamOutput *stream)
{
    Program *me= static_cast<Program *>(self);
    std::string on= shift_parameter(cmd);
    if(on == "on" || on == "off") {
        me->trace= on == "on";
    } else if(!on.empty()) {
        stream->printf("error:trace on|off\r\n");
        return;
    }
    stream->printf("trace %s\r\n", me->trace ? "on" : "off");
}

const SimpleShell::Sub<Program> Program::MACRO_SUBS[] = {
    {"list",   &Program::macro_list,   "the subs that are defined"},
    {"params", &Program::macro_params, "the #<_name> values a script can read"},
    {nullptr, nullptr, nullptr},
};

void Program::macro_shell(void *self, const char *cmd, std::string args, StreamOutput *stream)
{
    SimpleShell::dispatch(static_cast<Program *>(self), MACRO_SUBS, cmd, args, stream);
}

void Program::macro_list(std::string, StreamOutput *stream)
{
    files.each([](const char *n, void *ctx) {
        static_cast<StreamOutput *>(ctx)->printf("%s\n", n);
    }, stream);
}

void Program::macro_params(std::string, StreamOutput *stream)
{
    Parameters::list_named(stream);
}
