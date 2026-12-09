#include "Program.h"

#include "libs/Kernel.h"
#include "libs/SerialMessage.h"
#include "libs/StreamOutput.h"
#include "libs/Logging.h"
#include "modules/tools/atc/ATCHandler.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Conveyor.h"
#include "Player.h"
#include "MacroFS.h"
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

    THEKERNEL->set_job_flags(pack_job_flags(
        playing(), running(), waits_for_blocks(), takes_console()));
}

void Program::on_module_loaded()
{
    guard= xSemaphoreCreateRecursiveMutexStatic(&guard_store);
    files.load();
    printk("%u macros found\n", files.count());
    library.source= &source;
    library.resolver= &files;
    static script::Runner the_runner(library, gcode_dispatch.parameters());
    runner= &the_runner;
    static const SimpleShell::Command k_cmds[] = {
        { "macro", &Program::macro_shell, "macro list | params", SimpleShell::ACTION },
        { "trace", &Program::trace_shell, "trace on|off - echo every line with its file and number", SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_slot, k_cmds, this);
}

bool Program::remap(const char *sub, const gcode::Words &words, std::string &err)
{
    Guard g;
    // a sub's own lines keep the codes' built-in meaning
    if(in_sub() || !files.has(sub))
        return false;

    if(call(sub, nullptr, 0, &THEKERNEL->streams, err)) {
        for (const gcode::Word &w : words) {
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

void Program::file_changed(const char *path)
{
    Guard g;
    files.file_changed(path);
}

bool Program::load_job(const std::string &path, std::string &err)
{
    Guard g;
    script::Source &src= source;
    library.reset();
    if(path.size() >= script::Source::MAX_PATH) {
        err= "Path too long: " + path;
        return false;
    }
    if(!src.add_job(path.c_str())) {
        err= "File not found: " + path;
        return false;
    }
    if(!runner->start_main(src.segment(src.job()).base, err)) {
        src.remove_job();
        return false;
    }
    if(strncmp(name, path.c_str(), sizeof(name)) != 0)
        clear_breakpoints();

    strncpy(name, path.c_str(), sizeof(name) - 1);
    name[sizeof(name) - 1]= '\0';
    played= 0;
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
    if(holding()) {
        err= gcode_dispatch.parameters().behind() ? "a line waits for the machine"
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
    Guard g;
    bool on_job= runner->at_main();
    return can_call(err) && runner->call(sub, args, nargs, err) && called(sub, stream, on_job);
}

bool Program::call_line(const std::string &text, StreamOutput *stream, std::string &err)
{
    Guard g;
    bool on_job= runner->at_main();
    char sub[script::MAX_LABEL + 1];
    return can_call(err) && runner->call_line(text.c_str(), sub, sizeof(sub), err)
           && called(sub, stream, on_job);
}

Program::Next Program::step(SerialMessage &msg)
{
    Guard g;
    follow_fence();
    if(!busy() || frozen())
        return NOTHING;

    // an alarm suspends every level: after the unlock nothing runs on until resumed
    if(machine_task.is_halted()) {
        pause= ALL;
        printk("Suspended by the alarm: resume to continue playing, or abort\n");
        return NOTHING;
    }

    if(!stopping)
        return advance(msg);

    // the job is over, it just has to finish moving
    if(!machine_task.motion_passed(stop_after))
        return NOTHING;

    stopping= false;
    stop_at(stop_mark);
    return NOTHING;
}

unsigned Program::played_line()
{
    uint32_t at[script::Runner::MAX_DEPTH];
    unsigned n= chain(machine_task.where().mark, at);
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
    if(holding() && machine_task.idle())
        return stepper.held.mark;

    Conveyor::Fenced f= THECONVEYOR.fenced();
    return f.any && f.mark != 0 && THECONVEYOR.fence_reached() ? f.mark : machine_task.where().mark;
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

void Program::park(const SerialMessage &msg)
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

Program::Next Program::advance(SerialMessage &msg)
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
        if(machine_task.idle()) end_job();
        return NOTHING;
    }

    std::string err;
    script::Runner::Result result= runner->step(msg.message, err);
    note_calls();
    switch(result) {
        case script::Runner::LINE: {
            msg.mark= mark_of(runner->depth() - 1, runner->last().line);
            if(trace)
                printk("%s> %s\n", place(msg.mark).c_str(), msg.message.c_str());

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
            printk("%s\n", msg.message.c_str());
            return MORE;
        case script::Runner::RETURNED:
            if(nested) {
                finish();
                strncpy(name, job_name(), sizeof(name) - 1);
            }
            return MORE;
        case script::Runner::DONE: {
            float reason= runner->aborted();
            finish();
            ending= playing();
            if(reason != 0) {
                printk("error:script %s aborted (%d)\n", name, (int)reason);
                halt(reason > 0 && reason < 255 ? (int)reason : SCRIPT);
            }
            return MORE;
        }
        case script::Runner::WAIT:
            return NOTHING;
        case script::Runner::ERROR: {
            std::string where= file_line(source.segment_of(runner->last().offset),
                                         runner->last().line) + ": " + err;
            finish();
            printk("error:script %s %s\n", name, where.c_str());
            halt(SCRIPT);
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
    machine_task.hold(true);
}

void Program::resume()
{
    Guard g;
    lift_fence();
    stepper.stop_depth= 0;
    pause= NONE;
    release();
}

void Program::release()
{
    waiting= false;
    machine_task.hold(false);
}

void Program::lift_fence()
{
    if(!stepper.fencing)
        return;

    THECONVEYOR.ask_fence(Conveyor::FENCE_LIFT);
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
    if(stepper.fencing)
        return !THECONVEYOR.fence_settled() || !THECONVEYOR.fence_reached();

    return holding() && !machine_task.idle();
}

// lines queued before the suspend pass the conveyor's fence one by one
bool Program::step(Step how)
{
    Guard g;
    if(step_running()) {
        if(!THEKERNEL->get_feed_hold())
            return false;

        release();
        return true;
    }

    unsigned depth= depth_of(standing());
    if(stepper.fencing || (!holding() && !machine_task.idle())) {
        THECONVEYOR.ask_fence(stepper.fencing ? Conveyor::FENCE_PASS : Conveyor::FENCE_LINE);
        stepper.fencing= true;
        pause= ALL;
        release();
    } else {
        resume();
    }
    stepper.stop_depth= how == INTO ? EVERY : how == OVER ? depth : depth - 1;
    return true;
}

void Program::poll_fence()
{
    Guard g;
    follow_fence();
}

void Program::follow_fence()
{
    if(!stepper.fencing || !THECONVEYOR.fence_settled())
        return;

    Conveyor::Fenced f= THECONVEYOR.fenced();
    if(f.any) {
        bool hit_bp= call_of(f.mark) == 0 && has_breakpoint(line_of(f.mark));
        if(hit_bp) {
            if(THECONVEYOR.fence_reached() && pause == NONE) {
                pause= ALL;
                printk("Breakpoint at line %u\n", line_of(f.mark));
            }
            return;
        }
        if(pause != NONE) {
            if(!stops_before(depth_of(f.mark)))
                THECONVEYOR.ask_fence(Conveyor::FENCE_PASS);
        } else {
            lift_fence();
        }
        return;
    }
    if(pause == NONE) {
        stepper.fencing= false;
        return;
    }
    if(machine_task.work_pending())
        return;

    lift_fence();
    pause= NONE;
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
        THECONVEYOR.ask_fence_mark(line);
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
    if(!pause_asked)
        return false;

    pause_asked= false;
    return true;
}

bool Program::jump(unsigned to, std::string &err)
{
    Guard g;
    if(!runner->goto_main(to, err))
        return false;

    // the stop that follows drops the queue and the fence with it
    stepper= Stepper{};
    return true;
}

// false: nothing is queued ahead of it, so the caller stops the job itself
bool Program::stop_after_queued(uint32_t at)
{
    uint32_t mark= machine_task.motion_mark();
    if(machine_task.motion_passed(mark))
        return false;

    if(stopping) // the first refusal is the one that stopped the job
        return true;

    stop_after= mark;
    stop_mark= at;
    stopping= true;
    return true;
}

void Program::reset_run_state()
{
    stepper= Stepper{};
    pause= NONE;
    waiting= false;
    stopping= false;
    pause_asked= false;
    played= 0;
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
    gcode_dispatch.program_end();
}

void Program::cleanup()
{
    if(pause != NONE) {
        resume();
        printk("Suspend cleared\n");
    }
    stop();
}

// a sub returned or everything ended
void Program::finish()
{
    nested= false;
    machine_task.enforce_keepout();
    atc_handler.set_state(0);
    reply= nullptr;
    forget();
}

// an SD file may change before the next program
void Program::forget()
{
    Guard g;
    if(!runner->running() && !playing())
        library.reset();
}

// the file ended, was stopped or the machine halted: queued motion finishes, then spindle and
// coolant go off as after M2
void Program::end_job()
{
    Guard g;
    Outcome how= ending ? DONE : machine_task.is_halted() ? HALTED : STOPPED;
    ending= false;
    if(!playing())
        return;

    player.job_ended(how);
    source.remove_job();
    pause_asked= false;
    machine_task.enforce_keepout();
    forget();
}

void Program::halt(int reason)
{
    machine_task.halt(reason, name[0] == '\0' ? "script aborted" : name);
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
