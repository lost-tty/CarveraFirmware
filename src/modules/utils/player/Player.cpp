/*
    This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
    Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
    Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
    You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "Player.h"

#include "SimpleShell.h"
#include "libs/StatusSummary.h"
#include "libs/StreamOutputPool.h"
#include "libs/nuts_bolts.h"
#include "libs/utils.h"
#include "SerialConsole.h"
#include "libs/Logging.h"
#include "libs/StreamOutput.h"
#include "checksumm.h"
#include "SDFAT.h"

#include "libs/MachineExec.h"
#include "DirHandle.h"
#include "Program.h"
#include "modules/utils/webserver/WebJson.h"

#include <math.h>

#include <atomic>
#include <cstddef>
#include <cmath>
#include <algorithm>

#include "mbed.h"

extern SDFAT mounter;

void Player::on_module_loaded()
{
    static const SimpleShell::Command k_cmds[] = {
        {"play",     &Player::shell, "play file - play a gcode file", SimpleShell::ACTION},
        {"progress", &Player::shell, "progress [-b] - progress of the file being played", SimpleShell::QUERY},
        {"abort",    &Player::shell, "abort - stop the machine, held or not, and close the file if one is playing", SimpleShell::ACTION},
        {"suspend",  &Player::shell, "suspend - suspend the job", SimpleShell::ACTION},
        {"resume",   &Player::shell, "resume - resume a suspended job", SimpleShell::ACTION},
        {"step",     &Player::shell, "step [over|out] - next line, over a sub, out of it", SimpleShell::ACTION},
        {"goto",     &Player::shell, "goto line - jump to a line while suspended", SimpleShell::ACTION},
        {"break",    &Player::shell, "break [line|clear] - toggle or clear job breakpoints", SimpleShell::ACTION},
        {"buffer",   &Player::shell, "buffer <gcode> - queue a gcode line to run before the next file line", SimpleShell::ACTION},
        {"job",      &Player::shell, "job status|load|unload", SimpleShell::ACTION},
        {nullptr, nullptr, nullptr, SimpleShell::ACTION},
    };
    SimpleShell::add_commands(shell_table, k_cmds, this);
}

unsigned long Player::calculate_elapsed_secs()
{
    sample_runtime();
    return (run_ticks + configTICK_RATE_HZ / 2) / configTICK_RATE_HZ;
}

void Player::sample_runtime()
{
    TickType_t now = xTaskGetTickCount();
    ExecProgress ep = machine_exec.progress();
    if (program.playing() && !program.paused() && !ep.feed_hold && !ep.halted) {
        run_ticks += now - sampled_at;
    }
    sampled_at = now;
}


// Host-side M-codes handled directly in Program/Player rather than submitted to MachineExec.
// Pause codes (M0/M1/M600) wait for prior motion to drain before running.
bool Player::is_host_mcode(unsigned m, uint8_t subcode, bool &needs_drain) const
{
    if(subcode != 0)
        return false;
    switch(m) {
        case 0: case 1: case 600:
            needs_drain = true;
            return true;
        case 27: case 333: case 334: case 601:
            needs_drain = false;
            return true;
        default:
            return false;
    }
}

void Player::run_host_mcode(unsigned m, const char *msg)
{
    switch(m) {
        case 0:
            program.ask_pause(msg);
            break;
        case 600:
            program.pause_all(msg);
            break;
        case 1:
            if(m1_stops)
                program.ask_pause(msg);
            break;
        case 27:
            progress_command("-b", &console_bus);
            break;
        case 333:
        case 334:
            m1_stops = (m == 334);
            printk("turning optional stop mode %s\r\n", m1_stops ? "on" : "off");
            break;
        case 601:
            resume(&console_bus);
            break;
    }
}

// When a new line is received, check if it is a command, and if it is, act upon it
const Player::Cmd Player::COMMANDS[] = {
    {"play",     &Player::play_command},
    {"progress", &Player::progress_command},
    {"abort",    &Player::abort_command},
    {"suspend",  &Player::suspend_command},
    {"resume",   &Player::resume_command},
    {"step",     &Player::step_command},
    {"goto",     &Player::goto_command},
    {"break",    &Player::break_command},
    {"buffer",   &Player::buffer_command},
    {"job",      &Player::job_command},
    {nullptr,    nullptr},
};

void Player::shell(void *self, const char *name, std::string args, StreamOutput *stream)
{
    if(machine_exec.progress().halted && strcmp(name, "job") != 0) {
        stream->errorf("Alarm lock");
        return;
    }

    Player *me= static_cast<Player *>(self);
    for (const Cmd *c= COMMANDS; c->name != nullptr; ++c) {
        if(strcmp(c->name, name) == 0) { (me->*(c->fn))(args, stream); return; }
    }
}

void Player::buffer_command( string parameters, StreamOutput *stream )
{
    string err;
    if (!program.buffer_line(parameters, stream, err)) {
        stream->errorf("%s", err.c_str());
        return;
    }
    stream->printf("Command buffered: %s\r\n", parameters.c_str());
}

bool Player::open_job(const string &path, StreamOutput *stream)
{
    Program::Guard g;
    if (program.in_sub() || ((program.busy() || program.suspended()) && !program.loaded())) {
        stream->errorf("Job active, stop or unload first");
        return false;
    }

    if (machine_exec.progress().jogging) {
        stream->errorf("busy, jogging");
        return false;
    }

    string err;
    if (!program.load_job(path, err)) {
        stream->errorf("%s", err.c_str());
        return false;
    }

    last = Last::none();
    m1_stops = false;
    run_ticks = 0;
    sampled_at = xTaskGetTickCount();
    return true;
}

static bool homed(StreamOutput *stream)
{
    if (machine_exec.progress().homed)
        return true;

    stream->errorf("Machine has not been homed, home first");
    return false;
}

void Player::play_command( string parameters, StreamOutput *stream )
{
    Program::Guard g;
    string name = shift_parameter(parameters);
    if (name.empty() && (program.busy() || program.suspended())) {
        resume_command("", stream);
        return;
    }

    string path = name.empty() ? last.path : absolute_from_relative(name, stream);
    if (path.empty()) {
        stream->errorf("no job to play");
        return;
    }

    if (!homed(stream) || !open_job(path, stream))
        return;

    program.resume();
    stream->printf("Playing %s\r\n", path.c_str());
    if (program.job_size() == 0) {
        stream->printf("WARNING - Could not get file size\r\n");
    } else {
        stream->printf("  File size %u\r\n", program.job_size());
    }
}

void Player::job_load( string parameters, StreamOutput *stream )
{
    string path = absolute_from_relative(shift_parameter(parameters), stream);
    if (open_job(path, stream)) {
        stream->printf("Loaded %s\r\n", path.c_str());
    }
}

void Player::job_unload( string, StreamOutput *stream )
{
    bool ok;
    {
        Program::Guard g;
        ok = program.unload();
        if (ok) {
            last = Last::none();
            m1_stops = false;
        }
    }
    if (ok) stream->printf("Unloaded\r\n");
    else stream->errorf("busy, abort first");
}

void Player::break_command( string parameters, StreamOutput *stream )
{
    string arg = shift_parameter(parameters);
    if (arg == "clear") {
        program.clear_breakpoints();
        stream->printf("Breakpoints cleared\r\n");
        return;
    }
    if (!arg.empty()) {
        char *ptr = nullptr;
        unsigned long line = strtoul(arg.c_str(), &ptr, 10);
        if (ptr == arg.c_str() || line == 0) {
            stream->errorf("bad line number");
            return;
        }
        unsigned bp_line = (unsigned)line;
        bool added = false;
        const char *err = nullptr;
        if (!program.toggle_breakpoint(bp_line, added, &err)) {
            stream->errorf("%s", err ? err : "cannot set breakpoint");
            return;
        }
        stream->printf("Breakpoint %s at line %u\r\n", added ? "set" : "removed", bp_line);
        return;
    }
    uint32_t bps[Program::MAX_BREAKPOINTS];
    unsigned n = program.get_breakpoints(bps);
    if (n == 0) {
        stream->printf("No breakpoints\r\n");
        return;
    }
    stream->printf("Breakpoints:");
    for (unsigned i = 0; i < n; i++) stream->printf(" %lu", (unsigned long)bps[i]);
    stream->printf("\r\n");
}

// Goto a certain line when playing or stopped on a file
void Player::goto_command( string parameters, StreamOutput *stream )
{
    Program::Guard g;
    if (program.in_sub()) {
        stream->errorf("script running");
        return;
    }
    if (!program.busy() && !program.suspended()) {
        if (last.path.empty()) {
            stream->errorf("Missing file handle!");
            return;
        }
        if (!open_job(last.path, stream))
            return;
    }

    if (!program.suspended()) {
        stream->errorf("Can only jump when pausing!");
        return;
    }

    if (!program.playing()) {
        stream->errorf("Missing file handle!");
        return;
    }

    string line_str = shift_parameter(parameters);
    if (!line_str.empty()) {
        char *ptr = NULL;
        unsigned long line = strtol(line_str.c_str(), &ptr, 10);
        if(line < 1) line = 1;
        string err;
        if (!program.jump(line, err)) {
            stream->errorf("%s", err.c_str());
            return;
        }
        stream->printf("Goto line %lu...\r\n", line);
        machine_exec.stop();
    }
}

void Player::progress_command( string parameters, StreamOutput *stream )
{

    // get options
    string options = shift_parameter( parameters );
    bool sdprinting= options.find_first_of("Bb") != string::npos;

    if(!program.playing()) {
        stream->printf("Not currently playing\r\n");
        return;
    }

    unsigned size = program.job_size(), read = program.job_read();
    if(size > 0) {
        unsigned long est = 0;
        unsigned long elapsed_secs = calculate_elapsed_secs();
        if(elapsed_secs > 10) {
            unsigned long bytespersec = read / elapsed_secs;
            if(bytespersec > 0)
                est = (size - read) / bytespersec;
        }

        float pcnt = read * 100.0F / size;
        // If -b or -B is passed, report in the format used by Marlin and the others.
        if (!sdprinting) {
            stream->printf(est > 0 ? "file: %s, %u %% complete, elapsed time: %02lu:%02lu:%02lu, est time: %02lu:%02lu:%02lu\r\n"
                                   : "file: %s, %u %% complete, elapsed time: %02lu:%02lu:%02lu\r\n",
                           program.job_name(), (unsigned int)roundf(pcnt),
                           elapsed_secs / 3600, (elapsed_secs % 3600) / 60, elapsed_secs % 60,
                           est / 3600, (est % 3600) / 60, est % 60);
        } else {
            stream->printf("SD printing byte %u/%u\r\n", read, size);
        }

    } else {
        stream->printf("File size is unknown\r\n");
    }
}

namespace {
struct HostProgress {
    uint32_t played_lines;
    uint8_t percent;
    uint32_t elapsed_secs;
    bool active;
};
HostProgress host_progress[2]{};
std::atomic<uint32_t> host_progress_seq{0};

void publish_host_progress(const HostProgress &p)
{
    uint32_t next = host_progress_seq.load(std::memory_order_relaxed) + 1;
    host_progress[next & 1u] = p;
    host_progress_seq.store(next, std::memory_order_release);
}

bool read_host_progress(HostProgress &p)
{
    uint32_t s1, s2;
    do {
        s1 = host_progress_seq.load(std::memory_order_acquire);
        p = host_progress[s1 & 1u];
        std::atomic_thread_fence(std::memory_order_acquire);
        s2 = host_progress_seq.load(std::memory_order_relaxed);
    } while (s1 != s2);
    return p.active;
}
} // namespace

uint8_t Player::host_state() const
{
    uint8_t hs = program.host_job_state();
    if (hs & Program::HOST_PAUSED) {
        ExecProgress ep = machine_exec.progress();
        if (ep.fence_settled && ep.fence_reached && (ep.fence_any || ep.idle))
            return SUSPEND;
    }
    return (hs & Program::HOST_RUNNING) ? RUN : IDLE;
}

size_t Player::status_fields(char *buf, size_t cap) const
{
    HostProgress p;
    if (!read_host_progress(p) || cap == 0)
        return 0;
    int w = snprintf(buf, cap, "|P:%lu,%d,%lu,1",
                     (unsigned long)p.played_lines, (int)p.percent,
                     (unsigned long)p.elapsed_secs);
    if (w <= 0)
        return 0;
    return (size_t)w < cap ? (size_t)w : cap - 1;
}

bool Player::get_progress(uint32_t &played_lines, uint8_t &percent, uint32_t &elapsed_secs) const
{
    HostProgress p;
    if (!read_host_progress(p))
        return false;
    played_lines = p.played_lines;
    percent = p.percent;
    elapsed_secs = p.elapsed_secs;
    return true;
}

void Player::service()
{
    Program::Guard g;
    sample_runtime();
    if(program.job_size() == 0) {
        publish_host_progress({0, 0, 0, false});
    } else {
        uint8_t pct = (uint8_t)roundf(program.job_read() * 100.0F / program.job_size());
        publish_host_progress({
            program.played_line(),
            pct,
            (uint32_t)((run_ticks + configTICK_RATE_HZ / 2) / configTICK_RATE_HZ),
            true,
        });
    }
}

const SimpleShell::Sub<Player> Player::JOB_SUBS[] = {
    {"status", &Player::job_status, "job state"},
    {"load",   &Player::job_load,   "<file>: load without starting"},
    {"unload", &Player::job_unload, "unload loaded or finished job"},
    {nullptr, nullptr, nullptr},
};

void Player::job_command( string parameters, StreamOutput *stream )
{
    SimpleShell::dispatch(this, JOB_SUBS, "job", parameters, stream);
}

const char *Player::phase_name() const
{
    if (program.loaded() && !program.in_sub())
        return "loaded";

    if (program.paused() && !program.running())
        return "pause";

    return machine_exec.progress().feed_hold ? "hold" : "run";
}

static const char *flags()
{
    return program.stepping() ? "single" : "-";
}

// "<role> <phase> <outcome> <flags> <line> <read> <secs> <size> <path>"
static void print_head(StreamOutput *stream, const char *phase, const char *outcome,
                       unsigned long secs, const Program::Head &h)
{
    stream->printf("%s %s %s %s %u %u %lu %lx %s\r\n", h.job ? "file" : "script", phase,
                   outcome, flags(), h.line, h.read, secs, (unsigned long)h.size, h.path);
    string args = program.args(h);
    if (!args.empty()) {
        stream->printf("args %s\r\n", args.c_str());
    }
}

static void print_breakpoints(StreamOutput *stream)
{
    uint32_t bps[Program::MAX_BREAKPOINTS];
    unsigned n = program.get_breakpoints(bps);
    if (n == 0) return;
    stream->printf("bp");
    for (unsigned i = 0; i < n; i++) stream->printf(" %lu", (unsigned long)bps[i]);
    stream->printf("\r\n");
}

void Player::job_status( string, StreamOutput *stream )
{
    Program::Guard g;
    if (!program.busy() && last.path.empty()) {
        stream->printf("none idle - %s 0 0 0 - -\r\n", flags());
        print_breakpoints(stream);
        return;
    }
    if (!program.busy()) {
        static const char *const NAMES[] = {"done", "stopped", "halted"};
        print_head(stream, "idle", NAMES[last.how], last.secs, last.head);
        print_breakpoints(stream);
        return;
    }
    Program::Head heads[script::Runner::MAX_DEPTH];
    unsigned n = program.heads(heads);
    unsigned long secs = calculate_elapsed_secs();
    for (unsigned i = 0; i < n; i++) {
        print_head(stream, phase_name(), "-", secs, heads[i]);
    }
    print_breakpoints(stream);
}

size_t Player::format_job_json(char *buf, size_t cap)
{
    Program::Guard g;
    WebJson::Buf b(buf, cap);
    auto write_bps = [&]() {
        uint32_t bps[Program::MAX_BREAKPOINTS];
        unsigned nb = program.get_breakpoints(bps);
        b.raw(",\"bps\":[");
        for (unsigned i = 0; i < nb; ++i) {
            if (i > 0) b.ch(',');
            b.fmt("%lu", (unsigned long)bps[i]);
        }
        b.ch(']');
    };

    if (!program.busy() && last.path.empty()) {
        b.raw("{\"known\":false,\"stack\":[],\"args\":\"\"");
        write_bps();
        b.ch('}');
        return b.overflow() ? 0 : b.len();
    }
    if (!program.busy()) {
        static const char *const NAMES[] = {"done", "stopped", "halted"};
        b.raw("{\"known\":true,\"phase\":\"idle\",\"outcome\":");
        b.str(NAMES[last.how]);
        b.fmt(",\"stepping\":%s,\"line\":%lu,\"read\":%lu,\"secs\":%lu,\"size\":%lu,\"path\":",
              program.stepping() ? "true" : "false",
              (unsigned long)last.head.line, (unsigned long)last.head.read,
              (unsigned long)last.secs, (unsigned long)last.head.size);
        b.str(last.head.path);
        b.raw(",\"args\":\"\"");
        write_bps();
        b.raw(",\"stack\":[]}");
        return b.overflow() ? 0 : b.len();
    }
    Program::Head heads[script::Runner::MAX_DEPTH];
    unsigned n = program.heads(heads);
    if (n == 0) {
        b.raw("{\"known\":false,\"stack\":[],\"args\":\"\"");
        write_bps();
        b.ch('}');
        return b.overflow() ? 0 : b.len();
    }
    unsigned long secs = calculate_elapsed_secs();
    const char *ph = phase_name();
    const Program::Head &h0 = heads[0];
    bool has_job = h0.job;
    string a0 = has_job ? program.args(h0) : "";

    b.fmt("{\"known\":%s,\"phase\":", has_job ? "true" : "false");
    b.str(ph);
    b.fmt(",\"outcome\":\"-\",\"stepping\":%s,\"line\":%lu,\"read\":%lu,\"secs\":%lu,\"size\":%lu,\"path\":",
          program.stepping() ? "true" : "false",
          (unsigned long)h0.line, (unsigned long)h0.read,
          (unsigned long)secs, (unsigned long)(has_job ? h0.size : 0u));
    b.str(has_job ? h0.path : "");
    b.raw(",\"args\":");
    b.str(a0.c_str());
    write_bps();
    b.raw(",\"stack\":[");
    bool first = true;
    for (unsigned i = has_job ? 1u : 0u; i < n; ++i) {
        if (!first) b.ch(',');
        first = false;
        string ai = program.args(heads[i]);
        b.raw("{\"path\":");
        b.str(heads[i].path);
        b.raw(",\"phase\":");
        b.str(ph);
        b.fmt(",\"line\":%lu,\"args\":", (unsigned long)heads[i].line);
        b.str(ai.c_str());
        b.ch('}');
    }
    b.raw("]}");
    return b.overflow() ? 0 : b.len();
}

// the job ended, was stopped or the machine halted
void Player::job_ended(Program::Outcome how)
{
    unsigned long secs = calculate_elapsed_secs();
    unsigned line = program.played_line();
    last = Last{{nullptr, program.job_size(), line, line, true, -1}, program.job_name(), how,
                secs};
    last.head.path = last.path.c_str();
    printk("%s ran for %02lu:%02lu:%02lu\n", program.job_name(),
           secs / 3600, (secs % 3600) / 60, secs % 60);
    m1_stops = false;
}

// stops whatever the machine is doing, held or not, and closes the file if one is open: a hold
// in MDI has no other way out than this
void Player::abort_command( string parameters, StreamOutput *stream )
{
    bool file= program.busy();
    program.stop(); // the file and any script on top of it, or a script alone
    program.drop_buffered();

    if(machine_exec.progress().halted) {
        printk("Aborted by halt\n");
        return;
    }

    if (parameters.empty()) {
        machine_exec.stop(true);
        stream->printf(file ? "Aborted playing or paused file. \r\n" : "Stopped\r\n");
    }
}


/*
bool Player::check_cluster(const char *gcode_str, float *x_value, float *y_value, float *distance, float *slope, float *s_value)
{
	float new_slope = 0.0;
	bool is_cluster = false;
	Gcode *gcode = new Gcode(gcode_str, &StreamOutput::NullStream);
	if (!gcode->has_m() && gcode->has_g() && gcode->g() == 1) {
		*x_value = gcode->get_value('X');
		*y_value = gcode->get_value('Y');
		*s_value = gcode->get_value('S');
		*distance = sqrtf((*x_value) * (*x_value) + (*y_value) * (*y_value));
		if (*x_value == 0) {
			new_slope = *y_value > 0 ? 1000 : -1000;
		} else if (*y_value == 0) {
			new_slope = *x_value > 0 ? 0.001 : -0.001;
		} else {
			new_slope = *y_value / *x_value;
		}
		if ((*distance) < 1.0 && fabs (new_slope - *slope) < 0.1) {
			is_cluster = true;
		}
		*slope = new_slope;
	}
	delete gcode;

	return is_cluster;
}
*/

void Player::suspend_command(string parameters, StreamOutput *stream )
{
    suspend(stream);
}

void Player::suspend(StreamOutput *stream)
{
    if (program.suspended()) {
        stream->errorf("Already suspended!");
        return;
    }

    if(!program.busy()) {
        stream->errorf("Can not suspend when not playing file!");
        return;
    }

    // a tool change or other script is half way in a job; pause at the next file line instead
    if (program.playing() && program.in_sub()) {
        program.ask_pause();
        stream->printf("Suspending after the running script...\n");
        return;
    }
    suspend_now();
}

void Player::suspend_now()
{
    program.suspend();
    printk("Suspended, resume to continue playing\n");
}

void Player::resume_command(string parameters, StreamOutput *stream )
{
    resume(stream);
}

void Player::resume(StreamOutput *stream)
{
    Program::Guard g;
    if (program.cancel_pause()) {
        stream->printf("Suspend cancelled\n");
        return;
    }
    if (program.loaded() && program.in_sub() && program.running()) {
        stream->errorf("script running");
        return;
    }
    if(!program.suspended()) {
        stream->errorf("Not suspended");
        return;
    }

    if (program.loaded() && !program.in_sub() && !homed(stream))
        return;

    program.resume();
    stream->printf("Playing file resumed\n");
}

void Player::step_command(string parameters, StreamOutput *stream)
{
    string how = shift_parameter(parameters);
    if (how != "" && how != "over" && how != "out") {
        stream->errorf("step [over|out]");
        return;
    }

    Program::Guard g;
    if (program.loaded() && program.in_sub()) {
        stream->errorf("script running");
        return;
    }

    // a feed hold on a job or a script counts as suspended
    if (!program.suspended() && !(program.busy() && machine_exec.progress().feed_hold)) {
        stream->errorf("Not suspended");
        return;
    }

    if (program.loaded() && !homed(stream))
        return;

    Program::Step step = how == "over" ? Program::OVER : how == "out" ? Program::OUT : Program::INTO;
    if (!program.step(step))
        stream->errorf("the last step still runs");
}