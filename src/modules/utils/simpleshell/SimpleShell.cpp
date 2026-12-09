/*
    This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
    Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
    Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
    You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/


#include "SimpleShell.h"

#include "libs/StatusSummary.h"
#include "libs/utils.h"
#include "libs/SerialMessage.h"
#include "libs/MachineExec.h"
#include "libs/StreamOutput.h"
#include "libs/Logging.h"
#include "version.h"
#include "Script.h"
#include "Program.h"
#include "Frame.h"
#include "PlayerTask.h"

#include <cctype>
#include <cstring>

// support upload file type definition
#define FILETYPE	"lz"		//compressed by quicklz

static SimpleShell::RegisteredTable core_table;

static void echo_cmd(void *, const char *, string parameters, StreamOutput *)
{
    printk("echo: %s\r\n", parameters.c_str());
}

static void ftype_cmd(void *, const char *, string, StreamOutput *stream)
{
    stream->printf("ftype = %s\n", FILETYPE);
}

static void version_cmd(void *, const char *, string, StreamOutput *stream)
{
    stream->printf("version = %s\n", VERSION);
}

static void model_cmd(void *, const char *, string, StreamOutput *stream)
{
    // model, model id, feature bits (bit 2: ATC), wireless probe address
    stream->printf("model = %s, %d, %d, %d\n", "C1", 1, 4, 0);
}

static void jog_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    uint8_t n_motors = machine_exec.progress().axes;
    if (n_motors == 0) {
        stream->printf("error:jog refused\n");
        return;
    }

    enum { STEP, HELD, STOP } want = STEP;
    float scale = 1.0F;
    float delta[6] = {};

    if (parameters.empty()) {
        stream->printf("usage: $J [-c] X0.01 [F0.5] - axis can be XYZABC, optional speed is a "
                       "scale of max_rate. -c runs until -s stops it or it reaches a limit\n");
        return;
    }

    bool any_delta = false;
    while (!parameters.empty()) {
        string p = shift_parameter(parameters);
        if (p.empty()) continue;

        if (p == "-c" || p == "-s") {
            if (want != STEP) { stream->printf("error:-c and -s are opposites\n"); return; }
            want = p == "-c" ? HELD : STOP;
            continue;
        }

        char ax = toupper(p[0]);
        if (ax == 'F') {
            scale = strtof(p.substr(1).c_str(), nullptr);
            continue;
        }

        if (!((ax >= 'X' && ax <= 'Z') || (ax >= 'A' && ax <= 'C'))) {
            stream->printf("error:bad axis %c\n", ax);
            return;
        }

        uint8_t a = ax >= 'X' ? ax - 'X' : ax - 'A' + 3;
        if (a >= n_motors || a >= 6) {
            stream->printf("error:axis out of range %c\n", ax);
            return;
        }

        delta[a] = strtof(p.substr(1).c_str(), nullptr);
        if (delta[a] != 0.0F) any_delta = true;
    }

    bool ok = true;
    switch (want) {
        case STOP: machine_exec.abort_jog(); break;
        case HELD: ok = machine_exec.submit_jog(delta, n_motors, scale, true, 300); break;
        case STEP: ok = any_delta && machine_exec.submit_jog(delta, n_motors, scale); break;
    }
    if (!ok) stream->printf("error:jog refused\n");
}

extern void register_file_shell();
extern void register_system_shell();
extern void register_config_shell();

void SimpleShell::on_module_loaded()
{
    static const Command k_cmds[] = {
        { "echo",    echo_cmd,    "echo text - display a line of text", QUERY },
        { "help",    help_cmd,    "help - display available commands",  QUERY },
        { "?",       help_cmd,    "? - display available commands",     QUERY },
        { "ftype",   ftype_cmd,   "ftype file - display file type",     QUERY },
        { "version", version_cmd, "version - display firmware version", QUERY },
        { "model",   model_cmd,   "model - display machine model",      QUERY },
        { "$J",      jog_cmd,     nullptr,                              SHELL },
        { nullptr, nullptr, nullptr, ACTION },
    };
    add_commands(core_table, k_cmds, nullptr);
    register_file_shell();
    register_system_shell();
    register_config_shell();
}

SimpleShell::RegisteredTable *SimpleShell::registered_tables = nullptr;

void SimpleShell::add_commands(RegisteredTable &slot, const Command *cmds, void *context)
{
    slot.cmds = cmds;
    slot.context = context;
    slot.next = registered_tables;
    registered_tables = &slot;
}

static const SimpleShell::Command *find_registered(const SimpleShell::RegisteredTable *head,
                                                   const char *cmd, void **ctx = nullptr)
{
    for (const SimpleShell::RegisteredTable *t = head; t != nullptr; t = t->next) {
        for (const SimpleShell::Command *c = t->cmds; c->name != nullptr; ++c) {
            if (strcasecmp(cmd, c->name) == 0) {
                if (ctx != nullptr)
                    *ctx = t->context;
                return c;
            }
        }
    }
    return nullptr;
}

void *SimpleShell::context_of(const char *cmd)
{
    void *ctx = nullptr;
    find_registered(registered_tables, cmd, &ctx);
    return ctx;
}

bool SimpleShell::find(const char *cmd, Access &access) const
{
    if (const Command *c = find_registered(registered_tables, cmd)) {
        access = c->access;
        return true;
    }
    return false;
}

bool SimpleShell::parse_command(const char *cmd, std::string args, StreamOutput *stream)
{
    void *ctx = nullptr;
    if (const Command *c = find_registered(registered_tables, cmd, &ctx)) {
        c->command(ctx, c->name, args, stream);
        return true;
    }
    return false;
}

// When a new line is received, check if it is a command, and if it is, act upon it
// the single characters that act at once, from any console
bool SimpleShell::control_char(char c, StreamOutput *stream)
{
    switch (c) {
        case '?':
            status_send_query(stream, Frame::INFO);
            return true;
        case '*':
            status_send_diagnose(stream, Frame::INFO);
            return true;
        case 'X' - 'A' + 1: // ^X
            machine_exec.halt(MachineExec::HALT_MANUAL, "stopped");
            printk("ALARM: Abort during cycle\n");
            return true;
        case 'Y' - 'A' + 1: // ^Y: stop continuous jog and ack
            machine_exec.abort_jog();
            if (stream) stream->printf("^Y\n");
            return true;
        case 'Z' - 'A' + 1: // ^Z: keepalive for continuous jog
            machine_exec.renew_jog(1000);
            return true;
        case '!':
            machine_exec.hold(true);
            return true;
        case '~':
            machine_exec.hold(false);
            return true;
    }
    return false;
}

void SimpleShell::run(const std::string &line, StreamOutput *stream)
{
    simpleshell.run_command(line, stream);
}

void SimpleShell::run_command(const std::string &line, StreamOutput *stream)
{
    SerialMessage new_message{stream, line};
    string possible_command = line;

    size_t i = possible_command.find_first_not_of(" \t");
    if(i == string::npos) {
        return;
    }
    // ?, !, ~ and friends act the moment they arrive, from any console
    if(possible_command.find_first_not_of(" \t", i + 1) == string::npos && control_char(possible_command[i], stream)) return;
    if((!islower(possible_command[i]) && possible_command[i] != '$')
       || script::is_control(possible_command.c_str() + i)) {
        player_task.run_line(new_message);
        return;
    }
    if(possible_command[i] == '$' && i + 1 < possible_command.size()
       && (possible_command[i + 1] == 'F' || possible_command[i + 1] == 'O')
       && (i + 2 == possible_command.size() || possible_command[i + 2] == ' ' || possible_command[i + 2] == '\t')) {
        const char *mcode = possible_command[i + 1] == 'F' ? "M220" : "M223";
        player_task.run_line({stream, std::string(mcode) + possible_command.substr(i + 2)});
        return;
    }
    size_t end= possible_command.find_first_of(" \t", i);
    std::string word= possible_command.substr(i, end == string::npos ? string::npos : end - i);
    if(!player_task.on_task() && PlayerTask::on_player(word.c_str())) {
        player_task.run_command(line, stream);
        return;
    }

    // one frame for the command's output instead of one per printf
    StreamOutput::Gather gather(stream);

    // it is a grbl compatible command
    if(possible_command[0] == '$' && possible_command.size() >= 2) {
        switch(possible_command[1]) {
            case 'G':
            case 'I':
                parse_command("get", "state", new_message.stream);
                break;

            case 'X':
                program.unlock();
                break;

            case '#':
                parse_command("$#", "", new_message.stream);
                break;

            case 'H':
                program.home(new_message.stream);
                break;

            case 'S':
                parse_command("switch", possible_command, new_message.stream);
                break;

            case 'J':
                shift_parameter(possible_command);
                parse_command("$J", possible_command, new_message.stream);
                break;

            default:
                new_message.stream->printf("error:Invalid statement\n");
                break;
        }

    }else{

        //new_message.stream->printf("Received %s\r\n", possible_command.c_str());
        string cmd = shift_parameter(possible_command);

        if (cmd.substr(0, 2) == "ok") {
            // probably an echo so ignore the whole line

        } else if(!parse_command(cmd.c_str(), possible_command, new_message.stream)) {
            new_message.stream->printf("error:Unsupported command - %s\n", cmd.c_str());
        }
    }
}

void SimpleShell::help_cmd(void *, const char *, string, StreamOutput *stream)
{
    stream->printf("Commands:\r\n");
    const char *last = "";
    while (true) {
        const char *name = nullptr, *help = nullptr;
        for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
            for (const Command *c = t->cmds; c->name != nullptr; ++c) {
                if (c->help != nullptr && strcasecmp(c->name, last) > 0 &&
                    (name == nullptr || strcasecmp(c->name, name) < 0)) {
                    name = c->name;
                    help = c->help;
                }
            }
        }
        if (name == nullptr)
            return;

        stream->printf("%s\r\n", help);
        last = name;
    }
}