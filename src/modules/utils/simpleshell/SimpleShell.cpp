/*
    This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
    Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
    Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
    You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/


#include "SimpleShell.h"

#include "libs/Kernel.h"
#include "libs/utils.h"
#include "libs/SerialMessage.h"
#include "modules/robot/MachineTask.h"
#include "libs/StreamOutput.h"
#include "libs/Logging.h"
#include "version.h"
#include "Script.h"
#include "GcodeDispatch.h"
#include "Frame.h"
#include "PlayerTask.h"

#include <cctype>
#include <cstring>

// support upload file type definition
#define FILETYPE	"lz"		//compressed by quicklz

// command lookup table
const SimpleShell::ptentry_t SimpleShell::commands_table[] = {
    {"echo",      &SimpleShell::echo_command,      "echo text - display a line of text", QUERY},
    {"help",      &SimpleShell::help_command,      "help - display available commands", QUERY},
    {"?",         &SimpleShell::help_command,      "? - display available commands", QUERY},
    {"ftype",     &SimpleShell::ftype_command,     "ftype file - display file type", QUERY},
    {"version",   &SimpleShell::version_command,   "version - display firmware version", QUERY},
    {"model",     &SimpleShell::model_command,     "model - display machine model", QUERY},

    // Unknown command sentinel
    {nullptr, nullptr, nullptr, ACTION}
};

extern void register_file_shell();
extern void register_system_shell();
extern void register_config_shell();

void SimpleShell::on_module_loaded()
{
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
    for (const ptentry_t *p = commands_table; p->command != nullptr; ++p) {
        if (strcasecmp(cmd, p->name) == 0) {
            access = p->access;
            return true;
        }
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
    for (const ptentry_t *p = commands_table; p->command != nullptr; ++p) {
        if (strcasecmp(cmd, p->name) == 0) {
            (this->*(p->command))(args, stream);
            return true;
        }
    }
    return false;
}

// When a new line is received, check if it is a command, and if it is, act upon it
// the single characters that act at once, from any console
bool SimpleShell::control_char(char c, StreamOutput *stream)
{
    switch (c) {
        case '?':
            THEKERNEL->send_query(stream, Frame::INFO);
            return true;
        case '*':
            THEKERNEL->send_diagnose(stream, Frame::INFO);
            return true;
        case 'X' - 'A' + 1: // ^X
            machine_task.abort(MANUAL, "stopped");
            printk("ALARM: Abort during cycle\n");
            return true;
        case 'Y' - 'A' + 1: // ^Y: stop continuous jog and ack
            machine_task.abort_jog();
            if (stream) stream->printf("^Y\n");
            return true;
        case 'Z' - 'A' + 1: // ^Z: keepalive for continuous jog
            machine_task.renew_jog(1000);
            return true;
        case '!':
            machine_task.hold(true);
            return true;
        case '~':
            machine_task.hold(false);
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
    SerialMessage new_message{stream, line, 0};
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
        player_task.run_line({stream, std::string(mcode) + possible_command.substr(i + 2), 0});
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
                machine_task.unlock(new_message.stream);
                break;

            case '#':
                parse_command("$#", "", new_message.stream);
                break;

            case 'H':
                gcode_dispatch.home(new_message.stream);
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

// echo commands
void SimpleShell::echo_command( string parameters, StreamOutput *stream )
{
    //send to all streams
    printk("echo: %s\r\n", parameters.c_str());
}

// Print the types of files we support for uploading
void SimpleShell::ftype_command( string parameters, StreamOutput *stream )
{
	stream->printf("ftype = %s\n", FILETYPE);
}

void SimpleShell::version_command( string parameters, StreamOutput *stream )
{
	stream->printf("version = %s\n", VERSION);
}

void SimpleShell::model_command( string parameters, StreamOutput *stream )
{
	// model, model id, feature bits (bit 2: ATC), wireless probe address
	stream->printf("model = %s, %d, %d, %d\n", "C1", 1, 4, 0);
}

void SimpleShell::help_command(string parameters, StreamOutput *stream)
{
    stream->printf("Commands:\r\n");
    const char *last = "";
    while (true) {
        const char *name = nullptr, *help = nullptr;
        auto consider = [&](const char *n, const char *h) {
            if (h == nullptr)
                return;
            if (strcasecmp(n, last) > 0 && (name == nullptr || strcasecmp(n, name) < 0)) {
                name = n;
                help = h;
            }
        };
        for (const ptentry_t *cmd = commands_table; cmd->name != nullptr; ++cmd) {
            consider(cmd->name, cmd->help);
        }
        for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
            for (const Command *c = t->cmds; c->name != nullptr; ++c) {
                consider(c->name, c->help);
            }
        }
        if (name == nullptr)
            return;

        stream->printf("%s\r\n", help);
        last = name;
    }
}