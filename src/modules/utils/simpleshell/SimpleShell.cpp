/*
    This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
    Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
    Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
    You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/


#include "SimpleShell.h"

#include "libs/Kernel.h"
#include "libs/nuts_bolts.h"
#include "libs/utils.h"
#include "libs/SerialMessage.h"
#include "modules/robot/MachineTask.h"
#include "libs/StreamOutput.h"
#include "libs/Logging.h"
#include "DirHandle.h"
#include "version.h"
#include "AppendFileStream.h"
#include "FileStream.h"
#include "checksumm.h"
#include "Program.h"
#include "Script.h"
#include "modules/utils/player/Player.h"
#include "GcodeDispatch.h"
#include "SDFAT.h"
#include "md5.h"
#include "FileTransfer.h"
#include "Frame.h"
#include <mri.h>
#include <stdio.h>
#include <stdint.h>
#include <functional>
#include "PlayerTask.h"

extern "C" uint32_t  __end__;
extern "C" uint32_t  __malloc_free_list;



// support upload file type definition
#define FILETYPE	"lz"		//compressed by quicklz

// command lookup table
const SimpleShell::ptentry_t SimpleShell::commands_table[] = {
    {"ls",        &SimpleShell::ls_command,        "ls [-s] [-e] [folder] - list directory contents", SHELL},
    {"cd",        &SimpleShell::cd_command,        "cd folder - change directory"},
    {"pwd",       &SimpleShell::pwd_command,       "pwd - print current working directory", QUERY},
    {"cat",       &SimpleShell::cat_command,       "cat file [limit] [-e] [-d 10] - display file contents", SHELL},
    {"echo",      &SimpleShell::echo_command,      "echo text - display a line of text", QUERY},
    {"rm",        &SimpleShell::rm_command,        "rm file [-e] - remove a file", SHELL},
    {"mv",        &SimpleShell::mv_command,        "mv file newfile [-e] - move/rename a file"},
    {"mkdir",     &SimpleShell::mkdir_command,     "mkdir directory - create a new directory"},
    {"upload",    &SimpleShell::upload_command,    "upload filename - save incoming text to a file", SHELL},
    {"download",  &SimpleShell::download_command,  "download filename - download a file", SHELL},
    {"help",      &SimpleShell::help_command,      "help - display available commands", QUERY},
    {"?",         &SimpleShell::help_command,      "? - display available commands", QUERY},
    {"ftype",     &SimpleShell::ftype_command,     "ftype file - display file type", QUERY},
    {"version",   &SimpleShell::version_command,   "version - display firmware version", QUERY},
    {"model",     &SimpleShell::model_command,     "model - display machine model", QUERY},
    {"remount",   &SimpleShell::remount_command,   "remount - remount the filesystem"},
    {"md5sum",    &SimpleShell::md5sum_command,    "md5sum file - compute MD5 checksum", QUERY},

    // Unknown command sentinel
    {nullptr, nullptr, nullptr}
};

extern void register_system_shell();
extern void register_config_shell();

void SimpleShell::on_module_loaded()
{
    register_system_shell();
    register_config_shell();
}

SimpleShell::Registered *SimpleShell::registered = nullptr;
SimpleShell::RegisteredTable *SimpleShell::registered_tables = nullptr;

void SimpleShell::add_command(Registered &slot, const char *name, command_fn fn, void *context,
                              const char *help, Access access)
{
    slot.name = name;
    slot.command = fn;
    slot.context = context;
    slot.help = help;
    slot.access = access;
    slot.next = registered;
    registered = &slot;
}

void SimpleShell::add_commands(RegisteredTable &slot, const Command *cmds, void *context)
{
    slot.cmds = cmds;
    slot.context = context;
    slot.next = registered_tables;
    registered_tables = &slot;
}

void *SimpleShell::context_of(const char *cmd)
{
    for (const Registered *r = registered; r != nullptr; r = r->next) {
        if (strcasecmp(cmd, r->name) == 0)
            return r->context;
    }
    for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
        for (const Command *c = t->cmds; c->name != nullptr; ++c) {
            if (strcasecmp(cmd, c->name) == 0)
                return t->context;
        }
    }
    return nullptr;
}

bool SimpleShell::find(const char *cmd, Access &access) const
{
    for (const Registered *r = registered; r != nullptr; r = r->next) {
        if (strcasecmp(cmd, r->name) == 0) {
            access = r->access;
            return true;
        }
    }
    for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
        for (const Command *c = t->cmds; c->name != nullptr; ++c) {
            if (strcasecmp(cmd, c->name) == 0) {
                access = c->access;
                return true;
            }
        }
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
    for (const Registered *r = registered; r != nullptr; r = r->next) {
        if (strcasecmp(cmd, r->name) == 0) {
            r->command(r->context, r->name, args, stream);
            return true;
        }
    }
    for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
        for (const Command *c = t->cmds; c->name != nullptr; ++c) {
            if (strcasecmp(cmd, c->name) == 0) {
                c->command(t->context, c->name, args, stream);
                return true;
            }
        }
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

// Act upon an ls command
// Convert the first parameter into an absolute path, then list the files in that path
void SimpleShell::ls_command(string parameters, StreamOutput *stream)
{
    string path, opts;
    while (!parameters.empty()) {
        string s = shift_parameter(parameters);
        if (s.front() == '-') {
            opts.append(s);
        } else {
            path = s;
            if (!parameters.empty()) {
                path.append(" ");
                path.append(parameters);
            }
            break;
        }
    }

    path = absolute_from_relative(path, stream);

    DIR *d;
    struct dirent *p;
    struct tm timeinfo;
    char dirTmp[256];
    string chunk;              // entries are sent in LOAD_INFO frames, split on entry boundaries
    d = opendir(path.c_str());

    if (d != NULL) {
        while ((p = readdir(d)) != NULL) {
            if (p->d_name[0] == '.') {
                continue;
            }

            for (int i = 0; i < NAME_MAX; i++) {
                if (p->d_name[i] == ' ') p->d_name[i] = 0x01;
            }

            if (opts.find("-s", 0, 2) != string::npos) {
                get_fftime(p->d_date, p->d_time, &timeinfo);
                // Name, size, and date
                snprintf(dirTmp, sizeof(dirTmp), "%s%s %d %04d%02d%02d%02d%02d%02d\r\n",
                         string(p->d_name).c_str(), p->d_isdir ? "/" : "",
                         p->d_isdir ? 0 : p->d_fsize, timeinfo.tm_year + 1980, timeinfo.tm_mon, timeinfo.tm_mday,
                         timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
            } else {
                // Only name
                snprintf(dirTmp, sizeof(dirTmp), "%s%s\r\n", string(p->d_name).c_str(), p->d_isdir ? "/" : "");
            }

            if (chunk.size() + strlen(dirTmp) > 480) {
                stream->send(Frame::LOAD_INFO, chunk.data(), chunk.size());
                chunk.clear();
            }
            chunk.append(dirTmp);
        }
        closedir(d);

        if (!chunk.empty()) {
            stream->send(Frame::LOAD_INFO, chunk.data(), chunk.size());
        }
        stream->send(Frame::LOAD_FINISH, "Load directory finished.\r\n", 26);
    } else {
        stream->send(Frame::LOAD_ERROR, "Could not open directory!\r\n", 27);
    }
}

extern SDFAT mounter;

void SimpleShell::remount_command( string parameters, StreamOutput *stream )
{
    mounter.remount();
    stream->printf("remounted\r\n");
}

// a suspended job is not active but still reads on from its file
bool SimpleShell::being_played(const string &path, StreamOutput *stream)
{
    Program::Guard g;
    if(!program.playing() || path != program.job_name())
        return false;

    stream->printf("error:%s is being played\r\n", path.c_str());
    return true;
}

// Delete a file
void SimpleShell::rm_command( string parameters, StreamOutput *stream )
{
    string path = absolute_from_relative(shift_parameter( parameters ), stream);
    if(being_played(path, stream)) return;
    string md5_path = change_to_md5_path(path);
    string lz_path = change_to_lz_path(path);

    string toRemove = absolute_from_relative(path, stream);
    int s = remove(toRemove.c_str());
    if (s != 0) {
    	stream->printf("Could not delete %s \r\n", toRemove.c_str());
    	stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
    } else {
    	remove(absolute_from_relative(md5_path, stream).c_str());
    	remove(absolute_from_relative(lz_path, stream).c_str());
    	player_task.file_changed(toRemove.c_str());
    	stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
    }
}

// Rename a file
void SimpleShell::mv_command( string parameters, StreamOutput *stream )
{
    string from = absolute_from_relative(shift_parameter( parameters ), stream);
    string md5_from = change_to_md5_path(from);
    string lz_from = change_to_lz_path(from);
    string to = absolute_from_relative(shift_parameter(parameters), stream);
    if(being_played(from, stream) || being_played(to, stream)) return;
    string md5_to = change_to_md5_path(to);
    string lz_to = change_to_lz_path(to);

    int s = rename(from.c_str(), to.c_str());
    if (s != 0)  {
    	stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
    	stream->printf("Could not rename %s to %s\r\n", from.c_str(), to.c_str());
    } else  {
    	rename(md5_from.c_str(), md5_to.c_str());
        rename(lz_from.c_str(), lz_to.c_str());
        player_task.file_changed(from.c_str());
        player_task.file_changed(to.c_str());
        stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
		stream->printf("renamed %s to %s\r\n", from.c_str(), to.c_str());
    }
}

// Create a new directory
void SimpleShell::mkdir_command( string parameters, StreamOutput *stream )
{
    string path = absolute_from_relative(shift_parameter( parameters ), stream);
    string md5_path = change_to_md5_path(path);
    string lz_path = change_to_lz_path(path);

    int result = mkdir(path.c_str(), 0);
    if (result != 0) {
    	stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
    	stream->printf("could not create directory %s\r\n", path.c_str());
    } else {
    	mkdir(md5_path.c_str(), 0);
		mkdir(lz_path.c_str(), 0);
		stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
        stream->printf("created directory %s\r\n", path.c_str());
    }
}

// Change current absolute path to provided path
void SimpleShell::cd_command( string parameters, StreamOutput *stream )
{
    string folder = absolute_from_relative( parameters, stream );

    DIR *d;
    d = opendir(folder.c_str());
    if (d == NULL) {
        stream->printf("Could not open directory %s \r\n", folder.c_str() );
    } else {
        stream->set_cwd(folder);
        closedir(d);
    }
}

// Responds with the present working directory
void SimpleShell::pwd_command( string parameters, StreamOutput *stream )
{
    stream->printf("%s\r\n", stream->cwd().c_str());
}

// Output the contents of a file, first parameter is the filename, second is the limit ( in number of lines to output )
void SimpleShell::cat_command( string parameters, StreamOutput *stream )
{
    // Get parameters ( filename and line limit )
    string filename = absolute_from_relative(shift_parameter(parameters), stream);
    int limit = -1;
    int delay= 0;
    // parse parameters
    while (parameters != "") {
    	string s = shift_parameter(parameters);
        if ( s == "-d" ) {
            string d = shift_parameter(parameters);
            char *e = NULL;
            delay = strtol(d.c_str(), &e, 10);
            if (e <= d.c_str()) {
                delay = 0;

            }
        } else if (s != "") {
            char *e = NULL;
            limit = strtol(s.c_str(), &e, 10);
            if (e <= s.c_str())
                limit = -1;
        }
    }


    // we have been asked to delay before cat, probably to allow time to issue upload command
    if (delay > 0) {
        delay_ms(delay * 1000);
    }

    // Open file
    FILE *lp = fopen(filename.c_str(), "r");
    if (lp == NULL) {
        stream->printf("File not found: %s\r\n", filename.c_str());
        return;
    }
    // string buffer;
    char buffer[192];
    memset(buffer, 0, sizeof(buffer));
    int c;
    int newlines = 0;
    int charcnt = 0;

    while ((c = fgetc (lp)) != EOF) {
    	buffer[charcnt] = c;
        if (c == '\n') newlines ++;
        // buffer.append((char *)&c, 1);
        charcnt ++;
        if (charcnt > 190) {
            stream->send(Frame::INFO, buffer, charcnt);
            memset(buffer, 0, sizeof(buffer));
            charcnt = 0;
        }
        if ( newlines == limit ) {
            break;
        }
    };
    fclose(lp);
    lp = NULL;

    // send last line
    // if (buffer.size() > 0) {
    if (charcnt > 0) {
    	stream->send(Frame::INFO, buffer, charcnt);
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

void SimpleShell::md5sum_command( string parameters, StreamOutput *stream )
{
	string filename = absolute_from_relative(parameters, stream);

	// Open file
	FILE *lp = fopen(filename.c_str(), "r");
	if (lp == NULL) {
		stream->printf("File not found: %s\r\n", filename.c_str());
		return;
	}
	MD5 md5;
	int n;
	while ((n = transfer.hash_piece(lp, md5, this)) > 0) {}

	if (n < 0)
		stream->printf("error: could not read %s\n", filename.c_str());
	else
		stream->printf("%s %s\n", md5.finalize().hexdigest().c_str(), filename.c_str());

	fclose(lp);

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
        for (const Registered *r = registered; r != nullptr; r = r->next) {
            consider(r->name, r->help);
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

void SimpleShell::upload_command(std::string parameters, StreamOutput* stream) {
    std::string filename = absolute_from_relative(shift_parameter(parameters), stream);
    // a .lz upload replaces the file without the suffix
    if(being_played(FileTransfer::without_lz(filename), stream))
        return;

    transfer.begin(filename, stream, true);
}

void SimpleShell::download_command( string parameters, StreamOutput *stream )
{
    std::string filename = absolute_from_relative(shift_parameter(parameters), stream);

    transfer.begin(filename, stream, false);
}

void SimpleShell::cancel_transfer(StreamOutput* stream)
{
    simpleshell.transfer.cancel_if(stream);
}

void SimpleShell::transfer_frame(StreamOutput* stream, uint8_t type, const uint8_t* p,
                                 uint16_t len)
{
    simpleshell.transfer.take_frame(stream, type, p, len);
}