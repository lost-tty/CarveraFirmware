/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include "Module.h"
#include "utils.h"
#include "FileTransfer.h"
#include "SoftTimer.h"

#include <functional>
#include <string>
#include <cstdint>

#include "FreeRTOS.h"
#include "timers.h"

using std::string;

class StreamOutput;

class SimpleShell : public Module
{
public:
    template<class T> struct Sub {
        const char *name;
        void (T::*fn)(std::string args, StreamOutput *stream);
        const char *help;
    };

    template<class T> static void dispatch(T *self, const Sub<T> *subs, const char *cmd, std::string args, StreamOutput *stream)
    {
        std::string what = shift_parameter(args);
        for (const Sub<T> *s = subs; s->fn != nullptr; ++s) {
            if (what == s->name) {
                (self->*(s->fn))(args, stream);
                return;
            }
        }
        for (const Sub<T> *s = subs; s->fn != nullptr; ++s) {
            stream->printf("%s %s - %s\r\n", cmd, s->name, s->help);
        }
    }

    typedef void (*command_fn)(void *context, const char *name, std::string args, StreamOutput *stream);

    // What a command does: a QUERY changes nothing and may be run by anything that repeats
    // or prefetches (an HTTP GET); an ACTION, the default, only on purpose; a SHELL command is
    // the console's alone, HTTP having its own verb for it (ls, cat, rm, upload, download).
    enum Access : uint8_t { ACTION, QUERY, SHELL };

    static constexpr const char *CONFIG_PATH = "/sd/config.txt";

    struct Registered {
        const char *name;
        command_fn command;
        void *context;
        const char *help;
        Registered *next;
        Access access;
    };
    struct Command {
        const char *name;
        command_fn command;
        const char *help;
        Access access;
    };
    struct RegisteredTable {
        const Command *cmds;
        void *context;
        RegisteredTable *next;
    };
    static void add_command(Registered &slot, const char *name, command_fn fn, void *context,
                            const char *help, Access access = ACTION);
    static void add_commands(RegisteredTable &slot, const Command *cmds, void *context);
    // false: no such command
    bool find(const char *cmd, Access &access) const;
    static void run(const std::string &line, StreamOutput *stream);
    static bool control_char(char c, StreamOutput *stream);
    void run_command(const std::string &line, StreamOutput *stream);
    SimpleShell() {}

    void on_module_loaded();

    void service_transfer() { transfer.service(); }
    SharedBuffer& transfer_buffer() { return transfer.shared; }
    static void cancel_transfer(StreamOutput* s);
    static void transfer_frame(StreamOutput* s, uint8_t type, const uint8_t* p, uint16_t len);
    bool parse_command(const char *cmd, string args, StreamOutput *stream);
    static void *context_of(const char *cmd);   // the module a registered command belongs to
    void print_mem(StreamOutput *stream) { mem_command("", stream); }
    void print_state(StreamOutput *stream);
    void version_command(string parameters, StreamOutput *stream );
    void motion_command(string parameters, StreamOutput *stream );
    void prof_command(string parameters, StreamOutput *stream );
        void model_command(std::string parameters, StreamOutput *stream );
    void ftype_command( string parameters, StreamOutput *stream );

private:

    bool being_played(const string &path, StreamOutput *stream);

    void jog(string params, StreamOutput *stream);

    void ls_command(string parameters, StreamOutput *stream );
    void cd_command(string parameters, StreamOutput *stream );
    void delete_file_command(string parameters, StreamOutput *stream );
    void pwd_command(string parameters, StreamOutput *stream );
    void upload_command(string parameters, StreamOutput *stream);
    void download_command(string parameters, StreamOutput *stream);
    void compute_md5sum_command(string parameters, StreamOutput *stream);
    void cat_command(string parameters, StreamOutput *stream );
    void echo_command(string parameters, StreamOutput *stream );
    void rm_command(string parameters, StreamOutput *stream );
    void mv_command(string parameters, StreamOutput *stream );
    void mkdir_command(string parameters, StreamOutput *stream );
    void break_command(string parameters, StreamOutput *stream );
    void reset_command(string parameters, StreamOutput *stream );
    void dfu_command(string parameters, StreamOutput *stream );
    void help_command(string parameters, StreamOutput *stream );
    void get_command(string parameters, StreamOutput *stream );
    void md5sum_command( string parameters, StreamOutput *stream);
    void grblDP_command( string parameters, StreamOutput *stream);

    void switch_command(string parameters, StreamOutput *stream);
    void mem_command(string parameters, StreamOutput *stream);
    void task_command(string parameters, StreamOutput *stream);

    void diagnose_command( string parameters, StreamOutput *stream);
    void sleep_command( string parameters, StreamOutput *stream);
    void wake_command( string parameters, StreamOutput *stream);
    void power_command( string parameters, StreamOutput *stream);

    void remount_command( string parameters, StreamOutput *stream);

    void test_command( string parameters, StreamOutput *stream);

    void time_command( string parameters, StreamOutput *stream);

    void config_command(string parameters, StreamOutput *stream );
    void config_get_command(string parameters, StreamOutput *stream );
    void config_set_command(string parameters, StreamOutput *stream );
    void config_get_all_command(string parameters, StreamOutput *stream );

    void config_restore_command(string parameters, StreamOutput *stream );

    void config_default_command(string parameters, StreamOutput *stream );
    void eeprom_command(string parameters, StreamOutput *stream );
    void eeprom_show(string parameters, StreamOutput *stream );
    void eeprom_clear(string parameters, StreamOutput *stream );
    static const Sub<SimpleShell> EEPROM_SUBS[];

    typedef void (*PFUNC)(string parameters, StreamOutput *stream);
    typedef struct {
        const char* name;
        void (SimpleShell::*command)(std::string parameters, StreamOutput* stream);
        const char *help;
        Access access;
    } ptentry_t;

    static const ptentry_t commands_table[];

    static Registered *registered;
    static RegisteredTable *registered_tables;

    FileTransfer transfer;
};
