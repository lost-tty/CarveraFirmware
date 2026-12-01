/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include "libs/Module.h"
#include "libs/Killable.h"
#include "libs/McodeRegistry.h"
#include "utils/GcodeLine.h"
#include "utils/Parameters.h"
#include "libs/SerialMessage.h"
#include "modules/robot/MachineTask.h"

#include <cstdint>
#include <deque>
#include <string>

struct SerialMessage;
#include <vector>

class StreamOutput;
class Gcode;


class GcodeDispatch : public Module, public Killable
{
public:
    void service();
    void kill() override {}
    void cleanup() override;
    static bool run_mcode(Gcode &gcode);
    void report_settings(Gcode *);
    void say(Gcode *);   // M118

    static void add_handler(Module *module); // for a module that handles G or M codes
    void init();

    uint8_t get_modal_command() const { return modal_cycle != 0 ? modal_cycle : modal_motion; }
    bool set_modal_command(unsigned g);   // G0..G3 or G81..G89, without moving
    float get_cycle_initial() const { return cycle_initial; }

    bool homed_check_enabled() const { return homed_check; }
    Parameters &parameters() { return params; }
    void run_mdi(const SerialMessage &msg);
    void home(StreamOutput *stream);
    // queued console G-code, also taken while a job plays
    bool buffer(const std::string &line, StreamOutput *stream, std::string &err);
    void drop_buffered()
    {
        while(buffered_n != 0)
            pop_buffered();
    }
    void program_end();
private:
    enum Gate { PASS, HANDLED, REFUSED };
    bool run_line(const SerialMessage &msg);
    Gate allowed_while_halted(const gcode::Words &words);
    Gate homed_enough(const gcode::Words &words);
    // the commands of a line in the order they run, with the motion words its blocks imply
    static const uint8_t MAX_BLOCKS = 8;   // in one line
    struct Plan {
        struct Cmd { uint8_t index; uint8_t block; uint8_t rank; bool mcs; bool implied; };
        Cmd order[gcode::Words::MAX];
        uint8_t n_order;
        gcode::Words all;   // the line's words, then the implied ones
        uint8_t block_of[gcode::Words::MAX];
        uint32_t mark;
    };
    bool execute(const gcode::Words &words, uint32_t mark);
    bool plan(const gcode::Words &words, uint32_t mark, Plan &p);
    static void insert_cmd(Plan &p, size_t pos, const Plan::Cmd &c);
    bool run(Plan &p, size_t from);
    bool parameter_statement(const char *p);
    bool announce(const std::string &line, size_t from, uint32_t mark,
                  const gcode::ParamStore *store);
    bool fail(const char *msg);
    bool remap(const Gcode &gcode, std::string &err);
    static bool safe_while_running(const gcode::Words &words);
    static void broadcast(Gcode &gcode, OnMachine);
    static void broadcast_drained(Gcode &gcode, OnMachine);
    static void run_barrier(Gcode &gcode, OnMachine);
    static void hold_or_run(Gcode &gcode, OnMachine);
    void run_gcode(Gcode &gcode, uint8_t flags);

    Parameters params;
    McodeRegistry::Mcode m500, m503, m118;
    static Module *handlers;
    uint8_t modal_motion;
    uint8_t modal_cycle;
    float cycle_initial;
    bool homed_check;
    struct Buffered {
        std::string text;
        StreamOutput *stream;
    };
    static const unsigned BUFFER_LIMIT = 32;

    Buffered buffered[BUFFER_LIMIT];
    uint8_t buffered_at= 0, buffered_n= 0;
    void pop_buffered()
    {
        std::string().swap(buffered[buffered_at].text);
        buffered_at= (buffered_at + 1) % BUFFER_LIMIT;
        buffered_n--;
    }
    Plan current;   // the line being run, here rather than on the player task's stack
    // the commands of a line after the one that runs as a sub
    struct Rest {
        Plan plan;
        size_t from;
        bool for_room;   // parked without a slot, rather than behind a sub
        bool for_drain;  // parked waiting for MachineTask to become idle (e.g. G81..G89 cycle_initial)
    };
    Rest rest{};
    bool parked= false;   // the command run last found no slot, see place()
    volatile bool drop_pending= false;   // halt cleanup deferred from MachineTask to PlayerTask
    volatile bool end_pending= false;
    void drain_pending();
    void place(MachineTask::Job job, Gcode &gcode);
    SerialMessage program_line{nullptr, "", 0, nullptr};
};
