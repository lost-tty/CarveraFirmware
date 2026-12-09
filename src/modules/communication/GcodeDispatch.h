/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include "libs/Module.h"
#include "libs/McodeRegistry.h"
#include "libs/MachineExec.h"
#include "utils/GcodeLine.h"
#include "modules/robot/MachineTask.h"

#include <atomic>
#include <cstdint>

class Gcode;

// LPC-side primitive G/M-code dispatcher. Receives already-planned, macro-expanded single
// commands across MachineExec and dispatches them to McodeRegistry / Module handlers.
class GcodeDispatch : public Module
{
public:
    static bool run_mcode(Gcode &gcode);
    void report_settings(Gcode *);
    void say(Gcode *);   // M118

    static void add_handler(Module *module); // for a module that handles G or M codes
    void init();

    uint8_t get_modal_command() const { return modal_motion; }
    bool homed_check_enabled() const { return homed_check; }
    bool ready() const { return !machine_task.full() && !error_pending.load(std::memory_order_acquire); }
    bool take_error(uint32_t &mark);
    void program_end() { modal_motion= 0; }

    SubmitResult submit_cmd(const ExecCmd &cmd);
    SubmitResult run_announce(const char *text, size_t len, uint32_t mark);
    bool try_immediate_mdi(const gcode::Words &words);

private:
    static bool safe_while_running(const gcode::Words &words);
    static void broadcast(Gcode &gcode, OnMachine);
    static void broadcast_drained(Gcode &gcode, OnMachine);
    static void run_barrier(Gcode &gcode, OnMachine);
    static void hold_or_run(Gcode &gcode, OnMachine);
    void run_gcode(Gcode &gcode, bool drains);
    void place(MachineTask::Job job, Gcode &gcode);
    void record_error(uint32_t mark);

    McodeRegistry::Mcode m500, m503, m118;
    static Module *handlers;
    uint8_t modal_motion;
    bool homed_check;
    bool parked= false; // the command run last found no slot, see place()
    std::atomic<bool> error_pending{false}; // async G-code error deferred from MachineTask to host
    uint32_t error_mark= 0;
};

extern GcodeDispatch gcode_dispatch;
