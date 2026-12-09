/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "GcodeDispatch.h"

#include "libs/Kernel.h"
#include "libs/Logging.h"
#include "libs/StreamOutputPool.h"
#include "libs/MachineParams.h"
#include "libs/HostHooks.h"
#include "libs/Settings.h"
#include "Robot.h"
#include "Conveyor.h"
#include "MachineTask.h"
#include "utils/Gcode.h"
#include "BlockActions.h"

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

// The gcode to the machine task. Without a slot while nothing is halted, return FULL so the host retries.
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

void GcodeDispatch::run_barrier(Gcode &gcode, OnMachine)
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
    gcode_dispatch.record_error(gcode.mark);
}

// G4 and G92 read or set where the machine is, so the queue has to run out first
void GcodeDispatch::broadcast_drained(Gcode &gcode, OnMachine on)
{
    if(!THECONVEYOR.wait_for_idle()) return;
    broadcast(gcode, on);
}

void GcodeDispatch::run_gcode(Gcode &gcode, bool drains)
{
    MachineTask::Job job= drains ? broadcast_drained : broadcast;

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

void GcodeDispatch::record_error(uint32_t mark)
{
    if(!error_pending.load(std::memory_order_acquire)) {
        error_mark= mark;
        error_pending.store(true, std::memory_order_release);
    }
    notify_host();
}

bool GcodeDispatch::take_error(uint32_t &mark)
{
    if(!error_pending.load(std::memory_order_acquire))
        return false;
    mark= error_mark;
    error_pending.store(false, std::memory_order_release);
    return true;
}

void GcodeDispatch::init()
{
    machine_init_params();
    modal_motion= 0;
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

void GcodeDispatch::say(Gcode *gcode)
{
    printk("%s\r\n", gcode->text.c_str());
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

// lines safe beside a running program run at once (already parsed and halt-gated by host)
bool GcodeDispatch::try_immediate_mdi(const gcode::Words &words)
{
    if(!safe_while_running(words))
        return false;

    for(size_t i= 0; i < words.size(); i++) {
        if(words[i].letter != 'M') continue;
        Gcode gcode(words, i, 0);
        run_mcode(gcode);
        if(!gcode.error_text.empty())
            printk("error:%s\n", gcode.error_text.c_str());
    }
    return true;
}

SubmitResult GcodeDispatch::submit_cmd(const ExecCmd &cmd)
{
    const gcode::Words &words= *cmd.words;
    bool has_cmd= cmd.cmd_index < words.size();
    if(has_cmd) {
        const gcode::Word &w= words[cmd.cmd_index];
        if(w.letter == 'M' && unsigned(w.value) == 999) {
            machine_task.unlock(&console_bus);
            return SubmitResult::ACCEPTED;
        }
    }

    if(machine_task.is_halted() && !cmd.when_halted) {
        printk("error:Alarm lock\n");
        return SubmitResult::REJECTED;
    }
    if(has_cmd) {
        const gcode::Word &w= words[cmd.cmd_index];
        if(w.letter == 'M' && (unsigned(w.value) == 887 || unsigned(w.value) == 888)) {
            homed_check= (unsigned(w.value) == 887);
            printk("Homed check %s\n", homed_check ? "enabled" : "disabled");
            return SubmitResult::ACCEPTED;
        }
    }
    if(homed_check && cmd.needs_homed && !THEROBOT.is_homed_all_axes()) {
        printk("error:Machine has not been homed, home first (M888 disables this check)\n");
        return SubmitResult::REJECTED;
    }

    Gcode gcode(words, cmd.cmd_index, cmd.mark);
    gcode.mcs= cmd.mcs;
    gcode.no_smooth= cmd.no_smooth;

    parked= false;
    bool claimed= true;
    if(gcode.has_m()) {
        claimed= run_mcode(gcode);
    } else {
        run_gcode(gcode, cmd.drains);
    }

    if(parked) {
        parked= false;
        return SubmitResult::FULL;
    }
    if(!claimed) {
        printk("error:unsupported M%u\n", gcode.m());
        return SubmitResult::REJECTED;
    }
    if(!gcode.error_text.empty()) {
        printk("error:%s\n", gcode.error_text.c_str());
        return SubmitResult::REJECTED;
    }
    modal_motion= cmd.modal_motion;
    if(gcode.has_g() && gcode.g() <= 3)
        modal_motion= gcode.g();
    return SubmitResult::ACCEPTED;
}

SubmitResult GcodeDispatch::run_announce(const char *text, size_t len, uint32_t mark)
{
    if(machine_task.is_halted()) {
        printk("error:Alarm lock\n");
        return SubmitResult::REJECTED;
    }

    // to what a pending action can hold, so the length never depends on what is queued
    if(len >= BlockActions::k_max_text)
        len= BlockActions::k_max_text - 1;

    gcode::Words words;
    words.push_back(gcode::Word{.letter= 'M', .subcode= 0, .has_value= true, .value= 118.0F});
    Gcode gcode(words, 0, mark);
    gcode.text.assign(text, len);
    parked= false;
    run_mcode(gcode);
    if(parked) {
        parked= false;
        return SubmitResult::FULL;
    }
    if(!gcode.error_text.empty()) {
        printk("error:%s\n", gcode.error_text.c_str());
        return SubmitResult::REJECTED;
    }
    return SubmitResult::ACCEPTED;
}
