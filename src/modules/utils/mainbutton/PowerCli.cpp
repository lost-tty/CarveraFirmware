#include "modules/utils/simpleshell/SimpleShell.h"
#include "libs/MachineControl.h"
#include "libs/MachineExec.h"
#include "libs/StreamOutput.h"
#include "libs/Watchdog.h"
#include "libs/utils.h"

#include <string>

static void sleep_cmd(void *, const char *, std::string, StreamOutput *) { MachineControl::sleep(); }

static void wake_cmd(void *, const char *, std::string, StreamOutput *stream)
{
    if (!MachineControl::wake()) {
        stream->printf("error:cannot wake (not sleeping, e-stop active, or alarmed)\r\n");
        return;
    }
    for (int i = 0; i < 200 && machine_exec.progress().halted; ++i) {
        delay_ms(5);
        watchdog.alive();
    }
    stream->printf(machine_exec.progress().halted ? "error:still halted\r\n" : "ok\r\n");
}

static void power_cmd(void *, const char *, std::string parameters, StreamOutput *)
{
    std::string s1 = shift_parameter(parameters);
    std::string s2 = shift_parameter(parameters);
    if (s1 != "on" && s1 != "off") return;
    if (s2 == "12" || s2 == "24")
        MachineControl::set_power(s2 == "12" ? MachineControl::PowerRail::V12 : MachineControl::PowerRail::V24,
                                  s1 == "on");
}

static const SimpleShell::Command k_cmds[] = {
    { "sleep", sleep_cmd, "sleep - enter sleep mode",                 SimpleShell::ACTION },
    { "wake",  wake_cmd,  "wake - exit sleep mode and restore power", SimpleShell::ACTION },
    { "power", power_cmd, "power - manage power settings",            SimpleShell::ACTION },
    { nullptr, nullptr, nullptr, SimpleShell::ACTION },
};
static SimpleShell::AutoTable k_reg(k_cmds);
