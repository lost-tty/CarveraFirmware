#include "modules/utils/simpleshell/SimpleShell.h"
#include "libs/MachineControl.h"
#include "libs/MachineTelemetry.h"
#include "libs/StreamOutput.h"
#include "libs/Logging.h"
#include "libs/utils.h"

#include <string>

static void laser_cmd(void *, const char *, std::string parameters, StreamOutput *stream)
{
    std::string what = shift_parameter(parameters);
    if (what == "on") {
        if (MachineControl::set_laser_mode(true))
            printk("turning laser mode on\n");
        else
            stream->printf("error:laser module disabled\n");
    } else if (what == "off") {
        if (MachineControl::set_laser_mode(false))
            printk("turning laser mode off and return to CNC mode\n");
        else
            stream->printf("error:laser module disabled\n");
    } else if (what == "status") {
        MachineTelemetry::LiveStatus s;
        MachineTelemetry::get_live_status(s);
        printk("laser mode state: %s\n", (s.laser_flags & MachineTelemetry::LiveStatus::L_MODE) ? "on" : "off");
    } else if (what == "test") {
        if (!MachineControl::set_laser_test(true))
            stream->printf("error:not in laser mode\n");
    } else {
        stream->printf("laser on - laser mode on\r\n");
        stream->printf("laser off - laser mode off, back to CNC\r\n");
        stream->printf("laser status - is laser mode on\r\n");
        stream->printf("laser test - fire at the test power, laser mode only\r\n");
    }
}

static const SimpleShell::Command k_cmds[] = {
    { "laser", laser_cmd, "laser on|off|status|test - laser mode", SimpleShell::ACTION },
    { nullptr, nullptr, nullptr, SimpleShell::ACTION },
};
static SimpleShell::AutoTable k_reg(k_cmds);
