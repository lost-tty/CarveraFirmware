#include "modules/utils/simpleshell/SimpleShell.h"
#include "libs/MachineControl.h"
#include "libs/MachineTelemetry.h"
#include "libs/StreamOutput.h"
#include "libs/checksumm.h"
#include "libs/utils.h"

#include <string>

static void switch_cmd(void *, const char *, std::string parameters, StreamOutput *stream)
{
    if (!parameters.empty() && parameters[0] == '$') {
        for (std::string type = shift_parameter(parameters); !type.empty(); type = shift_parameter(parameters)) {
            bool state = false;
            if (MachineTelemetry::get_switch(get_checksum(type), state))
                stream->printf("switch %s is %d\n", type.c_str(), (int)state);
        }
        return;
    }
    std::string type = shift_parameter(parameters);
    std::string value = shift_parameter(parameters);
    if (value.empty()) {
        bool state = false;
        if (MachineTelemetry::get_switch(get_checksum(type), state))
            stream->printf("switch %s is %d\n", type.c_str(), (int)state);
        else
            stream->printf("unknown switch %s.\n", type.c_str());
    } else if (value == "on" || value == "off") {
        if (MachineControl::set_switch(get_checksum(type), value == "on"))
            stream->printf("switch %s set to: %s\n", type.c_str(), value.c_str());
        else
            stream->printf("%s is not a known switch device\n", type.c_str());
    } else {
        stream->printf("must be either on or off\n");
    }
}

static const SimpleShell::Command k_cmds[] = {
    { "switch", switch_cmd, "switch name [value] - control a switch", SimpleShell::ACTION },
    { nullptr, nullptr, nullptr, SimpleShell::ACTION },
};
static SimpleShell::AutoTable k_reg(k_cmds);
