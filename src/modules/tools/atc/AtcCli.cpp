#include "modules/utils/simpleshell/SimpleShell.h"
#include "libs/MachineTelemetry.h"
#include "libs/StatusSummary.h"
#include "libs/StreamOutput.h"
#include "libs/utils.h"

#include <string>

static void atc_cmd(void *, const char *, std::string parameters, StreamOutput *stream)
{
    std::string what = shift_parameter(parameters);
    if (what.empty()) {
        status_format_atc(stream);
    } else if (what == "rack") {
        MachineTelemetry::AtcRack r;
        MachineTelemetry::get_atc_rack(r);
        for (int i = 0; i < (int)MachineTelemetry::k_rack_slots; ++i)
            stream->printf("tool%d  x %1.1f  y %1.1f  z %1.1f\r\n", i, r.slot[i][0], r.slot[i][1], r.slot[i][2]);
        stream->printf("probe  x %1.1f  y %1.1f  z %1.1f\r\n", r.probe[0], r.probe[1], r.probe[2]);
    } else {
        stream->printf("atc  - tool, offsets and clamp state\r\n");
        stream->printf("atc rack - where each slot and the probe sit\r\n");
    }
}

static const SimpleShell::Command k_cmds[] = {
    { "atc", atc_cmd, "atc [rack] - tool and clamp state, rack geometry", SimpleShell::QUERY },
    { nullptr, nullptr, nullptr, SimpleShell::ACTION },
};
static SimpleShell::AutoTable k_reg(k_cmds);
