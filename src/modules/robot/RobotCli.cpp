#include "modules/utils/simpleshell/SimpleShell.h"
#include "libs/MachineControl.h"
#include "libs/MachineTelemetry.h"
#include "libs/StatusSummary.h"
#include "libs/StreamOutput.h"
#include "libs/Frame.h"
#include "libs/checksumm.h"
#include "libs/utils.h"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>

using std::string;
using MachineControl::DiagOp;

static void to_stream(void *ctx, const char *data, size_t len)
{
    static_cast<StreamOutput *>(ctx)->puts(data, (int)len);
}

static void print_coords(bool verbose, StreamOutput *stream)
{
    MachineTelemetry::Coords c;
    MachineTelemetry::get_coords(c);
    if (verbose)
        stream->printf("[current WCS: %s]\n", MachineTelemetry::wcs_name(c.current_wcs));
    for (uint8_t i = 0; i < MachineTelemetry::k_max_wcs; ++i) {
        if (c.wcs_rot[i] != 0.0F)
            stream->printf("[%s:%1.4f,%1.4f,%1.4f,R%1.4f]\n", MachineTelemetry::wcs_name(i), c.wcs[i][0], c.wcs[i][1], c.wcs[i][2], c.wcs_rot[i]);
        else
            stream->printf("[%s:%1.4f,%1.4f,%1.4f]\n", MachineTelemetry::wcs_name(i), c.wcs[i][0], c.wcs[i][1], c.wcs[i][2]);
    }
    stream->printf("[G28:%1.4f,%1.4f,%1.4f]\n", c.g28[0], c.g28[1], c.g28[2]);
    stream->printf("[G30:%1.4f,%1.4f,%1.4f]\n", 0.0, 0.0, 0.0);
    stream->printf("[G92:%1.4f,%1.4f,%1.4f]\n", c.g92[0], c.g92[1], c.g92[2]);
    if (verbose)
        stream->printf("[Tool Offset:%1.4f,%1.4f,%1.4f]\n", c.tool_offset[0], c.tool_offset[1], c.tool_offset[2]);
    else
        stream->printf("[TL0:%1.4f]\n", c.tool_offset[2]);
    stream->printf("[PRB:%1.4f,%1.4f,%1.4f:%d]\n", c.probe[0], c.probe[1], c.probe[2], (int)c.probe_ok);
}

static void grblDP_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    bool verbose = shift_parameter(parameters).find_first_of("Vv") != string::npos;
    print_coords(verbose, stream);
}

static void get_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string what = shift_parameter(parameters);

    if (what == "temp") {
        string type = shift_parameter(parameters);
        if (type == "history") {
            string dev = shift_parameter(parameters);
            uint16_t cs = get_checksum(dev.empty() ? "spindle" : dev);
            MachineTelemetry::TempHistory h;
            if (!MachineTelemetry::get_temp_history(cs, h)) {
                stream->printf("error:unknown temperature device\n");
                return;
            }
            stream->printf("%u %1.1f %d ", (unsigned)h.period_s, h.warn_c, (int)h.max_c);
            for (uint8_t i = 0; i < h.count; ++i)
                stream->printf(i ? ",%1.1f" : "%1.1f", h.half_c[i] * 0.5F);
            stream->printf("\n");
        } else if (type.empty()) {
            MachineTelemetry::TempInfo list[4];
            size_t n = MachineTelemetry::list_temps(list, 4);
            if (n == 0) stream->printf("no heaters found\r\n");
            for (size_t i = 0; i < n; ++i)
                stream->printf("%s (%d) temp: %f/%f @%d\r\n", list[i].designator, list[i].id, list[i].current, list[i].target, (int)list[i].pwm);
        } else {
            MachineTelemetry::TempInfo t;
            if (MachineTelemetry::get_temp(get_checksum(type), t))
                stream->printf("%s temp: %f/%f @%d\r\n", type.c_str(), t.current, t.target, (int)t.pwm);
            else
                stream->printf("%s is not a known temperature device\r\n", type.c_str());
        }
    } else if (what == "pos") {
        MachineControl::run_diag(DiagOp::POS, 0, 0, 0, to_stream, stream);
    } else if (what == "wcs") {
        print_coords(true, stream);
    } else if (what == "state") {
        status_format_modal(stream);
    } else if (what == "status") {
        status_send_query(stream, Frame::INFO);
    } else if (what == "keepout") {
        MachineTelemetry::KeepoutHeader h;
        MachineTelemetry::get_keepout_header(h);
        stream->printf("[G22:%u,reach:%1.3f,mask:%x]\n", (unsigned)h.enabled, h.reach, (unsigned)h.mask);
        for (uint8_t n = 0; n < h.zones; ++n) {
            MachineTelemetry::KeepoutZone z;
            MachineTelemetry::get_keepout_zone(n, z);
            bool any = false;
            for (int i = 0; i < 3; ++i)
                any = any || !std::isnan(z.min[i]) || !std::isnan(z.max[i]);
            if (!any) continue;
            stream->printf("[G22.%u:%1.3f,%1.3f,%1.3f,%1.3f,%1.3f,%1.3f]\n", (unsigned)n + 1,
                           z.min[0], z.max[0], z.min[1], z.max[1], z.min[2], z.max[2]);
        }
    } else if (what == "compensation") {
        MachineControl::run_diag(DiagOp::COMPENSATION, 0, 0, 0, to_stream, stream);
    } else if (what == "wp" || what == "wp_state") {
        MachineControl::run_diag(DiagOp::WP_STATE);
    } else {
        stream->printf("error: unknown option %s\n", what.c_str());
    }
}

static void motion_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    bool on = parameters.find("off") == string::npos;
    MachineControl::run_diag(DiagOp::TRACE_MOTION, on ? 1 : 0);
    stream->printf("motion trace %s\n", on ? "on" : "off");
}

static void prof_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    if (parameters.find("on") != string::npos || parameters.find("off") != string::npos) {
        bool on = parameters.find("off") == string::npos;
        MachineControl::run_diag(DiagOp::PROF_COUNT, on ? 1 : 0);
        stream->printf("step isr counting %s\n", on ? "on" : "off");
        return;
    }
    MachineControl::run_diag(DiagOp::PROF_DUMP, 0, 0, 0, to_stream, stream);
}

static void test_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    if (shift_parameter(parameters) != "raw") {
        stream->printf("usage: test raw axis steps steps/sec\n");
        stream->printf(" jog, square and circle are macros: o<test_square> call [size] [feed] [times]\n");
        return;
    }
    string axis = shift_parameter(parameters);
    string stepstr = shift_parameter(parameters);
    string stepspersec = shift_parameter(parameters);
    if (axis.empty() || stepstr.empty() || stepspersec.empty()) {
        stream->printf("error: Need axis steps steps/sec\n");
        return;
    }
    char ax = toupper(axis[0]);
    int32_t a = ax >= 'X' ? ax - 'X' : ax - 'A' + 3;
    int32_t steps = (int32_t)strtol(stepstr.c_str(), nullptr, 10);
    int32_t rate  = (int32_t)strtol(stepspersec.c_str(), nullptr, 10);
    MachineControl::run_diag(DiagOp::STEP_MOTOR, a, steps, rate, to_stream, stream);
}

static const SimpleShell::Command k_cmds[] = {
    { "get",    get_cmd,    "get [pos|wcs|state|status|temp] - get system info",       SimpleShell::QUERY  },
    { "motion", motion_cmd, "motion [on|off] - trace the step ticker's state changes", SimpleShell::ACTION },
    { "prof",   prof_cmd,   "prof [on|off] - planner timings since the last prof",     SimpleShell::ACTION },
    { "test",   test_cmd,   "test - run system tests",                                 SimpleShell::ACTION },
    { "$#",     grblDP_cmd, nullptr,                                                   SimpleShell::SHELL  },
    { nullptr, nullptr, nullptr, SimpleShell::ACTION },
};
static SimpleShell::AutoTable k_reg(k_cmds);
