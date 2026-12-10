#include "Robot.h"
#include "MachineTask.h"
#include "BaseSolution.h"
#include "Planner.h"
#include "libs/Profile.h"
#include "libs/Persist.h"
#include "libs/StepTicker.h"
#include "libs/StatusSummary.h"
#include "libs/MachineTelemetry.h"
#include "libs/StreamOutput.h"
#include "libs/Frame.h"
#include "libs/checksumm.h"
#include "libs/utils.h"
#include "GcodeDispatch.h"
#include "Endstops.h"
#include "SwitchPublicAccess.h"
#include "SwitchPool.h"
#include "TemperatureControlPublicAccess.h"
#include "TemperatureControlPool.h"
#include "TemperatureControl.h"
#include "WirelessProbe.h"
#include "SimpleShell.h"
#include "system_LPC17xx.h"

#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <tuple>
#include <vector>

using std::string;

static SimpleShell::RegisteredTable shell_table;

static bool get_switch_state(const char *sw)
{
    struct pad_switch pad;
    return SwitchPool::get_state(get_checksum(sw), &pad) && pad.state;
}

// [G0 G54 G17 G21 G22 G90 G94 G64 P0.02 M0 M5 M9 T0 F0. S0.]
void Robot::print_state(StreamOutput *stream)
{
    char path[20];
    float tol = planner.path_tolerance();
    if (tol > 0.0F)
        snprintf(path, sizeof(path), "G64 P%g", (double)from_millimeters(tol));
    else
        strcpy(path, "G61");

    uint8_t modal = gcode_dispatch.get_modal_command();
    float f = (is_inverse_time_mode() && modal != 0)
        ? get_inverse_feed_rate()
        : from_millimeters(get_feed_rate(modal));

    stream->printf("[G%d %s G%d G%d G%d G%d G%d %s M0 M%c M%c T%d F%1.4f S%1.4f]\n",
        modal,
        wcs2gcode(get_current_wcs()).c_str(),
        get_plane_code(),
        get_units_code(),
        get_stroke_code(),
        get_distance_code(),
        get_feed_mode_code(),
        path,
        get_switch_state("spindle") ? '3' : '5',
        get_switch_state("mist") ? '7' : get_switch_state("flood") ? '8' : '9',
        persist.tool(),
        f,
        get_s_value());
}

static void grblDP_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    bool verbose = shift_parameter(parameters).find_first_of("Vv") != string::npos;

    if (verbose) {
        stream->printf("[current WCS: %s]\n", wcs2gcode(THEROBOT.get_current_wcs()).c_str());
    }

    for (int i = 0; i < (int)MAX_WCS; ++i) {
        Robot::wcs_t o = THEROBOT.get_wcs_offset(i);
        float rot = THEROBOT.get_wcs_rotation(i);
        if (rot != 0.0F) {
            stream->printf("[%s:%1.4f,%1.4f,%1.4f,R%1.4f]\n", wcs2gcode(i).c_str(),
                THEROBOT.from_millimeters(std::get<0>(o)),
                THEROBOT.from_millimeters(std::get<1>(o)),
                THEROBOT.from_millimeters(std::get<2>(o)),
                rot);
        } else {
            stream->printf("[%s:%1.4f,%1.4f,%1.4f]\n", wcs2gcode(i).c_str(),
                THEROBOT.from_millimeters(std::get<0>(o)),
                THEROBOT.from_millimeters(std::get<1>(o)),
                THEROBOT.from_millimeters(std::get<2>(o)));
        }
    }

    const float *rd = endstops.get_g28_position();
    stream->printf("[G28:%1.4f,%1.4f,%1.4f]\n",
        THEROBOT.from_millimeters(rd[0]),
        THEROBOT.from_millimeters(rd[1]),
        THEROBOT.from_millimeters(rd[2]));

    stream->printf("[G30:%1.4f,%1.4f,%1.4f]\n", 0.0, 0.0, 0.0); // not supported

    Robot::wcs_t g92 = THEROBOT.get_g92_offset();
    stream->printf("[G92:%1.4f,%1.4f,%1.4f]\n",
        THEROBOT.from_millimeters(std::get<0>(g92)),
        THEROBOT.from_millimeters(std::get<1>(g92)),
        THEROBOT.from_millimeters(std::get<2>(g92)));

    Robot::wcs_t to = THEROBOT.get_tool_offset();
    if (verbose) {
        stream->printf("[Tool Offset:%1.4f,%1.4f,%1.4f]\n",
            THEROBOT.from_millimeters(std::get<0>(to)),
            THEROBOT.from_millimeters(std::get<1>(to)),
            THEROBOT.from_millimeters(std::get<2>(to)));
    } else {
        stream->printf("[TL0:%1.4f]\n", THEROBOT.from_millimeters(std::get<2>(to)));
    }

    float px, py, pz;
    uint8_t ps;
    std::tie(px, py, pz, ps) = THEROBOT.get_last_probe_position();
    stream->printf("[PRB:%1.4f,%1.4f,%1.4f:%d]\n",
        THEROBOT.from_millimeters(px), THEROBOT.from_millimeters(py), THEROBOT.from_millimeters(pz), ps);
}

static void get_cmd(void *self, const char *, string parameters, StreamOutput *stream)
{
    string what = shift_parameter(parameters);

    if (what == "temp") {
        string type = shift_parameter(parameters);
        if (type == "history") {
            string dev = shift_parameter(parameters);
            MachineTelemetry::TempHistory h;
            if (!MachineTelemetry::get_temp_history(get_checksum(dev.empty() ? "spindle" : dev), h)) {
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
            for (size_t i = 0; i < n; ++i) {
                stream->printf("%s (%d) temp: %f/%f @%d\r\n", list[i].designator, list[i].id, list[i].current, list[i].target, (int)list[i].pwm);
            }
        } else {
            MachineTelemetry::TempInfo t;
            if (MachineTelemetry::get_temp(get_checksum(type), t)) {
                stream->printf("%s temp: %f/%f @%d\r\n", type.c_str(), t.current, t.target, (int)t.pwm);
            } else {
                stream->printf("%s is not a known temperature device\r\n", type.c_str());
            }
        }

    } else if (what == "fk" || what == "ik") {
        string p = shift_parameter(parameters);
        bool move = false;
        if (p == "-m") {
            move = true;
            p = shift_parameter(parameters);
        }

        std::vector<float> v = parse_number_list(p.c_str());
        if (p.empty() || v.size() < 1) {
            stream->printf("error:usage: get [fk|ik] [-m] x[,y,z]\n");
            return;
        }

        float x = v[0];
        float y = (v.size() > 1) ? v[1] : x;
        float z = (v.size() > 2) ? v[2] : y;

        if (what == "fk") {
            ActuatorCoordinates apos{x, y, z};
            float pos[3];
            THEROBOT.arm_solution->actuator_to_cartesian(apos, pos);
            stream->printf("cartesian= X %f, Y %f, Z %f\n", pos[0], pos[1], pos[2]);
            x = pos[0];
            y = pos[1];
            z = pos[2];
        } else {
            float pos[3]{x, y, z};
            ActuatorCoordinates apos;
            THEROBOT.arm_solution->cartesian_to_actuator(pos, apos);
            stream->printf("actuator= X %f, Y %f, Z %f\n", apos[0], apos[1], apos[2]);
        }

        if (move) {
            const float pos[3]{x, y, z};
            if (!THEROBOT.move_to_machine_position(pos)) stream->printf("error:move refused\n");
        }

    } else if (what == "pos") {
        static const struct { Robot::position_source src; const char *tag, *prefix; } views[]{
            {Robot::WCS_POS, "C", "last "}, {Robot::REALTIME_WCS, "WCS", "realtime "},
            {Robot::REALTIME_MCS, "MCS", ""}, {Robot::ACTUATOR, "APOS", ""},
            {Robot::LAST_MILESTONE, "MP", ""}, {Robot::COMPENSATED, "CMP", ""},
        };
        char buf[80];
        for (auto &v : views) {
            THEROBOT.format_position(v.src, v.tag, buf, sizeof(buf));
            stream->printf("%s%s\n", v.prefix, buf);
        }

    } else if (what == "wcs") {
        grblDP_cmd(self, "$#", "-v", stream);

    } else if (what == "state") {
        static_cast<Robot *>(self)->print_state(stream);

    } else if (what == "status") {
        status_send_query(stream, Frame::INFO);

    } else if (what == "compensation") {
        float mpos[3], old_mpos[3];
        THEROBOT.get_current_machine_position(mpos);
        memcpy(old_mpos, mpos, sizeof(mpos));
        THEROBOT.get_real_machine_position(mpos, true);
        stream->printf("Curr: %1.3f,%1.3f,%1.3f, Comp: %1.3f,%1.3f,%1.3f\n",
            old_mpos[0], old_mpos[1], old_mpos[2], mpos[0], mpos[1], mpos[2]);

    } else if (what == "wp" || what == "wp_state") {
        wireless_probe.request_state();

    } else {
        stream->printf("error: unknown option %s\n", what.c_str());
    }
}

static void motion_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    bool on = parameters.find("off") == string::npos;
    machine_task.trace_motion(on);
    stream->printf("motion trace %s\n", on ? "on" : "off");
}

static void prof_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    if (parameters.find("on") != string::npos || parameters.find("off") != string::npos) {
        bool on = parameters.find("off") == string::npos;
        step_ticker.count(on);
        stream->printf("step isr counting %s\n", on ? "on" : "off");
        return;
    }
    {
        static uint32_t last_cycles = 0, last_ticks = 0, last_us = 0;
        uint32_t cycles = step_ticker.isr_cycles - last_cycles, ticks = step_ticker.isr_ticks - last_ticks;
        uint32_t now = us_ticker_read(), span_us = now - last_us;
        last_cycles = step_ticker.isr_cycles; last_ticks = step_ticker.isr_ticks; last_us = now;
        if (ticks > 0 && span_us > 0) {
            uint32_t per_tick = cycles / ticks;
            uint32_t share_tenths = (uint32_t)(((uint64_t)cycles * 1000) / ((uint64_t)span_us * (SystemCoreClock / 1000000)));
            stream->printf("%-20s ticks %8lu  mean %5lu cycles  share %lu.%lu%%\n", "step isr", (unsigned long)ticks,
                           (unsigned long)per_tick, (unsigned long)(share_tenths / 10), (unsigned long)(share_tenths % 10));
        }
    }
    for (uint8_t i = 0; i < Profile::used; i++) {
        const Profile::Slot &s = Profile::slots[i];
        stream->printf("%-20s calls %6lu  mean %5lu us  worst %5lu us  total %6lu ms\n", s.name,
                       (unsigned long)s.calls, (unsigned long)(s.calls ? s.us / s.calls : 0),
                       (unsigned long)s.worst, (unsigned long)(s.us / 1000));
    }
    Profile::reset();
}

static void test_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string what = shift_parameter(parameters);

    if (what == "raw") {
        string axis = shift_parameter(parameters);
        string stepstr = shift_parameter(parameters);
        string stepspersec = shift_parameter(parameters);
        if (axis.empty() || stepstr.empty() || stepspersec.empty()) {
            stream->printf("error: Need axis steps steps/sec\n");
            return;
        }

        char ax = toupper(axis[0]);
        uint8_t a = ax >= 'X' ? ax - 'X' : ax - 'A' + 3;
        int steps = strtol(stepstr.c_str(), NULL, 10);
        bool dir = steps >= 0;
        steps = std::abs(steps);

        std::string err;
        if (!THEROBOT.step_motor(a, dir, steps, strtol(stepspersec.c_str(), NULL, 10), err)) {
            stream->printf("error: %s\n", err.c_str());
        }
    } else {
        stream->printf("usage: test raw axis steps steps/sec\n");
        stream->printf(" jog, square and circle are macros:"
                       " o<test_square> call [size] [feed] [times]\n");
    }
}

void Robot::register_shell()
{
    static const SimpleShell::Command k_cmds[] = {
        { "get",    get_cmd,    "get [pos|wcs|state|status|fk|ik] - get system info", SimpleShell::QUERY },
        { "motion", motion_cmd, "motion [on|off] - trace the step ticker's state changes", SimpleShell::ACTION },
        { "prof",   prof_cmd,   "prof [on|off] - planner timings since the last prof", SimpleShell::ACTION },
        { "test",   test_cmd,   "test - run system tests", SimpleShell::ACTION },
        { "$#",     grblDP_cmd, nullptr, SimpleShell::SHELL },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_table, k_cmds, this);
}
