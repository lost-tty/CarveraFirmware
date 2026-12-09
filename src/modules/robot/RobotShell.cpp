#include "Robot.h"
#include "MachineTask.h"
#include "BaseSolution.h"
#include "Planner.h"
#include "libs/Kernel.h"
#include "libs/MachineExec.h"
#include "libs/Profile.h"
#include "libs/Persist.h"
#include "libs/StepTicker.h"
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
    float tol = THEKERNEL->planner.path_tolerance();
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
        struct pad_temperature temp;
        string type = shift_parameter(parameters);
        if (type == "history") {
            string dev = shift_parameter(parameters);
            TemperatureControl *tc = TemperatureControlPool::find(get_checksum(dev.empty() ? "spindle" : dev));
            if (tc != nullptr) tc->dump_history(stream);
            else stream->printf("error:unknown temperature device\n");
        } else if (type.empty()) {
            std::vector<struct pad_temperature> controllers;
            TemperatureControlPool::poll(controllers);
            if (controllers.empty()) stream->printf("no heaters found\r\n");
            for (auto &c : controllers) {
                stream->printf("%s (%d) temp: %f/%f @%d\r\n", c.designator.c_str(), c.id, c.current_temperature, c.target_temperature, c.pwm);
            }
        } else {
            bool ok = TemperatureControlPool::get_temperature(get_checksum(type), &temp);
            if (ok) {
                stream->printf("%s temp: %f/%f @%d\r\n", type.c_str(), temp.current_temperature, temp.target_temperature, temp.pwm);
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
        THEKERNEL->send_query(stream, Frame::INFO);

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

static void jog_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    int n_motors = THEROBOT.get_number_registered_motors();

    enum { STEP, HELD, STOP } want = STEP;
    float scale = 1.0F;
    float delta[n_motors];
    for (int i = 0; i < n_motors; ++i) {
        delta[i] = 0;
    }

    if (parameters.empty()) {
        stream->printf("usage: $J [-c] X0.01 [F0.5] - axis can be XYZABC, optional speed is a "
                       "scale of max_rate. -c runs until -s stops it or it reaches a limit\n");
        return;
    }

    while (!parameters.empty()) {
        string p = shift_parameter(parameters);
        if (p.empty()) continue;

        if (p == "-c" || p == "-s") {
            if (want != STEP) { stream->printf("error:-c and -s are opposites\n"); return; }
            want = p == "-c" ? HELD : STOP;
            continue;
        }

        char ax = toupper(p[0]);
        if (ax == 'F') {
            scale = strtof(p.substr(1).c_str(), nullptr);
            continue;
        }

        if (!((ax >= 'X' && ax <= 'Z') || (ax >= 'A' && ax <= 'C'))) {
            stream->printf("error:bad axis %c\n", ax);
            return;
        }

        uint8_t a = ax >= 'X' ? ax - 'X' : ax - 'A' + 3;
        if (a >= n_motors) {
            stream->printf("error:axis out of range %c\n", ax);
            return;
        }

        delta[a] = strtof(p.substr(1).c_str(), nullptr);
    }

    bool ok = true;
    switch (want) {
        case STOP: machine_exec.abort_jog(); break;
        case HELD: ok = machine_exec.submit_jog(delta, n_motors, scale, true, 300); break;
        case STEP: ok = THEROBOT.jog(delta, scale); break;
    }
    if (!ok) stream->printf("error:jog refused\n");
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
        THEKERNEL->step_ticker.count(on);
        stream->printf("step isr counting %s\n", on ? "on" : "off");
        return;
    }
    {
        StepTicker &t = THEKERNEL->step_ticker;
        static uint32_t last_cycles = 0, last_ticks = 0, last_us = 0;
        uint32_t cycles = t.isr_cycles - last_cycles, ticks = t.isr_ticks - last_ticks;
        uint32_t now = us_ticker_read(), span_us = now - last_us;
        last_cycles = t.isr_cycles; last_ticks = t.isr_ticks; last_us = now;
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

void Robot::register_shell()
{
    static const SimpleShell::Command k_cmds[] = {
        { "get",    get_cmd,    "get [pos|wcs|state|status|fk|ik] - get system info", SimpleShell::QUERY },
        { "motion", motion_cmd, "motion [on|off] - trace the step ticker's state changes", SimpleShell::ACTION },
        { "prof",   prof_cmd,   "prof [on|off] - planner timings since the last prof", SimpleShell::ACTION },
        { "$#",     grblDP_cmd, nullptr, SimpleShell::SHELL },
        { "$J",     jog_cmd,    nullptr, SimpleShell::SHELL },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_table, k_cmds, this);
}
