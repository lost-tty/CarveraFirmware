#include "libs/Kernel.h"
#include "libs/MachineExec.h"
#include "libs/StatusSummary.h"
#include "libs/checksumm.h"
#include "libs/StreamOutput.h"
#include "modules/utils/player/Player.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Conveyor.h"
#include "modules/robot/Robot.h"
#include "modules/communication/GcodeDispatch.h"
#include "modules/communication/WirelessProbe.h"
#include "modules/tools/zprobe/ZProbe.h"
#include "modules/tools/laser/Laser.h"
#include "modules/tools/laser/LaserPublicAccess.h"
#include "modules/tools/spindle/SpindleControl.h"
#include "modules/tools/spindle/SpindlePublicAccess.h"
#include "modules/tools/endstops/Endstops.h"
#include "modules/tools/atc/ATCHandler.h"
#include "modules/tools/atc/ATCHandlerPublicAccess.h"
#include "modules/tools/temperaturecontrol/TemperatureControlPublicAccess.h"
#include "modules/tools/temperaturecontrol/TemperatureControlPool.h"
#include "modules/tools/switch/SwitchPublicAccess.h"
#include "modules/tools/switch/SwitchPool.h"
#include "modules/utils/mainbutton/MainButton.h"

#include <cstdarg>
#include <cstdio>
#include <tuple>

namespace {

constexpr size_t k_report_size = 384;
char report[k_report_size];

// Appends to a bounded report buffer; a field that no longer fits is cut, the end always fits
struct Report {
    char *buf;
    size_t cap;
    size_t n;

    Report(char *b, size_t c) : buf(b), cap(c), n(0) {}

    void put(const char *format, ...) __attribute__((format(printf, 2, 3)))
    {
        if (n >= cap) return;
        size_t room = cap - n;
        va_list args;
        va_start(args, format);
        int w = vsnprintf(buf + n, room, format, args);
        va_end(args);
        if (w > 0)
            n += (size_t)w < room ? (size_t)w : room - 1;
    }

    const char *end(const char *close, size_t &len)
    {
        while (*close)
            buf[n++] = *close++;
        buf[n] = '\0';
        len = n;
        return buf;
    }

    // the closing pair and the terminator
    static const size_t k_end = 3;
};

// rotary axes have no WCS offset, so MPos and WPos carry the same values for them
void put_rotary(Report &r)
{
#if MAX_ROBOT_ACTUATORS > 3
    for (int i = A_AXIS; i < THEROBOT.get_number_registered_motors(); ++i)
        r.put(",%1.4f", THEROBOT.motor_position(i));
#endif
}

void put_switch(Report &r, const char *name, char tag, bool with_value)
{
    struct pad_switch pad;
    if (!SwitchPool::get_state(get_checksum(name), &pad))
        return;
    if (with_value)
        r.put("|%c:%d,%d", tag, (int)pad.state, (int)pad.value);
    else
        r.put("|%c:%d", tag, (int)pad.state);
}

} // namespace

size_t MachineExec::status_fields(char *buf, size_t cap) const
{
    Report r(buf, cap);

    uint8_t state = THEKERNEL->get_state();
    bool running = (state == RUN || state == HOME || state == JOG) && !THECONVEYOR.fenced().any;

    // at rest the milestone is the position; in motion, held or paused only the actuators know
    float mpos[3];
    if (THECONVEYOR.is_idle()) {
        Robot::wcs_t m = THEROBOT.get_axis_position();
        mpos[0] = std::get<X_AXIS>(m); mpos[1] = std::get<Y_AXIS>(m); mpos[2] = std::get<Z_AXIS>(m);
    } else {
        THEROBOT.get_real_machine_position(mpos);
    }

    // machine position
    r.put("|MPos:%1.4f,%1.4f,%1.4f", THEROBOT.from_millimeters(mpos[0]),
          THEROBOT.from_millimeters(mpos[1]), THEROBOT.from_millimeters(mpos[2]));
    put_rotary(r);

    // work space position
    Robot::wcs_t pos = THEROBOT.mcs2wcs(mpos);
    r.put("|WPos:%1.4f,%1.4f,%1.4f", THEROBOT.from_millimeters(std::get<X_AXIS>(pos)),
          THEROBOT.from_millimeters(std::get<Y_AXIS>(pos)),
          THEROBOT.from_millimeters(std::get<Z_AXIS>(pos)));
    put_rotary(r);
    float wcs_rot = THEROBOT.get_current_wcs_rotation();
    if (wcs_rot != 0.0F) {
        r.put("|R:%1.4f", wcs_rot);
    }
    Robot::wcs_t g92 = THEROBOT.get_g92_offset();
    if (std::get<X_AXIS>(g92) != 0.0F || std::get<Y_AXIS>(g92) != 0.0F || std::get<Z_AXIS>(g92) != 0.0F) {
        r.put("|G52:%1.4f,%1.4f,%1.4f",
              THEROBOT.from_millimeters(-std::get<X_AXIS>(g92)) + 0.0F,
              THEROBOT.from_millimeters(-std::get<Y_AXIS>(g92)) + 0.0F,
              THEROBOT.from_millimeters(-std::get<Z_AXIS>(g92)) + 0.0F);
    }

    // current feedrate and requested fr and override
    uint8_t modal = gcode_dispatch.get_modal_command();
    float fr = running ? THEROBOT.from_millimeters(THECONVEYOR.get_current_feedrate() * 60.0F) : 0;
    float frr = (THEROBOT.is_inverse_time_mode() && modal != 0)
        ? (running ? THEROBOT.from_millimeters(THECONVEYOR.get_nominal_feedrate() * 60.0F) : 0.0F)
        : THEROBOT.from_millimeters(THEROBOT.get_feed_rate(modal));
    float fro = THECONVEYOR.feed_factor() * 100.0F;
    r.put("|F:%1.1f,%1.1f,%1.1f", fr, frr, fro);

    // current spindle rpm and request rpm and override
    struct spindle_status ss;
    if (spindle_control != nullptr) {
        spindle_control->get_status(&ss);
        r.put("|S:%1.1f,%1.1f,%1.1f,%d", ss.current_rpm, ss.target_rpm, ss.factor,
              int(THEKERNEL->get_vacuum_mode()));
    }

    // get spindle temperature
    struct pad_temperature temp;
    if (TemperatureControlPool::get_temperature(spindle_temperature_checksum, &temp)) {
        r.put(",%1.1f", temp.current_temperature);
    }

    // current tool number and tool offset
    struct tool_status tool;
    if (atc_handler.get_tool_status(&tool)) {
        r.put("|T:%d,%1.3f", tool.active_tool, tool.tool_offset);
    }

    // wireless probe current voltage
    r.put("|W:%1.2f", wireless_probe.get_voltage());

    // current Laser power and override
    struct laser_status ls;
    laser.get_status(&ls);
    r.put("|L:%d, %d, %d, %1.1f,%1.1f", int(ls.mode), int(ls.state), int(ls.testing), ls.power,
          ls.scale);

    // if doing atc
    if (atc_handler.state() != 0) {
        r.put("|A:%d", atc_handler.state());
    }

    // if auto leveling is active
    if (THEROBOT.is_compensating()) {
        r.put("|O:%1.3f", THEROBOT.get_max_delta());
    }

    // if halted
    if (machine_task.is_halted()) {
        r.put("|H:%d", machine_task.halt_reason());
    }

    return r.n;
}

const char *status_query_string(size_t &len)
{
    uint8_t state = status_merge_state(THEKERNEL->get_state(), player.host_state());
    Report r(report, k_report_size - Report::k_end);
    r.put("<%s", state_name(state));
    r.n += machine_exec.status_fields(r.buf + r.n, r.cap - r.n);
    r.n += player.status_fields(r.buf + r.n, r.cap - r.n);
    return r.end(">\n", len);
}

// return a Diagnose string
static const char *status_diagnose_string(size_t &len)
{
    Report r(report, k_report_size - Report::k_end);

    r.put("{");

    // spindle & laser
    struct spindle_status ss;
    if (spindle_control != nullptr) {
        spindle_control->get_status(&ss);
        r.put("S:%d,%d", (int)ss.state, (int)ss.target_rpm);
    }

    struct laser_status ls;
    laser.get_status(&ls);
    r.put("|L:%d,%d", (int)ls.state, (int)ls.power);

    // switches
    put_switch(r, "vacuum",       'V', true);
    put_switch(r, "spindlefan",   'F', true);
    put_switch(r, "light",        'G', false);
    // beep, extend in, extend out state, extend out value (Controller >= 0.9.13 layout)
    struct pad_switch ext{};
    SwitchPool::get_state(get_checksum("extend"), &ext);
    r.put(",0,0,%d,%d", (int)ext.state, (int)ext.value);
    put_switch(r, "toolsensor",   'T', false);
    put_switch(r, "air",          'R', false);
    put_switch(r, "probecharger", 'C', false);

    // endstops, probe/calibrate, ATC pins, e-stop
    char es[6] = {};
    endstops.get_endstop_states(es);
    r.put("|E:%d,%d,%d,%d,%d,%d", es[0], es[1], es[2], es[3], es[4], es[5]);

    r.put("|P:%d,%d", (int)zprobe.getProbeStatus(), (int)zprobe.getCalibrateStatus());

    char atc[2] = {};
    atc_handler.get_pin_status(atc);
    r.put("|A:%d,%d", atc[0], atc[1]);

    r.put("|I:%d", (int)mainbutton.e_stop_state());

    return r.end("}\n", len);
}

void status_send_query(StreamOutput *to, uint8_t type)
{
    size_t n;
    const char *s = status_query_string(n);
    to->send(type, s, n);
}

void status_send_diagnose(StreamOutput *to, uint8_t type)
{
    size_t n;
    const char *s = status_diagnose_string(n);
    to->send(type, s, n);
}
