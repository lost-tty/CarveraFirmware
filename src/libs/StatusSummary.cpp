#include "libs/StatusSummary.h"
#include "libs/MachineTelemetry.h"
#include "libs/StreamOutput.h"
#include "modules/utils/player/Player.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace {

constexpr size_t k_report_size = 384;
constexpr size_t k_end = 3; // closing pair + NUL
char report[k_report_size];

struct Buf {
    char *buf;
    size_t cap;
    size_t n;

    Buf(char *b, size_t c) : buf(b), cap(c), n(0) {}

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

    const char *finish(const char *close, size_t &len)
    {
        while (*close)
            buf[n++] = *close++;
        buf[n] = '\0';
        len = n;
        return buf;
    }
};

void put_rotary(Buf &r, const MachineTelemetry::LiveStatus &s)
{
    for (uint8_t i = 3; i < s.n_axes; ++i)
        r.put(",%1.4f", s.mpos[i]);
}

void put_diag_switch(Buf &r, const MachineTelemetry::DiagnoseState &d,
                     uint8_t bit, char tag, bool with_value, uint8_t val = 0)
{
    if ((d.switch_present & (1u << bit)) == 0)
        return;
    int st = (d.switch_state & (1u << bit)) ? 1 : 0;
    if (with_value)
        r.put("|%c:%d,%d", tag, st, (int)val);
    else
        r.put("|%c:%d", tag, st);
}

} // namespace

const char *status_query_string(size_t &len)
{
    MachineTelemetry::LiveStatus s;
    MachineTelemetry::get_live_status(s);

    uint8_t state = status_merge_state(s.state, player.host_state());
    Buf r(report, k_report_size - k_end);
    r.put("<%s", state_name(state));

    r.put("|MPos:%1.4f,%1.4f,%1.4f", s.mpos[0], s.mpos[1], s.mpos[2]);
    put_rotary(r, s);

    r.put("|WPos:%1.4f,%1.4f,%1.4f", s.wpos[0], s.wpos[1], s.wpos[2]);
    put_rotary(r, s);

    using LS = MachineTelemetry::LiveStatus;
    if (s.wcs_rot != 0.0F)
        r.put("|R:%1.4f", s.wcs_rot);
    if (s.flags & LS::F_HAS_G52)
        r.put("|G52:%1.4f,%1.4f,%1.4f", s.g52[0], s.g52[1], s.g52[2]);

    r.put("|F:%1.1f,%1.1f,%1.1f", s.feed_cur, s.feed_req, s.feed_ovr);

    if (s.flags & LS::F_HAS_SPINDLE)
        r.put("|S:%1.1f,%1.1f,%1.1f,%d", s.spindle_rpm, s.spindle_target, s.spindle_ovr,
              (s.flags & LS::F_VACUUM_MODE) ? 1 : 0);
    if (s.flags & LS::F_HAS_SPINDLE_TEMP)
        r.put(",%1.1f", s.spindle_temp);
    if (s.flags & LS::F_HAS_TOOL)
        r.put("|T:%d,%1.3f", (int)s.active_tool, s.tool_offset);

    r.put("|W:%1.2f", s.probe_voltage);
    r.put("|L:%d, %d, %d, %1.1f,%1.1f",
          (s.laser_flags & LS::L_MODE) ? 1 : 0, (s.laser_flags & LS::L_STATE) ? 1 : 0,
          (s.laser_flags & LS::L_TESTING) ? 1 : 0,
          s.laser_power, s.laser_scale);

    if (s.atc_state != 0)
        r.put("|A:%d", (int)s.atc_state);
    if (s.flags & LS::F_COMPENSATING)
        r.put("|O:%1.3f", s.level_max_delta);
    if (s.flags & LS::F_HALTED)
        r.put("|H:%d", (int)s.halt_reason);
    r.put("|K:%u", (unsigned)s.keepout_gen);

    r.n += player.status_fields(r.buf + r.n, r.cap - r.n);
    return r.finish(">\n", len);
}

void status_send_query(StreamOutput *to, uint8_t type)
{
    size_t n;
    const char *s = status_query_string(n);
    to->send(type, s, n);
}

void status_send_diagnose(StreamOutput *to, uint8_t type)
{
    MachineTelemetry::DiagnoseState d;
    MachineTelemetry::get_diagnose(d);

    using DS = MachineTelemetry::DiagnoseState;
    Buf r(report, k_report_size - k_end);
    r.put("{");
    if (d.flags & DS::F_HAS_SPINDLE)
        r.put("S:%d,%d", (d.flags & DS::F_SPINDLE_ON) ? 1 : 0, (int)d.spindle_rpm);
    r.put("|L:%d,%d", (d.flags & DS::F_LASER_ON) ? 1 : 0, (int)d.laser_power);

    put_diag_switch(r, d, DS::SW_VACUUM,     'V', true,  d.vac_val);
    put_diag_switch(r, d, DS::SW_FAN,        'F', true,  d.fan_val);
    put_diag_switch(r, d, DS::SW_LIGHT,      'G', false);
    // beep, extend in, extend out state, extend out value (Controller >= 0.9.13 layout)
    r.put(",0,0,%d,%d", (d.switch_state & (1u << DS::SW_EXTEND)) ? 1 : 0, (int)d.ext_val);
    put_diag_switch(r, d, DS::SW_TOOLSENSOR, 'T', false);
    put_diag_switch(r, d, DS::SW_AIR,        'R', false);
    put_diag_switch(r, d, DS::SW_CHARGER,    'C', false);

    r.put("|E:%d,%d,%d,%d,%d,%d",
          (d.endstops >> 0) & 1, (d.endstops >> 1) & 1, (d.endstops >> 2) & 1,
          (d.endstops >> 3) & 1, (d.endstops >> 4) & 1, (d.endstops >> 5) & 1);
    r.put("|P:%d,%d", (d.probe_bits >> DS::PB_PROBE) & 1, (d.probe_bits >> DS::PB_CALIBRATE) & 1);
    r.put("|A:%d,%d", (d.probe_bits >> DS::PB_ATC0) & 1,  (d.probe_bits >> DS::PB_ATC1) & 1);
    r.put("|I:%d",    (d.probe_bits >> DS::PB_ESTOP) & 1);

    size_t len;
    const char *s = r.finish("}\n", len);
    to->send(type, s, len);
}

void status_format_modal(StreamOutput *to)
{
    MachineTelemetry::ModalState m;
    MachineTelemetry::get_modal_state(m);

    char path[20];
    if (m.path_tolerance > 0.0F)
        snprintf(path, sizeof(path), "G64 P%g", (double)m.path_tolerance);
    else
        strcpy(path, "G61");

    using MS = MachineTelemetry::ModalState;
    to->printf("[G%d %s G%d G%d G%d G%d G%d %s M0 M%c M%c T%d F%1.4f S%1.4f]\n",
               m.modal_motion, MachineTelemetry::wcs_name(m.current_wcs),
               m.plane, m.units, m.stroke, m.distance, m.feed_mode, path,
               (m.flags & MS::F_SPINDLE) ? '3' : '5',
               (m.flags & MS::F_MIST) ? '7' : (m.flags & MS::F_FLOOD) ? '8' : '9',
               (int)m.tool, m.feed_rate, m.s_value);
}

void status_format_atc(StreamOutput *to)
{
    MachineTelemetry::AtcState a;
    MachineTelemetry::get_atc_state(a);
    to->printf("tool %d, length offset %1.3f\r\n", (int)a.tool, a.tool_length);
    to->printf("reference tool z %1.3f, current tool z %1.3f\r\n", a.reference_z, a.tool_z);
    to->printf("clamp %s, slot %s\r\n",
               a.clamp == MachineTelemetry::ClampState::CLAMPED ? "clamped" :
               a.clamp == MachineTelemetry::ClampState::LOOSED ? "loosed" : "unhomed",
               a.tool_detected ? "occupied" : "empty");
}
