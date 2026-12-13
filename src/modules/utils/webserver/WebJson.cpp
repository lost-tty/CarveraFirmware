#include "WebJson.h"

#include "libs/Frame.h"
#include "libs/MachineTelemetry.h"
#include "libs/StatusSummary.h"
#include "modules/utils/player/Player.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>

namespace WebJson {

void Buf::ch(char c)
{
    if (p < end) {
        *p++ = c;
        *p = '\0';
    } else {
        trunc = true;
    }
}

void Buf::raw(const char* s)
{
    if (s == nullptr) return;
    while (*s != '\0') {
        if (p < end) *p++ = *s++;
        else { trunc = true; break; }
    }
    *p = '\0';
}

void Buf::fmt(const char* format, ...)
{
    size_t room = (size_t)(end - p) + 1;
    va_list args;
    va_start(args, format);
    int w = vsnprintf(p, room, format, args);
    va_end(args);
    if (w < 0) return;
    if ((size_t)w >= room) {
        p = end;
        *p = '\0';
        trunc = true;
    } else {
        p += w;
    }
}

void Buf::str(const char* s)
{
    ch('"');
    if (s != nullptr) {
        for (; *s != '\0'; ++s) {
            unsigned char c = (unsigned char)*s;
            switch (c) {
                case '"':  raw("\\\""); break;
                case '\\': raw("\\\\"); break;
                case '\b': raw("\\b");  break;
                case '\f': raw("\\f");  break;
                case '\n': raw("\\n");  break;
                case '\r': raw("\\r");  break;
                case '\t': raw("\\t");  break;
                default:
                    if (c < 0x20) fmt("\\u%04x", (unsigned)c);
                    else ch((char)c);
                    break;
            }
        }
    }
    ch('"');
}

void Buf::flt(float v, const char* format)
{
    if (!std::isfinite(v)) { raw("0"); return; }
    if (v == 0.0f) v = 0.0f;
    fmt(format, (double)v);
}

void Buf::key(const char* k)
{
    if (sep) ch(',');
    sep = true;
    ch('"'); raw(k); raw("\":");
}

void Buf::arr(const char* k, const float* v, size_t n, const char* f)
{
    key(k);
    ch('[');
    for (size_t i = 0; i < n; ++i) {
        if (i > 0) ch(',');
        flt(v[i], f);
    }
    ch(']');
}

bool is_ws_json(uint8_t type)
{
    return type == Frame::STATUS || type == Frame::MODAL || type == Frame::DIAG
           || type == Frame::ATC || type == Frame::JOB;
}

static size_t format_status(char* dst, size_t cap)
{
    MachineTelemetry::LiveStatus s;
    MachineTelemetry::get_live_status(s);
    using LS = MachineTelemetry::LiveStatus;

    float wpos[MachineTelemetry::k_max_axes];
    for (uint8_t i = 0; i < s.n_axes; ++i) wpos[i] = i < 3 ? s.wpos[i] : s.mpos[i];
    const float feed[3] = { s.feed_cur, s.feed_req, s.feed_ovr };

    Buf b(dst, cap);
    b.obj();
    b.kv("s", state_name(status_merge_state(s.state, player.host_state())));
    b.arr("m", s.mpos, s.n_axes, "%.4f");
    b.arr("w", wpos, s.n_axes, "%.4f");
    if (s.wcs_rot != 0.0f)         b.kv("r", s.wcs_rot, "%.4f");
    if (s.flags & LS::F_HAS_G52)   b.arr("g52", s.g52, 3, "%.4f");
    b.arr("f", feed, 3, "%.1f");

    if (s.flags & LS::F_HAS_SPINDLE) {
        const float sp[5] = { s.spindle_rpm, s.spindle_target, s.spindle_ovr,
                              (s.flags & LS::F_VACUUM_MODE) ? 1.0f : 0.0f, s.spindle_temp };
        b.arr("sp", sp, (s.flags & LS::F_HAS_SPINDLE_TEMP) ? 5 : 4, "%.1f");
    }
    if (s.flags & LS::F_HAS_TOOL) {
        b.key("t"); b.fmt("[%d,", (int)s.active_tool); b.flt(s.tool_offset, "%.3f"); b.ch(']');
    }
    b.kv("wp", s.probe_voltage, "%.2f");
    {
        const float l[5] = { (s.laser_flags & LS::L_MODE) ? 1.0f : 0.0f,
                             (s.laser_flags & LS::L_STATE) ? 1.0f : 0.0f,
                             (s.laser_flags & LS::L_TESTING) ? 1.0f : 0.0f,
                             s.laser_power, s.laser_scale };
        b.arr("l", l, 5, "%.1f");
    }
    if (s.atc_state != 0)              b.kv("a", (unsigned)s.atc_state);
    if (s.flags & LS::F_COMPENSATING)  b.kv("o", s.level_max_delta, "%.3f");
    if (s.flags & LS::F_HALTED)        b.kv("h", (unsigned)s.halt_reason);
    b.kv("k", (unsigned)s.keepout_gen);

    uint32_t lines, secs;
    uint8_t pct;
    if (player.get_progress(lines, pct, secs)) {
        b.key("p");
        b.fmt("[%lu,%u,%lu,1]", (unsigned long)lines, (unsigned)pct, (unsigned long)secs);
    }
    b.end_obj();
    return b.overflow() ? 0 : b.len();
}

static size_t format_modal(char* dst, size_t cap)
{
    MachineTelemetry::ModalState m;
    MachineTelemetry::get_modal_state(m);
    using MS = MachineTelemetry::ModalState;

    Buf b(dst, cap);
    b.obj();
    b.kv("m",    (unsigned)m.modal_motion);
    b.kv("wcs",  MachineTelemetry::wcs_name(m.current_wcs));
    b.kv("pl",   (unsigned)m.plane);
    b.kv("u",    (unsigned)m.units);
    b.kv("st",   (unsigned)m.stroke);
    b.kv("d",    (unsigned)m.distance);
    b.kv("fm",   (unsigned)m.feed_mode);
    b.kv("tol",  m.path_tolerance, "%g");
    b.kv("sp",   (m.flags & MS::F_SPINDLE) ? 3 : 5);
    b.kv("cool", (m.flags & MS::F_MIST) ? 7 : (m.flags & MS::F_FLOOD) ? 8 : 9);
    b.kv("t",    (int)m.tool);
    b.kv("f",    m.feed_rate, "%.4f");
    b.kv("s",    m.s_value, "%.4f");
    b.end_obj();
    return b.overflow() ? 0 : b.len();
}

static size_t format_diag(char* dst, size_t cap)
{
    MachineTelemetry::DiagnoseState d;
    MachineTelemetry::get_diagnose(d);
    using DS = MachineTelemetry::DiagnoseState;

    Buf b(dst, cap);
    b.obj();
    if (d.flags & DS::F_HAS_SPINDLE) {
        b.key("sp"); b.fmt("[%d,%u]", (d.flags & DS::F_SPINDLE_ON) ? 1 : 0, (unsigned)d.spindle_rpm);
    }
    auto sw_val = [&](uint8_t bit, const char* k, uint8_t val) {
        if (d.switch_present & (1u << bit)) { b.key(k); b.fmt("[%d,%u]", (d.switch_state >> bit) & 1, (unsigned)val); }
    };
    auto sw_bit = [&](uint8_t bit, const char* k) {
        if (d.switch_present & (1u << bit)) b.kv(k, (int)((d.switch_state >> bit) & 1));
    };
    sw_val(DS::SW_VACUUM,     "v", d.vac_val);
    sw_val(DS::SW_FAN,        "f", d.fan_val);
    sw_bit(DS::SW_LIGHT,      "g");
    sw_bit(DS::SW_AIR,        "r");
    sw_bit(DS::SW_CHARGER,    "c");
    sw_bit(DS::SW_TOOLSENSOR, "t");

    b.key("e"); b.fmt("[%d,%d,%d,%d,%d,%d]",
        (d.endstops >> 0) & 1, (d.endstops >> 1) & 1, (d.endstops >> 2) & 1,
        (d.endstops >> 3) & 1, (d.endstops >> 4) & 1, (d.endstops >> 5) & 1);
    b.key("p"); b.fmt("[%d,%d]", (d.probe_bits >> DS::PB_PROBE) & 1, (d.probe_bits >> DS::PB_CALIBRATE) & 1);
    b.key("a"); b.fmt("[%d,%d]", (d.probe_bits >> DS::PB_ATC0) & 1,  (d.probe_bits >> DS::PB_ATC1) & 1);
    b.kv("i", (int)((d.probe_bits >> DS::PB_ESTOP) & 1));
    b.end_obj();
    return b.overflow() ? 0 : b.len();
}

static size_t format_atc(char* dst, size_t cap)
{
    MachineTelemetry::AtcState a;
    MachineTelemetry::get_atc_state(a);
    const char* clamp = a.clamp == MachineTelemetry::ClampState::CLAMPED ? "clamped"
                      : a.clamp == MachineTelemetry::ClampState::LOOSED  ? "loosed" : "unhomed";
    Buf b(dst, cap);
    b.obj();
    b.kv("t",     (int)a.tool);
    b.kv("tlo",   a.tool_length, "%.3f");
    b.kv("rz",    a.reference_z, "%.3f");
    b.kv("tz",    a.tool_z, "%.3f");
    b.kv("clamp", clamp);
    b.kv("occ",   a.tool_detected);
    b.end_obj();
    return b.overflow() ? 0 : b.len();
}

size_t format_ws(uint8_t type, char* dst, size_t cap)
{
    switch (type) {
        case Frame::STATUS: return format_status(dst, cap);
        case Frame::MODAL:  return format_modal(dst, cap);
        case Frame::DIAG:   return format_diag(dst, cap);
        case Frame::ATC:    return format_atc(dst, cap);
        case Frame::JOB:    return player.format_job_json(dst, cap);
        default:            return 0;
    }
}

} // namespace WebJson
