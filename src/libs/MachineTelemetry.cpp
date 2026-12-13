#include "libs/MachineTelemetry.h"
#include "libs/StatusSummary.h"
#include "libs/Persist.h"
#include "libs/checksumm.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Conveyor.h"
#include "modules/robot/Planner.h"
#include "modules/robot/Robot.h"
#include "modules/communication/GcodeDispatch.h"
#include "modules/tools/endstops/Endstops.h"

#include <tuple>

extern "C" {
extern const MachineTelemetry::Hook __telemetry_hooks_start[];
extern const MachineTelemetry::Hook __telemetry_hooks_end[];
}

namespace MachineTelemetry {

static_assert(MAX_WCS == k_max_wcs, "k_max_wcs must match MAX_WCS");

static bool sw_on(uint16_t name_cs)
{
    bool state = false;
    return get_switch(name_cs, state) && state;
}

static void copy_wcs(float dst[3], const Robot::wcs_t &v, float sign = 1.0F)
{
    dst[0] = THEROBOT.from_millimeters(sign * std::get<X_AXIS>(v)) + 0.0F;
    dst[1] = THEROBOT.from_millimeters(sign * std::get<Y_AXIS>(v)) + 0.0F;
    dst[2] = THEROBOT.from_millimeters(sign * std::get<Z_AXIS>(v)) + 0.0F;
}

static void fill_motion(LiveStatus &out)
{
    uint8_t state = machine_task.get_state();
    out.state = state;
    bool running = (state == RUN || state == HOME || state == JOG) && !THECONVEYOR.fenced().any;

    float mpos[3];
    if (THECONVEYOR.is_idle()) {
        THEROBOT.get_axis_position(mpos, 3);
    } else {
        THEROBOT.get_real_machine_position(mpos);
    }

    uint8_t n = THEROBOT.get_number_registered_motors();
    if (n > k_max_axes) n = k_max_axes;
    out.n_axes = n;
    for (int i = 0; i < 3; ++i)
        out.mpos[i] = THEROBOT.from_millimeters(mpos[i]);
#if MAX_ROBOT_ACTUATORS > 3
    for (int i = A_AXIS; i < n; ++i)
        out.mpos[i] = THEROBOT.motor_position(i);
#endif

    copy_wcs(out.wpos, THEROBOT.mcs2wcs(mpos));
    out.wcs_rot = THEROBOT.get_current_wcs_rotation();

    Robot::wcs_t g92 = THEROBOT.get_g92_offset();
    if (std::get<X_AXIS>(g92) != 0.0F || std::get<Y_AXIS>(g92) != 0.0F || std::get<Z_AXIS>(g92) != 0.0F) {
        out.flags |= LiveStatus::F_HAS_G52;
        copy_wcs(out.g52, g92, -1.0F);
    }

    uint8_t modal = gcode_dispatch.get_modal_command();
    out.feed_cur = running ? THEROBOT.from_millimeters(THECONVEYOR.get_current_feedrate() * 60.0F) : 0.0F;
    out.feed_req = (THEROBOT.is_inverse_time_mode() && modal != 0)
        ? (running ? THEROBOT.from_millimeters(THECONVEYOR.get_nominal_feedrate() * 60.0F) : 0.0F)
        : THEROBOT.from_millimeters(THEROBOT.get_feed_rate(modal));
    out.feed_ovr = THECONVEYOR.feed_factor() * 100.0F;

    out.keepout_gen = THEROBOT.get_keepout_gen();
    if (THEROBOT.is_compensating()) {
        out.flags |= LiveStatus::F_COMPENSATING;
        out.level_max_delta = THEROBOT.get_max_delta();
    }
    if (machine_task.is_halted()) {
        out.flags |= LiveStatus::F_HALTED;
        out.halt_reason = machine_task.halt_reason();
    }
}

void get_live_status(LiveStatus &out)
{
    out = {};
    fill_motion(out);
    for (const Hook *h = __telemetry_hooks_start; h < __telemetry_hooks_end; ++h)
        if (h->fill_live != nullptr) h->fill_live(out);
}

void get_diagnose(DiagnoseState &out)
{
    out = {};

    char es[6] = {};
    endstops.get_endstop_states(es);
    for (int i = 0; i < 6; ++i)
        if (es[i]) out.endstops |= (uint8_t)(1u << i);

    for (const Hook *h = __telemetry_hooks_start; h < __telemetry_hooks_end; ++h)
        if (h->fill_diag != nullptr) h->fill_diag(out);
}

void get_modal_state(ModalState &out)
{
    out = {};
    uint8_t modal = gcode_dispatch.get_modal_command();
    out.modal_motion = modal;
    out.current_wcs = THEROBOT.get_current_wcs();
    out.plane = THEROBOT.get_plane_code();
    out.units = THEROBOT.get_units_code();
    out.stroke = THEROBOT.get_stroke_code();
    out.distance = THEROBOT.get_distance_code();
    out.feed_mode = THEROBOT.get_feed_mode_code();
    float tol = planner.path_tolerance();
    out.path_tolerance = tol > 0.0F ? THEROBOT.from_millimeters(tol) : 0.0F;
    if (sw_on(CHECKSUM("spindle"))) out.flags |= ModalState::F_SPINDLE;
    if (sw_on(CHECKSUM("mist")))    out.flags |= ModalState::F_MIST;
    if (sw_on(CHECKSUM("flood")))   out.flags |= ModalState::F_FLOOD;
    out.tool = (int16_t)persist.tool();
    out.feed_rate = (THEROBOT.is_inverse_time_mode() && modal != 0)
        ? THEROBOT.get_inverse_feed_rate()
        : THEROBOT.from_millimeters(THEROBOT.get_feed_rate(modal));
    out.s_value = THEROBOT.get_s_value();
}

void get_coords(Coords &out)
{
    out = {};
    out.current_wcs = THEROBOT.get_current_wcs();
    for (int i = 0; i < (int)k_max_wcs; ++i) {
        copy_wcs(out.wcs[i], THEROBOT.get_wcs_offset(i));
        out.wcs_rot[i] = THEROBOT.get_wcs_rotation(i);
    }
    const float *rd = endstops.get_g28_position();
    for (int i = 0; i < 3; ++i)
        out.g28[i] = THEROBOT.from_millimeters(rd[i]);

    copy_wcs(out.g92, THEROBOT.get_g92_offset());
    copy_wcs(out.tool_offset, THEROBOT.get_tool_offset());

    float px, py, pz;
    std::tie(px, py, pz, out.probe_ok) = THEROBOT.get_last_probe_position();
    out.probe[0] = THEROBOT.from_millimeters(px);
    out.probe[1] = THEROBOT.from_millimeters(py);
    out.probe[2] = THEROBOT.from_millimeters(pz);
}

void get_probe_result(ProbeResult &out)
{
    float px, py, pz;
    std::tie(px, py, pz, out.ok) = THEROBOT.get_last_probe_position();
    out.x = THEROBOT.from_millimeters(px);
    out.y = THEROBOT.from_millimeters(py);
    out.z = THEROBOT.from_millimeters(pz);
    out.seq = THEROBOT.get_probe_seq();
    out._pad = 0;
}

void get_keepout_header(KeepoutHeader &out)
{
    out.reach = THEROBOT.get_keepout_reach();
    out.mask = THEROBOT.get_keepout_mask();
    out.enabled = THEROBOT.get_stroke_code() == 22 ? 1 : 0;
    out.zones = KeepoutHeader::k_zones;
}

void get_keepout_zone(uint8_t n, KeepoutZone &out)
{
    const KeepOut z = THEROBOT.get_keepout(n);
    for (int i = 0; i < 3; ++i) {
        out.min[i] = z.min[i];
        out.max[i] = z.max[i];
    }
}

} // namespace MachineTelemetry
