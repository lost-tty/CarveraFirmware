#include "libs/MachineTelemetry.h"
#include "libs/StatusSummary.h"
#include "libs/Persist.h"
#include "libs/checksumm.h"
#include "libs/utils.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Conveyor.h"
#include "modules/robot/Planner.h"
#include "modules/robot/Robot.h"
#include "modules/communication/GcodeDispatch.h"
#include "modules/communication/WirelessProbe.h"
#include "modules/tools/zprobe/ZProbe.h"
#include "modules/tools/zprobe/CartGridStrategy.h"
#include "modules/tools/laser/Laser.h"
#include "modules/tools/laser/LaserPublicAccess.h"
#include "modules/tools/spindle/SpindleControl.h"
#include "modules/tools/spindle/SpindlePublicAccess.h"
#include "modules/tools/endstops/Endstops.h"
#include "modules/tools/atc/ATCHandler.h"
#include "modules/tools/atc/ATCHandlerPublicAccess.h"
#include "modules/tools/temperaturecontrol/TemperatureControl.h"
#include "modules/tools/temperaturecontrol/TemperatureControlPublicAccess.h"
#include "modules/tools/temperaturecontrol/TemperatureControlPool.h"
#include "modules/tools/switch/SwitchPublicAccess.h"
#include "modules/tools/switch/SwitchPool.h"
#include "modules/utils/mainbutton/MainButton.h"

#include <cmath>
#include <tuple>

namespace MachineTelemetry {

static_assert(MAX_WCS == k_max_wcs, "k_max_wcs must match MAX_WCS");

static uint16_t clamp_u16(float v)
{
    if (!(v > 0.0F)) return 0;
    return v >= 65535.0F ? 65535u : (uint16_t)v;
}

static uint8_t clamp_u8(float v)
{
    if (!(v > 0.0F)) return 0;
    return v >= 255.0F ? 255u : (uint8_t)v;
}

bool get_switch(uint16_t name_cs, bool &state)
{
    struct pad_switch pad{};
    if (!SwitchPool::get_state(name_cs, &pad))
        return false;
    state = pad.state;
    return true;
}

static bool sw_on(uint16_t name_cs)
{
    bool state = false;
    return get_switch(name_cs, state) && state;
}

void get_live_status(LiveStatus &out)
{
    out = {};

    uint8_t state = machine_task.get_state();
    out.state = state;
    bool running = (state == RUN || state == HOME || state == JOG) && !THECONVEYOR.fenced().any;

    float mpos[3];
    if (THECONVEYOR.is_idle()) {
        Robot::wcs_t m = THEROBOT.get_axis_position();
        mpos[0] = std::get<X_AXIS>(m);
        mpos[1] = std::get<Y_AXIS>(m);
        mpos[2] = std::get<Z_AXIS>(m);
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

    Robot::wcs_t wpos = THEROBOT.mcs2wcs(mpos);
    out.wpos[0] = THEROBOT.from_millimeters(std::get<X_AXIS>(wpos));
    out.wpos[1] = THEROBOT.from_millimeters(std::get<Y_AXIS>(wpos));
    out.wpos[2] = THEROBOT.from_millimeters(std::get<Z_AXIS>(wpos));

    out.wcs_rot = THEROBOT.get_current_wcs_rotation();

    Robot::wcs_t g92 = THEROBOT.get_g92_offset();
    if (std::get<X_AXIS>(g92) != 0.0F || std::get<Y_AXIS>(g92) != 0.0F || std::get<Z_AXIS>(g92) != 0.0F) {
        out.flags |= LiveStatus::F_HAS_G52;
        out.g52[0] = THEROBOT.from_millimeters(-std::get<X_AXIS>(g92)) + 0.0F;
        out.g52[1] = THEROBOT.from_millimeters(-std::get<Y_AXIS>(g92)) + 0.0F;
        out.g52[2] = THEROBOT.from_millimeters(-std::get<Z_AXIS>(g92)) + 0.0F;
    }

    uint8_t modal = gcode_dispatch.get_modal_command();
    out.feed_cur = running ? THEROBOT.from_millimeters(THECONVEYOR.get_current_feedrate() * 60.0F) : 0.0F;
    out.feed_req = (THEROBOT.is_inverse_time_mode() && modal != 0)
        ? (running ? THEROBOT.from_millimeters(THECONVEYOR.get_nominal_feedrate() * 60.0F) : 0.0F)
        : THEROBOT.from_millimeters(THEROBOT.get_feed_rate(modal));
    out.feed_ovr = THECONVEYOR.feed_factor() * 100.0F;

    if (spindle_control != nullptr) {
        struct spindle_status ss{};
        spindle_control->get_status(&ss);
        out.flags |= LiveStatus::F_HAS_SPINDLE;
        if (ss.state)                  out.flags |= LiveStatus::F_SPINDLE_ON;
        if (THEROBOT.is_vacuum_mode()) out.flags |= LiveStatus::F_VACUUM_MODE;
        out.spindle_rpm = ss.current_rpm;
        out.spindle_target = ss.target_rpm;
        out.spindle_ovr = ss.factor;
    }
    if (sw_on(CHECKSUM("vacuum"))) out.flags |= LiveStatus::F_VACUUM_ON;
    if (sw_on(CHECKSUM("light")))  out.flags |= LiveStatus::F_LIGHT_ON;

    TempInfo temp;
    if (TemperatureControlPool::get_temperature(spindle_temperature_checksum, &temp)) {
        out.flags |= LiveStatus::F_HAS_SPINDLE_TEMP;
        out.spindle_temp = temp.current;
    }

    struct tool_status tool{};
    if (atc_handler.get_tool_status(&tool)) {
        out.flags |= LiveStatus::F_HAS_TOOL;
        out.active_tool = (int16_t)tool.active_tool;
        out.tool_offset = tool.tool_offset;
    }

    out.probe_voltage = wireless_probe.get_voltage();

    struct laser_status ls{};
    laser.get_status(&ls);
    if (ls.mode)    out.laser_flags |= LiveStatus::L_MODE;
    if (ls.state)   out.laser_flags |= LiveStatus::L_STATE;
    if (ls.testing) out.laser_flags |= LiveStatus::L_TESTING;
    out.laser_power = ls.power;
    out.laser_scale = ls.scale;

    out.atc_state = atc_handler.state();

    if (THEROBOT.is_compensating()) {
        out.flags |= LiveStatus::F_COMPENSATING;
        out.level_max_delta = THEROBOT.get_max_delta();
    }

    if (machine_task.is_halted()) {
        out.flags |= LiveStatus::F_HALTED;
        out.halt_reason = machine_task.halt_reason();
    }
}

void get_diagnose(DiagnoseState &out)
{
    out = {};

    if (spindle_control != nullptr) {
        struct spindle_status ss{};
        spindle_control->get_status(&ss);
        out.flags |= DiagnoseState::F_HAS_SPINDLE;
        if (ss.state) out.flags |= DiagnoseState::F_SPINDLE_ON;
        out.spindle_rpm = clamp_u16(ss.target_rpm);
    }

    struct laser_status ls{};
    laser.get_status(&ls);
    if (ls.state) out.flags |= DiagnoseState::F_LASER_ON;
    out.laser_power = clamp_u16(ls.power);

    auto read_diag_sw = [&](uint16_t cs, uint8_t bit, uint8_t *val) {
        struct pad_switch pad{};
        if (SwitchPool::get_state(cs, &pad)) {
            out.switch_present |= (uint8_t)(1u << bit);
            if (pad.state) out.switch_state |= (uint8_t)(1u << bit);
            if (val != nullptr) *val = clamp_u8(pad.value);
        }
    };
    read_diag_sw(CHECKSUM("vacuum"),       DiagnoseState::SW_VACUUM,     &out.vac_val);
    read_diag_sw(CHECKSUM("spindlefan"),   DiagnoseState::SW_FAN,        &out.fan_val);
    read_diag_sw(CHECKSUM("light"),        DiagnoseState::SW_LIGHT,      nullptr);
    read_diag_sw(CHECKSUM("extend"),       DiagnoseState::SW_EXTEND,     &out.ext_val);
    read_diag_sw(CHECKSUM("toolsensor"),   DiagnoseState::SW_TOOLSENSOR, nullptr);
    read_diag_sw(CHECKSUM("air"),          DiagnoseState::SW_AIR,        nullptr);
    read_diag_sw(CHECKSUM("probecharger"), DiagnoseState::SW_CHARGER,    nullptr);

    char es[6] = {};
    endstops.get_endstop_states(es);
    for (int i = 0; i < 6; ++i)
        if (es[i]) out.endstops |= (uint8_t)(1u << i);

    if (zprobe.getProbeStatus())     out.probe_bits |= (1u << DiagnoseState::PB_PROBE);
    if (zprobe.getCalibrateStatus()) out.probe_bits |= (1u << DiagnoseState::PB_CALIBRATE);
    char atc[2] = {};
    atc_handler.get_pin_status(atc);
    if (atc[0])                      out.probe_bits |= (1u << DiagnoseState::PB_ATC0);
    if (atc[1])                      out.probe_bits |= (1u << DiagnoseState::PB_ATC1);
    if (mainbutton.e_stop_state())   out.probe_bits |= (1u << DiagnoseState::PB_ESTOP);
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
        Robot::wcs_t o = THEROBOT.get_wcs_offset(i);
        out.wcs[i][0] = THEROBOT.from_millimeters(std::get<0>(o));
        out.wcs[i][1] = THEROBOT.from_millimeters(std::get<1>(o));
        out.wcs[i][2] = THEROBOT.from_millimeters(std::get<2>(o));
        out.wcs_rot[i] = THEROBOT.get_wcs_rotation(i);
    }
    const float *rd = endstops.get_g28_position();
    for (int i = 0; i < 3; ++i)
        out.g28[i] = THEROBOT.from_millimeters(rd[i]);

    Robot::wcs_t g92 = THEROBOT.get_g92_offset();
    out.g92[0] = THEROBOT.from_millimeters(std::get<0>(g92));
    out.g92[1] = THEROBOT.from_millimeters(std::get<1>(g92));
    out.g92[2] = THEROBOT.from_millimeters(std::get<2>(g92));

    Robot::wcs_t to = THEROBOT.get_tool_offset();
    out.tool_offset[0] = THEROBOT.from_millimeters(std::get<0>(to));
    out.tool_offset[1] = THEROBOT.from_millimeters(std::get<1>(to));
    out.tool_offset[2] = THEROBOT.from_millimeters(std::get<2>(to));

    float px, py, pz;
    std::tie(px, py, pz, out.probe_ok) = THEROBOT.get_last_probe_position();
    out.probe[0] = THEROBOT.from_millimeters(px);
    out.probe[1] = THEROBOT.from_millimeters(py);
    out.probe[2] = THEROBOT.from_millimeters(pz);
}

void get_atc_state(AtcState &out) { out = {}; atc_handler.get_state(out); }
void get_atc_rack(AtcRack &out)   { out = {}; atc_handler.get_rack(out); }

size_t list_temps(TempInfo *out, size_t max_out)
{
    return TemperatureControlPool::poll(out, max_out);
}

bool get_temp(uint16_t name_cs, TempInfo &out)
{
    out = {};
    return TemperatureControlPool::get_temperature(name_cs, &out);
}

bool get_temp_history(uint16_t name_cs, TempHistory &out)
{
    TemperatureControl *tc = TemperatureControlPool::find(name_cs);
    if (tc == nullptr) return false;
    out = {};
    tc->get_history(out);
    return true;
}

void get_level_info(LevelGridInfo &out) { out = {}; CartGridStrategy::get_info(out); }

bool get_level_chunk(uint8_t nx, uint8_t ny, uint8_t y, uint8_t x0, float *out, uint8_t n)
{
    return CartGridStrategy::get_chunk(nx, ny, y, x0, out, n);
}

} // namespace MachineTelemetry
