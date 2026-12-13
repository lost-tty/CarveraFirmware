#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "modules/robot/ActuatorCoordinates.h"

// Pure machine -> host telemetry POD structs (fixed-width, trivially copyable,
// zero implicit padding, no pointers, no std::string, no RTOS headers).
// All GRBL/UI/CLI formatting lives on the host side in StatusSummary.cpp and MachineShell.cpp.

namespace MachineTelemetry {

static constexpr uint8_t k_max_axes   = MAX_ROBOT_ACTUATORS;
static constexpr uint8_t k_max_wcs    = 9;
static constexpr uint8_t k_rack_slots = 7;

inline const char *wcs_name(uint8_t n)
{
    static const char *const names[k_max_wcs] = {
        "G54", "G55", "G56", "G57", "G58", "G59", "G59.1", "G59.2", "G59.3"
    };
    return n < k_max_wcs ? names[n] : "G54";
}

enum class ClampState : uint8_t { UNHOMED = 0, CLAMPED = 1, LOOSED = 2 };

// Replaces machine-side status_fields() ASCII formatter; host formats `<State|MPos:...|...>`
struct LiveStatus {
    enum Flag : uint16_t {
        F_HAS_SPINDLE      = 1u << 0,
        F_VACUUM_MODE      = 1u << 1,
        F_HAS_TOOL         = 1u << 2,
        F_HAS_G52          = 1u << 3,
        F_COMPENSATING     = 1u << 4,
        F_HALTED           = 1u << 5,
        F_HAS_SPINDLE_TEMP = 1u << 6,
        F_SPINDLE_ON       = 1u << 7,
        F_VACUUM_ON        = 1u << 8,
        F_LIGHT_ON         = 1u << 9,
    };
    enum LaserFlag : uint8_t {
        L_MODE    = 1u << 0,
        L_STATE   = 1u << 1,
        L_TESTING = 1u << 2,
    };

    float    mpos[k_max_axes];
    float    wpos[3];
    float    g52[3];
    float    wcs_rot;
    float    feed_cur;
    float    feed_req;
    float    feed_ovr;
    float    spindle_rpm;
    float    spindle_target;
    float    spindle_ovr;
    float    spindle_temp;
    float    probe_voltage;
    float    laser_power;
    float    laser_scale;
    float    tool_offset;
    float    level_max_delta;
    int16_t  active_tool;
    uint16_t flags;
    uint16_t keepout_gen;
    uint8_t  n_axes;
    uint8_t  state;
    uint8_t  halt_reason;
    uint8_t  atc_state;
    uint8_t  laser_flags;
    uint8_t  _pad;
};

// Replaces machine-side diagnose_fields() ASCII formatter; host formats `{S:...|I:...}`
struct DiagnoseState {
    enum Flag : uint8_t {
        F_HAS_SPINDLE = 1u << 0,
        F_SPINDLE_ON  = 1u << 1,
        F_LASER_ON    = 1u << 2,
    };
    enum SwitchBit : uint8_t {
        SW_VACUUM     = 0,
        SW_FAN        = 1,
        SW_LIGHT      = 2,
        SW_EXTEND     = 3,
        SW_TOOLSENSOR = 4,
        SW_AIR        = 5,
        SW_CHARGER    = 6,
    };
    enum ProbeBit : uint8_t {
        PB_PROBE     = 0,
        PB_CALIBRATE = 1,
        PB_ATC0      = 2,
        PB_ATC1      = 3,
        PB_ESTOP     = 4,
    };

    uint16_t spindle_rpm;
    uint16_t laser_power;
    uint8_t  flags;
    uint8_t  switch_present;
    uint8_t  switch_state;
    uint8_t  vac_val;
    uint8_t  fan_val;
    uint8_t  ext_val;
    uint8_t  endstops;   // 6-bit mask
    uint8_t  probe_bits;
};

struct ModalState {
    enum Flag : uint8_t {
        F_SPINDLE = 1u << 0,
        F_MIST    = 1u << 1,
        F_FLOOD   = 1u << 2,
    };

    float   path_tolerance; // in current units (<=0: G61)
    float   feed_rate;      // in current units (or 1/min in G93)
    float   s_value;
    int16_t tool;
    uint8_t modal_motion;   // G0..G3
    uint8_t current_wcs;    // 0..8 (G54..G59.3)
    uint8_t plane;          // 17/18/19
    uint8_t units;          // 20/21
    uint8_t stroke;         // 22/23
    uint8_t distance;       // 90/91
    uint8_t feed_mode;      // 93/94
    uint8_t flags;
    uint8_t _pad[2];
};

struct Coords {
    float   wcs[k_max_wcs][3];
    float   wcs_rot[k_max_wcs];
    float   g28[3];
    float   g92[3];
    float   tool_offset[3];
    float   probe[3];
    uint8_t current_wcs;
    uint8_t probe_ok;
    uint8_t _pad[2];
};

struct KeepoutHeader {
    static constexpr uint8_t k_zones = 16;
    float    reach;
    uint16_t mask;
    uint8_t  enabled;
    uint8_t  zones;
};

struct KeepoutZone {
    float min[3];
    float max[3];
};

struct ProbeResult {
    float    x;
    float    y;
    float    z;
    uint16_t seq;
    uint8_t  ok;
    uint8_t  _pad;
};

struct AtcState {
    float      tool_length;
    float      reference_z;
    float      tool_z;
    int16_t    tool;
    ClampState clamp;
    uint8_t    tool_detected;
};

struct AtcRack {
    float slot[k_rack_slots][3];
    float probe[3];
};

struct TempInfo {
    float    current;
    float    target;
    int16_t  pwm;
    uint16_t id;
    char     designator[16];
};

struct TempHistory {
    static constexpr uint8_t k_max_samples = 20;
    float    warn_c;
    uint16_t period_s;
    int16_t  max_c;
    uint8_t  count;
    uint8_t  half_c[k_max_samples]; // value * 0.5 C
    uint8_t  _pad[3];
};

struct LevelGridInfo {
    float   x_start;
    float   y_start;
    float   x_size;
    float   y_size;
    float   max_delta;
    uint8_t valid;
    uint8_t active;
    uint8_t nx;
    uint8_t ny;
};

static_assert(std::is_trivially_copyable<LiveStatus>::value    && sizeof(LiveStatus)    == 88 + 4 * k_max_axes, "LiveStatus layout");
static_assert(std::is_trivially_copyable<DiagnoseState>::value && sizeof(DiagnoseState) == 12,  "DiagnoseState layout");
static_assert(std::is_trivially_copyable<ModalState>::value    && sizeof(ModalState)    == 24,  "ModalState layout");
static_assert(std::is_trivially_copyable<Coords>::value        && sizeof(Coords)        == 196, "Coords layout");
static_assert(std::is_trivially_copyable<KeepoutHeader>::value && sizeof(KeepoutHeader) == 8,  "KeepoutHeader layout");
static_assert(std::is_trivially_copyable<KeepoutZone>::value   && sizeof(KeepoutZone)   == 24, "KeepoutZone layout");
static_assert(std::is_trivially_copyable<ProbeResult>::value   && sizeof(ProbeResult)   == 16, "ProbeResult layout");
static_assert(std::is_trivially_copyable<AtcState>::value      && sizeof(AtcState)      == 16,  "AtcState layout");
static_assert(std::is_trivially_copyable<AtcRack>::value       && sizeof(AtcRack)       == 96,  "AtcRack layout");
static_assert(std::is_trivially_copyable<TempInfo>::value      && sizeof(TempInfo)      == 28,  "TempInfo layout");
static_assert(std::is_trivially_copyable<TempHistory>::value   && sizeof(TempHistory)   == 32,  "TempHistory layout");
static_assert(std::is_trivially_copyable<LevelGridInfo>::value && sizeof(LevelGridInfo) == 24,  "LevelGridInfo layout");

inline uint16_t clamp_u16(float v) { return !(v > 0.0F) ? 0u : (v >= 65535.0F ? 65535u : (uint16_t)v); }

struct Hook {
    void (*fill_live)(LiveStatus &);
    void (*fill_diag)(DiagnoseState &);
};
#define TELEMETRY_HOOK(name, live_fn, diag_fn) \
    static const MachineTelemetry::Hook name __attribute__((used, section(".telemetry_hooks"))) = { (live_fn), (diag_fn) }

void   get_live_status(LiveStatus &out);
void   get_diagnose(DiagnoseState &out);
bool   get_switch(uint16_t name_cs, bool &state);
void   get_modal_state(ModalState &out);
void   get_coords(Coords &out);
void   get_keepout_header(KeepoutHeader &out);
void   get_keepout_zone(uint8_t n, KeepoutZone &out);
void   get_probe_result(ProbeResult &out);
void   get_atc_state(AtcState &out);
void   get_atc_rack(AtcRack &out);
size_t list_temps(TempInfo *out, size_t max_out);
bool   get_temp(uint16_t name_cs, TempInfo &out);
bool   get_temp_history(uint16_t name_cs, TempHistory &out);
void   get_level_info(LevelGridInfo &out);
bool   get_level_chunk(uint8_t nx, uint8_t ny, uint8_t y, uint8_t x0, float *out, uint8_t n);

} // namespace MachineTelemetry
