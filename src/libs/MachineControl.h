#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

// Operational hardware controls + single streaming developer-diagnostic service.
// Zero SimpleShell / StreamOutput / std::string on the machine side.

namespace MachineControl {

enum class PowerRail : uint8_t { V12 = 12, V24 = 24 };

// Operational hardware controls (host -> machine)
void sleep();
bool wake();
void set_power(PowerRail rail, bool on);
bool set_switch(uint16_t name_cs, bool on);
bool set_laser_mode(bool on);
bool set_laser_test(bool on);
bool erase_eeprom();

// Human-only developer diagnostics (1 streaming opcode, zero DTO bloat)
enum class DiagOp : uint8_t {
    POS,
    COMPENSATION,
    WP_STATE,
    PROF_DUMP,
    PROF_COUNT,    // arg0: 0=off, 1=on
    TRACE_MOTION,  // arg0: 0=off, 1=on
    STEP_MOTOR,    // arg0: axis, arg1: signed steps, arg2: steps/sec
    EEPROM_DUMP,
};

struct DiagReq {
    DiagOp  op;
    uint8_t _pad[3];
    int32_t arg0;
    int32_t arg1;
    int32_t arg2;
};

static_assert(std::is_trivially_copyable<DiagReq>::value && sizeof(DiagReq) == 16, "DiagReq layout");

using DiagSink = void (*)(void *ctx, const char *data, size_t len);

// Executes op and streams formatted lines via sink (if non-null). Returns false on error.
bool run_diag(const DiagReq &req, DiagSink sink = nullptr, void *ctx = nullptr);

inline bool run_diag(DiagOp op, int32_t a0 = 0, int32_t a1 = 0, int32_t a2 = 0,
                     DiagSink sink = nullptr, void *ctx = nullptr)
{
    DiagReq req{};
    req.op = op;
    req.arg0 = a0;
    req.arg1 = a1;
    req.arg2 = a2;
    return run_diag(req, sink, ctx);
}

} // namespace MachineControl
