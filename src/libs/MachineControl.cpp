#include "libs/MachineControl.h"
#include "libs/MachineTelemetry.h"

#include "libs/Persist.h"
#include "libs/Profile.h"
#include "libs/StepTicker.h"
#include "modules/communication/WirelessProbe.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Robot.h"
#include "modules/tools/laser/Laser.h"
#include "modules/tools/switch/SwitchPool.h"
#include "modules/utils/mainbutton/MainButton.h"
#include "us_ticker_api.h"
#include "system_LPC17xx.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>

namespace MachineControl {

void sleep() { mainbutton.sleep(); }
bool wake()  { return mainbutton.wake(); }

void set_power(PowerRail rail, bool on)
{
    if (rail == PowerRail::V12) mainbutton.set_power_12(on);
    else if (rail == PowerRail::V24) mainbutton.set_power_24(on);
}

bool set_switch(uint16_t name_cs, bool on) { return SwitchPool::set_state(name_cs, on); }
bool set_laser_mode(bool on)               { return laser.set_mode(on); }
bool set_laser_test(bool on)               { return laser.set_test(on); }
bool erase_eeprom()                        { return persist.erase(); }

static void emit(DiagSink sink, void *ctx, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void emit(DiagSink sink, void *ctx, const char *fmt, ...)
{
    if (sink == nullptr) return;
    char buf[96];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0)
        sink(ctx, buf, (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1);
}

bool run_diag(const DiagReq &req, DiagSink sink, void *ctx)
{
    switch (req.op) {
        case DiagOp::POS: {
            static const struct { Robot::position_source src; const char *tag, *prefix; } views[]{
                {Robot::WCS_POS, "C", "last "}, {Robot::REALTIME_WCS, "WCS", "realtime "},
                {Robot::REALTIME_MCS, "MCS", ""}, {Robot::ACTUATOR, "APOS", ""},
                {Robot::LAST_MILESTONE, "MP", ""}, {Robot::COMPENSATED, "CMP", ""},
            };
            char buf[80];
            for (auto &v : views) {
                THEROBOT.format_position(v.src, v.tag, buf, sizeof(buf));
                emit(sink, ctx, "%s%s\n", v.prefix, buf);
            }
            return true;
        }
        case DiagOp::COMPENSATION: {
            float curr[3], comp[3];
            THEROBOT.get_current_machine_position(curr);
            THEROBOT.get_real_machine_position(comp, true);
            emit(sink, ctx, "Curr: %1.3f,%1.3f,%1.3f, Comp: %1.3f,%1.3f,%1.3f\n",
                 curr[0], curr[1], curr[2], comp[0], comp[1], comp[2]);
            return true;
        }
        case DiagOp::WP_STATE:
            wireless_probe.request_state();
            return true;
        case DiagOp::TRACE_MOTION:
            machine_task.trace_motion(req.arg0 != 0);
            return true;
        case DiagOp::PROF_COUNT:
            step_ticker.count(req.arg0 != 0);
            return true;
        case DiagOp::PROF_DUMP: {
            static uint32_t last_cycles = 0, last_ticks = 0, last_us = 0;
            uint32_t cycles = step_ticker.isr_cycles - last_cycles;
            uint32_t ticks = step_ticker.isr_ticks - last_ticks;
            uint32_t now = us_ticker_read(), span_us = now - last_us;
            last_cycles = step_ticker.isr_cycles; last_ticks = step_ticker.isr_ticks; last_us = now;
            if (ticks > 0 && span_us > 0) {
                uint32_t per_tick = cycles / ticks;
                uint32_t share_tenths = (uint32_t)(((uint64_t)cycles * 1000) / ((uint64_t)span_us * (SystemCoreClock / 1000000)));
                emit(sink, ctx, "%-20s ticks %8lu  mean %5lu cycles  share %lu.%lu%%\n", "step isr",
                     (unsigned long)ticks, (unsigned long)per_tick,
                     (unsigned long)(share_tenths / 10), (unsigned long)(share_tenths % 10));
            }
            for (uint8_t i = 0; i < Profile::used; i++) {
                const Profile::Slot &s = Profile::slots[i];
                emit(sink, ctx, "%-20s calls %6lu  mean %5lu us  worst %5lu us  total %6lu ms\n", s.name,
                     (unsigned long)s.calls, (unsigned long)(s.calls ? s.us / s.calls : 0),
                     (unsigned long)s.worst, (unsigned long)(s.us / 1000));
            }
            Profile::reset();
            return true;
        }
        case DiagOp::STEP_MOTOR: {
            const char *err = nullptr;
            if (!THEROBOT.step_motor((uint8_t)req.arg0, req.arg1 >= 0,
                                     (unsigned)std::abs(req.arg1), (unsigned)req.arg2, err)) {
                emit(sink, ctx, "error: %s\n", err);
                return false;
            }
            return true;
        }
        case DiagOp::EEPROM_DUMP: {
            emit(sink, ctx, "tool: %d\r\n", persist.tool());
            emit(sink, ctx, "tool length offset: %1.3f\r\n", persist.tool_length());
            emit(sink, ctx, "reference tool Z: %1.3f, current tool Z: %1.3f\r\n",
                 persist.reference_z(), persist.tool_z());
            for (uint8_t n = 0; n < Persist::k_work_offsets; n++) {
                emit(sink, ctx, "%s: %1.3f, %1.3f, %1.3f\r\n", MachineTelemetry::wcs_name(n),
                     persist.work_offset(n, 0), persist.work_offset(n, 1), persist.work_offset(n, 2));
            }
            for (uint8_t i = 0; i < Persist::k_user_vars; i++) {
                if (!std::isnan(persist.user_var(i)))
                    emit(sink, ctx, "#%u: %1.4f\r\n", 501 + i, persist.user_var(i));
            }
            return true;
        }
    }
    return false;
}

} // namespace MachineControl
