#include "MachineExec.h"
#include "HostHooks.h"
#include "MachineParams.h"

#include "libs/Persist.h"
#include "libs/checksumm.h"
#include "modules/communication/GcodeDispatch.h"
#include "modules/robot/Conveyor.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Robot.h"
#include "modules/tools/atc/ATCHandler.h"
#include "modules/tools/laser/Laser.h"
#include "modules/tools/spindle/SpindleControl.h"
#include "modules/tools/spindle/SpindlePublicAccess.h"
#include "modules/tools/switch/SwitchPool.h"
#include "modules/tools/switch/SwitchPublicAccess.h"
#include "modules/tools/ToolHead.h"

#include <atomic>
#include <cmath>
#include <cstring>

MachineExec machine_exec;
static_assert(MachineExec::HALT_MANUAL == MANUAL, "HALT_MANUAL must match HaltReason::MANUAL");
static_assert(MachineExec::HALT_SCRIPT == SCRIPT, "HALT_SCRIPT must match HaltReason::SCRIPT");

bool MachineExec::homes_on_boot() const
{
    return THEROBOT.homes_on_boot();
}

ExecProgress MachineExec::progress() const
{
    Conveyor::Fenced f = THECONVEYOR.fenced();
    struct spindle_status ss{};
    bool has_spindle = spindle_control != nullptr;
    if (has_spindle) spindle_control->get_status(&ss);
    struct pad_switch vac{}, lit{};
    bool vac_on = SwitchPool::get_state(CHECKSUM("vacuum"), &vac) && vac.state;
    bool lit_on = SwitchPool::get_state(CHECKSUM("light"), &lit) && lit.state;
    return ExecProgress{
        machine_task.where().mark,
        f.mark,
        machine_task.motion_mark(),
        THECONVEYOR.finished_mark(),
        machine_task.get_state(),
        THEROBOT.get_number_registered_motors(),
        gcode_dispatch.ready(),
        machine_task.idle(),
        machine_task.work_pending(),
        machine_task.is_halted(),
        machine_task.is_feed_hold(),
        machine_task.is_feed_hold_enabled(),
        machine_task.is_jogging(),
        machine_task.homed(),
        gcode_dispatch.homed_check_enabled(),
        has_spindle && ss.state,
        has_spindle && ss.target_rpm > 0,
        vac_on,
        lit_on,
        f.any,
        THECONVEYOR.fence_settled(),
        THECONVEYOR.fence_reached(),
    };
}

bool MachineExec::take_error(uint32_t &source_mark)
{
    return gcode_dispatch.take_error(source_mark);
}

SubmitResult MachineExec::submit_cmd(const ExecCmd &cmd)
{
    return gcode_dispatch.submit_cmd(cmd);
}

SubmitResult MachineExec::submit_announce(const char *text, size_t len, uint32_t mark)
{
    return gcode_dispatch.run_announce(text, len, mark);
}

bool MachineExec::try_immediate_mdi(const gcode::Words &words)
{
    return gcode_dispatch.try_immediate_mdi(words);
}

bool MachineExec::submit_jog(const float delta[], uint8_t naxis, float scale, bool held,
                             uint32_t lease_ms)
{
    return machine_task.post_jog(delta, naxis, scale, held, lease_ms);
}

void MachineExec::renew_jog(uint32_t lease_ms)
{
    machine_task.renew_jog(lease_ms);
}

void MachineExec::abort_jog()
{
    machine_task.abort_jog();
}

void MachineExec::set_job_flags(uint8_t flags)
{
    machine_task.set_job_flags(flags);
}

static std::atomic<void (*)()> host_wake_fn{nullptr};
static std::atomic<bool (*)()> host_park_fn{nullptr};

void set_host_hooks(void (*wake)(), bool (*should_park)())
{
    host_wake_fn.store(wake, std::memory_order_release);
    host_park_fn.store(should_park, std::memory_order_release);
}

void notify_host()
{
    void (*fn)() = host_wake_fn.load(std::memory_order_acquire);
    if (fn != nullptr)
        fn();
}

bool host_should_park()
{
    bool (*fn)() = host_park_fn.load(std::memory_order_acquire);
    return fn != nullptr && fn();
}

void MachineExec::hold(bool on)
{
    machine_task.hold(on);
}

bool MachineExec::stop(bool stop_tools)
{
    bool stopped = machine_task.post_stop();
    if (stopped && stop_tools)
        tool_head.stop_all();
    return stopped;
}

void MachineExec::ask_drain()
{
    machine_task.ask_drain();
}

void MachineExec::halt(int reason, const char *msg)
{
    machine_task.halt(reason, msg);
}

void MachineExec::ask_fence(Fence kind, uint32_t source_mark)
{
    if (kind == FENCE_MARK) {
        THECONVEYOR.ask_fence_mark(source_mark);
        return;
    }
    THECONVEYOR.ask_fence(kind == FENCE_LINE ? Conveyor::FENCE_LINE
                        : kind == FENCE_PASS ? Conveyor::FENCE_PASS
                                             : Conveyor::FENCE_LIFT);
}

void MachineExec::end_run(bool job_ended)
{
    machine_task.enforce_keepout();
    if (job_ended) {
        THECONVEYOR.clear_executed();
        gcode_dispatch.program_end();
        THEROBOT.reset_feed_mode();
    } else {
        atc_handler.set_state(0);
    }
}

// --- Synchronized machine-state parameter access ---

static MachineParamTable *param_tables = nullptr;

void machine_add_params(MachineParamTable &slot, const MachineParam *rows, unsigned count,
                        void *context)
{
    slot = MachineParamTable{rows, count, context, param_tables};
    param_tables = &slot;
}

static const MachineParam *find_named_param(const char *name, void *&context)
{
    for (const MachineParamTable *t = param_tables; t != nullptr; t = t->next) {
        for (unsigned i = 0; i < t->count; i++) {
            if (strcmp(t->rows[i].name, name) != 0) continue;
            context = t->context;
            return &t->rows[i];
        }
    }
    return nullptr;
}

static ParamResult wait_motion_caught_up()
{
    if (machine_task.idle())
        return ParamResult::OK;

    if (!machine_task.is_halted()) {
        machine_task.ask_drain();
        return ParamResult::WAIT;
    }
    return ParamResult::UNKNOWN;
}

static float probe_axis(unsigned i)
{
    std::tuple<float, float, float, uint8_t> p = THEROBOT.get_last_probe_position();
    switch (i) {
        case 0: return std::get<0>(p);
        case 1: return std::get<1>(p);
        case 2: return std::get<2>(p);
        default: return std::get<3>(p);
    }
}

static float spindle_is_on(void *)
{
    struct spindle_status ss;
    if (spindle_control == nullptr) return 0.0f;
    spindle_control->get_status(&ss);
    return (float)ss.state;
}

static float param_laser_mode(void *)    { return (float)laser.is_laser_mode(); }
static float param_homed(void *)         { return (float)THEROBOT.is_homed_all_axes(); }
static float param_tlo(void *)           { return persist.tool_length(); }
static float param_probe_x(void *)       { return probe_axis(0); }
static float param_probe_y(void *)       { return probe_axis(1); }
static float param_probe_z(void *)       { return probe_axis(2); }
static float param_probe_ok(void *)      { return probe_axis(3); }
static float param_metric(void *)        { return THEROBOT.get_units_code() == 21; }
static float param_imperial(void *)      { return THEROBOT.get_units_code() == 20; }
static float param_feed_mode(void *)     { return THEROBOT.get_feed_mode_code(); }
static float param_wcs_rot(void *)       { return THEROBOT.get_current_wcs_rotation(); }

static constexpr MachineParam BUILTIN_PARAMS[] = {
    {"_laser_mode",    param_laser_mode,    true},
    {"_homed",         param_homed,         true},
    {"_spindle_on",    spindle_is_on,       true},
    {"_tlo",           param_tlo,           true},
    {"_probe_x",       param_probe_x,       true},
    {"_probe_y",       param_probe_y,       true},
    {"_probe_z",       param_probe_z,       true},
    {"_probe_ok",      param_probe_ok,      true},
    {"_metric",        param_metric,        true},
    {"_imperial",      param_imperial,      true},
    {"_feed_mode",     param_feed_mode,     true},
    {"_wcs_rot",       param_wcs_rot,       true},
};

void machine_init_params()
{
    static MachineParamTable slot;
    machine_add_params(slot, BUILTIN_PARAMS, nullptr);
}

bool MachineExec::has_param(int n) const
{
    if (n >= 501 && n < 501 + Persist::k_user_vars)
        return !std::isnan(persist.user_var(n - 501));
    switch (n) {
        case 2000: case 3026: case 3027:
        case 5021: case 5022: case 5023:
        case 5041: case 5042: case 5043:
#if MAX_ROBOT_ACTUATORS > 3
        case 5024: case 5044:
#endif
            return true;
    }
    return false;
}

ParamResult MachineExec::read_param(int n, float &v) const
{
    if (n >= 501 && n < 501 + Persist::k_user_vars) {
        float val = persist.user_var(n - 501);
        if (std::isnan(val))
            return ParamResult::UNKNOWN;
        v = val;
        return ParamResult::OK;
    }
    if (!has_param(n))
        return ParamResult::UNKNOWN;

    ParamResult ready = wait_motion_caught_up();
    if (ready != ParamResult::OK)
        return ready;

    float mpos[3];
    switch (n) {
        case 2000: v = persist.tool_length(); return ParamResult::OK;
        case 3026: v = persist.tool(); return ParamResult::OK;
        case 3027: {
            struct spindle_status ss;
            v = 0;
            if (spindle_control != nullptr) {
                spindle_control->get_status(&ss);
                v = ss.current_rpm;
            }
            return ParamResult::OK;
        }
        case 5021: case 5022: case 5023:
            THEROBOT.get_real_machine_position(mpos);
            v = mpos[n - 5021];
            return ParamResult::OK;
        case 5041: case 5042: case 5043: {
            THEROBOT.get_real_machine_position(mpos);
            Robot::wcs_t pos = THEROBOT.mcs2wcs(mpos);
            float w[3]{std::get<0>(pos), std::get<1>(pos), std::get<2>(pos)};
            v = THEROBOT.from_millimeters(w[n - 5041]);
            return ParamResult::OK;
        }
#if MAX_ROBOT_ACTUATORS > 3
        case 5024: case 5044:
            v = THEROBOT.motor_position(A_AXIS);
            return ParamResult::OK;
#endif
    }
    return ParamResult::UNKNOWN;
}

bool MachineExec::write_param(int n, float v)
{
    if (n >= 501 && n < 501 + Persist::k_user_vars) {
        persist.set_user_var(n - 501, v);
        return true;
    }
    return false;
}

bool MachineExec::has_named_param(const char *name) const
{
    void *context;
    return find_named_param(name, context) != nullptr;
}

ParamResult MachineExec::read_named_param(const char *name, float &v) const
{
    void *context;
    const MachineParam *p = find_named_param(name, context);
    if (p == nullptr)
        return ParamResult::UNKNOWN;

    if (p->machine) {
        ParamResult ready = wait_motion_caught_up();
        if (ready != ParamResult::OK)
            return ready;
    }
    v = p->get(context);
    return ParamResult::OK;
}

bool MachineExec::read_named_param_at(unsigned index, char *name, size_t name_cap, float &v) const
{
    for (const MachineParamTable *t = param_tables; t != nullptr; t = t->next) {
        if (index < t->count) {
            if (name != nullptr && name_cap > 0) {
                strncpy(name, t->rows[index].name, name_cap - 1);
                name[name_cap - 1] = '\0';
            }
            v = t->rows[index].get(t->context);
            return true;
        }
        index -= t->count;
    }
    return false;
}

void MachineExec::print_modal_state(StreamOutput *stream) const
{
    THEROBOT.print_state(stream);
}

void MachineExec::print_atc_state(StreamOutput *stream) const
{
    atc_handler.print_state(stream);
}
