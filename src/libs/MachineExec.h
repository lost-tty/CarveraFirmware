#pragma once

#include "modules/communication/utils/GcodeLine.h"

#include <cstddef>
#include <cstdint>

class StreamOutput;

enum class SubmitResult : uint8_t { ACCEPTED, FULL, REJECTED };

// Result of reading a machine-state parameter after queued motion completes.
enum class ParamResult : uint8_t { OK, WAIT, UNKNOWN };

// One primitive G/M-code command submitted by host to machine (already planned and macro-expanded).
struct ExecCmd {
    const gcode::Words *words; // words of this single block
    uint8_t cmd_index;         // index of command word in *words (words->size() for bare T/S)
    uint8_t modal_motion;      // active host modal motion (G0..G3) synced to machine
    uint32_t mark;             // host source mark (0 for MDI/none)
    bool mcs;                  // G53 machine coordinates
    bool no_smooth;            // exact-stop boundary (single-step or breakpoint)
    bool drains;               // must wait for motion queue to drain before running
    bool needs_homed;          // refused if homed_check enabled and not homed
    bool when_halted;          // allowed while machine is halted
};

// Execution progress snapshot reported by the machine to the job player / host.
// Plain value types only so this same structure can be carried over a link.
struct ExecProgress {
    uint32_t executed_mark;   // source mark the machine has reached (0: none)
    uint32_t fenced_mark;     // source mark paused at a conveyor fence (0: none)
    uint32_t motion_mark;     // monotonic motion queue mark for drain/stop fences
    uint32_t motion_finished; // monotonic motion mark completed by conveyor
    uint8_t state;            // Kernel state enum (IDLE/RUN/HOLD/HOME/ALARM/JOG/SUSPEND/SLEEP)
    uint8_t axes;             // registered motion axes (X, Y, Z, [A], [B])
    bool ready;               // ready to accept another submitted command
    bool idle;                // motion queue empty and machine quiet
    bool work_pending;        // tickets queued ahead of the conveyor
    bool halted;              // alarm / halt active
    bool feed_hold;           // feed hold active
    bool feed_hold_enabled;   // feed hold mode enabled
    bool jogging;             // jog motion active
    bool homed;               // all axes homed
    bool homed_check;         // M887/M888 homing check enabled
    bool spindle_on;          // spindle currently running
    bool spindle_ready;       // spindle configured with non-zero target RPM
    bool vacuum_on;           // vacuum switch currently on
    bool light_on;            // work light switch currently on
    bool fence_any;           // a fenced block exists
    bool fence_settled;       // pending fence request has settled
    bool fence_reached;       // machine stopped at the fence
};

// Execution boundary between host-side job/macro planning and machine motion execution.
// Every command flows one-way (host -> machine) using plain value types.
class MachineExec {
public:
    enum Fence : uint8_t { FENCE_LIFT, FENCE_LINE, FENCE_PASS, FENCE_MARK };
    static constexpr int HALT_MANUAL = 1;
    static constexpr int HALT_SCRIPT = 16;

    // Execution feedback (machine -> host)
    bool homes_on_boot() const;
    ExecProgress progress() const;
    bool take_error(uint32_t &source_mark);
    size_t status_fields(char *buf, size_t cap) const;
    size_t diagnose_fields(char *buf, size_t cap) const;
    void print_modal_state(StreamOutput *stream) const;
    void print_atc_state(StreamOutput *stream) const;

    // Synchronized machine-state parameter access (motion-dependent reads wait for prior motion)
    bool has_param(int n) const;
    ParamResult read_param(int n, float &v) const;
    bool write_param(int n, float v);
    bool has_named_param(const char *name) const;
    ParamResult read_named_param(const char *name, float &v) const;
    bool read_named_param_at(unsigned index, char *name, size_t name_cap, float &v) const;

    // Primitive command submission & jog (host -> machine)
    SubmitResult submit_cmd(const ExecCmd &cmd);
    SubmitResult submit_announce(const char *text, size_t len, uint32_t mark);
    bool try_immediate_mdi(const gcode::Words &words);
    bool submit_jog(const float delta[], uint8_t naxis, float scale, bool held = false,
                    uint32_t lease_ms = 0);
    void renew_jog(uint32_t lease_ms);
    void abort_jog();

    // Job playback state (host -> machine)
    void set_job_flags(uint8_t flags);

    // Motion & fence control (host -> machine)
    void hold(bool on);
    bool stop(bool stop_tools = false);
    void ask_drain();
    void halt(int reason, const char *msg);
    void ask_fence(Fence kind, uint32_t source_mark = 0);
    void end_run(bool job_ended);
};

extern MachineExec machine_exec;
