
#pragma once

class Block;
class StreamOutput;
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "event_groups.h"

#include "Gcode.h"
#include "ActuatorCoordinates.h"
#include "libs/JobFlags.h"

#include <atomic>
#include <stdint.h>

enum HALT_REASON {
  // No need to reset when triggered
  MANUAL              = 1,
  HOME_FAIL           = 2,
  PROBE_FAIL          = 3,
  CALIBRATE_FAIL      = 4,
  ATC_HOME_FAIL       = 5,
  ATC_TOOL_INVALID    = 6,
  ATC_NO_TOOL         = 7,
  ATC_HAS_TOOL        = 8,
  SPINDLE_OVERHEATED  = 9,
  SOFT_LIMIT          = 10,
  COVER_OPEN          = 11,
  PROBE_INVALID       = 12,
  E_STOP              = 13,
  NON_HOME            = 15,
  SCRIPT              = 16,
  // Need to reset when triggered
  HARD_LIMIT          = 21,
  MOTOR_ERROR_X       = 22,
  MOTOR_ERROR_Y       = 23,
  MOTOR_ERROR_Z       = 24,
  SPINDLE_STALL       = 25,
  SD_ERROR            = 26,
  // Need to switch off/on the power
  SPINDLE_ALARM       = 41
};

// a function taking this cannot be called from the main task: only MachineTask can construct it
class OnMachine
{
    friend class MachineTask;
    OnMachine() = default;
public:
    OnMachine(const OnMachine &) = default;
};

class MachineTask
{
public:
    void start();
    size_t stack_unused() const
    {
        if(handle == nullptr) return 0;
        return uxTaskGetStackHighWaterMark(handle) * sizeof(StackType_t);
    }

    using Job = void (*)(Gcode &gcode, OnMachine);

    bool on_task() const { return handle != nullptr && xTaskGetCurrentTaskHandle() == handle; }

    // asserts, because asking for it off this task is a programming error
    OnMachine proof() const;

    bool post(Job job, const Gcode &gcode);

    bool post_jog(const float delta[], uint8_t naxis, float scale, bool held= false,
                  uint32_t lease_ms= 0);
    bool is_jogging() const { return jog_moving; }
    void renew_jog(uint32_t lease_ms);
    void abort_jog();

    bool post_move(const float delta[], float rate_mm_s);


    // only this task may wait on a block
    bool post_stop();

    void ask_drain();   // idle() tells when it is done
    bool idle() const { return state == nullptr || (xEventGroupGetBits(state) & k_idle) != 0; }
    bool full() const { return free_slots != nullptr && uxQueueMessagesWaiting(free_slots) == 0; }
    bool work_pending() const { return full_slots != nullptr && uxQueueMessagesWaiting(full_slots) != 0; }

    uint32_t motion_mark() const;

    struct Where { uint32_t mark; bool in; };
    Where where() const;
    void begin_action(uint32_t mark);
    void end_action(uint32_t after_block);

    bool homed() const;
    void enforce_keepout();

    void drop_all();

    void halt(uint8_t reason, const char *msg = nullptr);
    bool is_halted() const { return (halt_bits.load(std::memory_order_acquire) & k_halt_active) != 0; }
    bool is_stopping() const { return stopping; }
    bool interrupted() const { return is_halted() || stopping; }
    void sleep_ms(uint32_t ms);
    bool tracing_motion() const { return tracing; }
    void trace_motion(bool on) { tracing= on; traced_motion= 255; }   // `motion on`: the ticker's state changes, on the console
    void trace();   // from the main loop, when tracing   // a halt or a stop is in: no wait goes on, nothing more is queued
    uint8_t halt_reason() const { return reason; }

    void dispatch_halt();

    void abort(uint8_t reason, const char *msg);

    void hold(bool on, bool stop_spindle = false);
    bool is_feed_hold() const { return feed_hold.load(std::memory_order_acquire); }
    bool is_feed_hold_enabled() const { return enable_feed_hold.load(std::memory_order_relaxed); }
    void set_feed_hold_enabled(bool on) { enable_feed_hold.store(on, std::memory_order_relaxed); }

    bool unlock(StreamOutput *stream);
    void clear_halt();

    // Execution-side view of job playback state, published by the host player.
    void set_job_flags(uint8_t flags) { job_flags = flags; }
    bool job_playing() const { return (job_flags & JOB_PLAYING) != 0; }
    bool job_running() const { return (job_flags & JOB_RUNNING) != 0; }
    bool job_takes_console() const { return job_flags_takes_console(job_flags); }
    bool job_waits_for_blocks() const { return (job_flags & JOB_WAIT) != 0; }

    uint8_t get_state() const;

private:
    // every wait on this task goes through here, so there is one place that sleeps
    void tick();
    void set_hold(bool on);
    bool spin_up_paused_spindle();
    void stop_motion();
    friend class Conveyor;   // waits for a block by running a pass of this task's loop


    bool take_slot(uint8_t &slot);
    void publish(uint8_t slot);

    bool wait_idle(EventBits_t ends = k_halted | k_held);

    static void run(void *);
    void loop();
    void serve_tickets();
    void free_slot(uint8_t slot);
    void finish_clear();
    volatile bool jog_leased{false};
    volatile bool jog_moving{false};
    volatile uint32_t jog_lease_ms{0};
    volatile TickType_t jog_renewed_at{0};
    volatile bool position_lost{false};
    volatile unsigned int acting{0}, ticketing{0};
    volatile uint32_t ticket_from{0};

    static const uint16_t k_stack_words = 704;
    static const UBaseType_t k_priority = 3;
    static const UBaseType_t k_notify_index = 1;
    static const uint32_t k_poll_ms = 10;   // the conveyor waits on the same notification
    static const uint32_t k_room_wait_ms = 10;   // short enough to keep feeding the watchdog
    static const uint32_t k_rest_ms = 40;   // yield to lower-priority tasks when busy this long
    static const uint32_t k_rest_ticks = 5;   // 4–5 ms slice for Main/Wifi to push and drain
    static const uint32_t k_rest_cushion_ms = 30;   // only while the step ring has >= low_ticks queued
    static const EventBits_t k_idle = 1 << 0;
    static const EventBits_t k_halted = 1 << 1;
    static const EventBits_t k_held = 1 << 2;
    static const uint8_t k_max_tickets = 4;

    struct Jog {
        float delta[k_max_actuators];
        float scale;
        uint8_t naxis;
    };
    Jog jog_running{};

    // the line is copied: the dispatcher's is gone by the time this runs. a jog carries a
    // delta instead, to keep out of the modal state a program is using
    struct Ticket {
        enum Kind : uint8_t { LINE, JOG, JOG_HELD, MOVE } kind;
        Job job;
        Gcode gcode;
        Jog move;
    };

    Ticket ring[k_max_tickets];
    QueueHandle_t free_slots{nullptr}, full_slots{nullptr};
    StaticQueue_t free_q, full_q;
    uint8_t free_store[k_max_tickets], full_store[k_max_tickets];

    static constexpr uint8_t k_halt_active  = 1 << 0;
    static constexpr uint8_t k_halt_pending = 1 << 1;

    volatile bool clearing{false};
    std::atomic<uint8_t> halt_bits{0};
    uint8_t reason{0};
    char msg[64]{};   // the longest reason is 59 characters
    std::atomic<bool> draining{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> feed_hold{false};
    std::atomic<bool> enable_feed_hold{true};
    volatile uint8_t job_flags{JOB_CONSOLE};
    enum SpindleHold : uint8_t { SPINDLE_RUN, SPINDLE_WANT_PAUSE, SPINDLE_PAUSED };
    volatile SpindleHold spindle_hold{SPINDLE_RUN};
    volatile bool tracing{false};
    uint8_t traced_motion{255};
    int traced_used{-1};
    bool traced_hold{false};
    uint32_t traced_at{0};
    TickType_t rested_at{0};

    EventGroupHandle_t state{nullptr};
    StaticEventGroup_t state_store;

    static StackType_t stack[k_stack_words];
    StaticTask_t task;
    TaskHandle_t handle{nullptr};
};

extern MachineTask machine_task;
