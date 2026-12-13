#include "MachineTask.h"
#include "us_ticker_api.h"
#include "libs/Profile.h"

Profile::Slot Profile::slots[Profile::k_max];
uint8_t Profile::used= 0;

#include "Conveyor.h"
#include "Robot.h"
#include "Endstops.h"
#include "modules/utils/mainbutton/MainButton.h"
#include "libs/StatusSummary.h"
#include "libs/MainWake.h"
#include "libs/StepTicker.h"
#include "libs/Watchdog.h"
#include "libs/Killable.h"
#include "StreamOutput.h"

#include <cstring>
#include "libs/Logging.h"
#include "libs/HostHooks.h"
#include "mri.h"
#include "modules/tools/spindle/SpindleControl.h"
#include "modules/tools/spindle/SpindlePublicAccess.h"

MachineTask machine_task;
// in AHB RAM beside the main loop's: main RAM is full
StackType_t MachineTask::stack[MachineTask::k_stack_words];

void MachineTask::start()
{
    free_slots= xQueueCreateStatic(k_max_tickets, sizeof(uint8_t), free_store, &free_q);
    full_slots= xQueueCreateStatic(k_max_tickets, sizeof(uint8_t), full_store, &full_q);
    state= xEventGroupCreateStatic(&state_store);
    xEventGroupSetBits(state, k_idle);

    for (uint8_t i = 0; i < k_max_tickets; ++i) xQueueSend(free_slots, &i, 0);

    handle= xTaskCreateStatic(run, "Machine", k_stack_words, this, tskIDLE_PRIORITY, stack, &task);
    THECONVEYOR.wake_on_block(handle);
    watchdog.watch(handle);
    vTaskPrioritySet(handle, k_priority);
}

OnMachine MachineTask::proof() const
{
    if(!on_task()) __debugbreak();
    return OnMachine{};
}

void MachineTask::run(void *self)
{
    ((MachineTask *)self)->loop();
}

bool MachineTask::post(Job job, const Gcode &gcode)
{
    uint8_t slot;
    if(!take_slot(slot)) return false;

    ring[slot].kind= Ticket::LINE;
    ring[slot].job= job;
    ring[slot].gcode= gcode;

    publish(slot);
    return true;
}

// blocks until a slot is free. the wait is bounded so the watchdog keeps being fed
bool MachineTask::take_slot(uint8_t &slot)
{
    if(xTaskGetCurrentTaskHandle() == handle) return false;

    while(!is_halted()) {
        if(xQueueReceive(free_slots, &slot, pdMS_TO_TICKS(k_room_wait_ms)) == pdTRUE) {
            watchdog.alive();
            return true;
        }
        watchdog.alive();
        // a command of the player's waits behind this line: the line parks instead, see
        // GcodeDispatch::place
        if(host_should_park())
            return false;
    }
    return false;
}

void MachineTask::publish(uint8_t slot)
{
    // together, or the machine task can look between the two and call the machine idle.
    // the scheduler, not the interrupts: both of these are FreeRTOS calls
    vTaskSuspendAll();
    xQueueSend(full_slots, &slot, 0);   // a slot this task owns always fits
    xEventGroupClearBits(state, k_idle);
    xTaskResumeAll();

    xTaskNotifyGiveIndexed(handle, k_notify_index);
}

uint32_t MachineTask::motion_mark() const
{
    return THECONVEYOR.queue_mark();
}

void MachineTask::begin_action(uint32_t mark)
{
    acting= mark;
}

void MachineTask::end_action(uint32_t after_block)
{
    if(acting != 0) {
        THECONVEYOR.executed_unless_overtaken(after_block, acting);
    }
    acting= 0;
}

MachineTask::Where MachineTask::where() const
{
    unsigned int a= acting;
    if(a != 0) {
        return {a, true};
    }

    unsigned int block= THECONVEYOR.block_playing();
    if(block != 0) {
        return {block, true};
    }

    unsigned int t= ticketing;
    if(t != 0 && THECONVEYOR.passed(ticket_from)) {
        return {t, true};
    }

    return {THECONVEYOR.last_executed(), false};
}

bool MachineTask::homed() const
{
    return THEROBOT.is_homed_all_axes();
}

void MachineTask::enforce_keepout()
{
    THEROBOT.restore_keepout();
}

void MachineTask::sleep_ms(uint32_t ms)
{
    while(ms > 0 && !interrupted()) {
        uint32_t slice = ms > 10 ? 10 : ms;
        vTaskDelay(pdMS_TO_TICKS(slice));
        ms -= slice;
        watchdog.alive();
    }
}

bool MachineTask::wait_idle(EventBits_t ends)
{
    while(true) {
        EventBits_t bits= xEventGroupGetBits(state);
        if(bits & k_idle) return true;
        if(bits & ends) return false;

        watchdog.alive();
        xEventGroupWaitBits(state, k_idle | ends, pdFALSE, pdFALSE,
                            pdMS_TO_TICKS(k_room_wait_ms));
    }
}

bool MachineTask::post_jog(const float delta[], uint8_t naxis, float scale, bool held,
                           uint32_t lease_ms)
{
    if(xTaskGetCurrentTaskHandle() == handle) return false;
    if(naxis > k_max_actuators || is_halted()) return false;

    if(job_running())
        return false;

    if(held && jog_leased) {
        // the same jog posted again while it runs continues it
        bool same= naxis == jog_running.naxis && scale == jog_running.scale;
        for (uint8_t i= 0; same && i < naxis; ++i) {
            same= delta[i] == jog_running.delta[i];
        }
        if(same) {
            jog_renewed_at= xTaskGetTickCount();
            jog_lease_ms= lease_ms;
            return true;
        }
        abort_jog();
    }

    uint8_t slot;
    if(xQueueReceive(free_slots, &slot, 0) != pdTRUE) return false;

    ring[slot].kind= held ? Ticket::JOG_HELD : Ticket::JOG;
    for (uint8_t i= 0; i < naxis; ++i) ring[slot].move.delta[i]= delta[i];
    ring[slot].move.naxis= naxis;
    ring[slot].move.scale= scale;

    if(held) {
        jog_running= ring[slot].move;
        jog_lease_ms= lease_ms;
        jog_renewed_at= xTaskGetTickCount();
        jog_leased= true;
    }
    publish(slot);
    return true;
}

void MachineTask::renew_jog(uint32_t lease_ms)
{
    if(!jog_leased) return;
    jog_lease_ms= lease_ms;
    jog_renewed_at= xTaskGetTickCount();
}

// the operator let go, or the client went quiet: brake, and tick() drops the rest of the move
void MachineTask::abort_jog()
{
    if(!jog_leased && !jog_moving)
        return;

    jog_leased= false;
    if(jog_moving)
        step_ticker.stop_jog();
}

bool MachineTask::post_move(const float delta[], float rate_mm_s)
{
    if(!job_takes_console())
        return false;

    uint8_t slot;
    if(!take_slot(slot)) return false;

    ring[slot].kind= Ticket::MOVE;
    for (uint8_t i = 0; i < k_max_actuators; ++i) ring[slot].move.delta[i]= i < 3 ? delta[i] : 0;
    ring[slot].move.naxis= 3;
    ring[slot].move.scale= rate_mm_s;

    publish(slot);
    ask_drain();
    return wait_idle();
}

// true when the machine came to a stop, whatever brought it there
bool MachineTask::post_stop()
{
    vTaskSuspendAll();
    xEventGroupClearBits(state, k_idle);
    stopping= true;
    xTaskResumeAll();

    xTaskNotifyGiveIndexed(handle, k_notify_index);
    return wait_idle(k_halted);
}

void MachineTask::ask_drain()
{
    vTaskSuspendAll();
    xEventGroupClearBits(state, k_idle);
    draining= true;
    xTaskResumeAll();

    xTaskNotifyGiveIndexed(handle, k_notify_index);
}

void MachineTask::drop_all()
{
    uint8_t slot;
    while(xQueueReceive(full_slots, &slot, 0) == pdTRUE) free_slot(slot);
}

void MachineTask::serve_tickets()
{
    uint8_t slot;
    while(xQueueReceive(full_slots, &slot, 0) == pdTRUE) {
        // a job that returns into a pending stop must not be followed by the next one: the loop
        // that runs the stop comes after this
        if(interrupted()) {
            free_slot(slot);
            drop_all();
            return;
        }

        xEventGroupClearBits(state, k_idle);

        Ticket &t= ring[slot];

        if(t.kind == Ticket::JOG_HELD) {
            // the jog this takes over from is braking, and its flush would take a block queued now
            THECONVEYOR.wait_for_idle();
            jog_moving= jog_leased;
            float delta[k_max_actuators];
            if(jog_leased && (!THEROBOT.jog_travel(t.move.delta, t.move.naxis, delta) ||
                              !THEROBOT.jog_move(delta, t.move.naxis, t.move.scale))) {
                jog_leased= jog_moving= false;
            }
        } else if(t.kind == Ticket::JOG) {
            jog_moving= true;
            if(!THEROBOT.jog_move(t.move.delta, t.move.naxis, t.move.scale) && THECONVEYOR.is_idle())
                jog_moving= false;
        } else if(t.kind == Ticket::MOVE) {
            THEROBOT.delta_move_sync(t.move.delta, t.move.scale, t.move.naxis);
        } else {
            ticket_from= THECONVEYOR.queue_mark();
            ticketing= t.gcode.mark;
            t.job(t.gcode, OnMachine{});
            if(ticketing != 0 && !THEROBOT.smoothing_pending()) {
                THECONVEYOR.executed_unless_overtaken(THECONVEYOR.queue_mark(), ticketing);
            }
            ticketing= 0;
        }

        free_slot(slot);
    }
}

// the queue pre-load runs off a clock, so the wait has to come back even when nothing wakes it
// what the step ticker is doing, whenever it changes: the numbers a hold is made of. Read here,
// printed from the main loop: a print from the machine task stalls the planner on the console
void MachineTask::trace()
{
    if(!tracing) return;
    static const char *names[]= {"IDLE", "MOVING", "BRAKING", "HELD"};
    int used= 0;
    THECONVEYOR.each_slot([&](Conveyor::Planned p) { if(!p.free) used++; });
    uint8_t m= step_ticker.motion();
    bool hold= is_feed_hold();
    if(m == traced_motion && used == traced_used && hold == traced_hold) return;
    traced_motion= m; traced_used= used; traced_hold= hold;
    uint32_t now= us_ticker_read();
    uint32_t ms= (now - traced_at) / 1000;
    traced_at= now;

    const Block *b= step_ticker.get_current_block();
    if(m == StepTicker::IDLE || b == nullptr) {
        printk("[motion] +%lums %s feed_hold=%d paused=%d slots=%d\n", (unsigned long)ms, names[m], hold, step_ticker.paused(), used);
        return;
    }
    float cap= step_ticker.path_rate(); // steps/s, longest axis
    printk("[motion] +%lums %s feed_hold=%d paused=%d resumable=%d slots=%d cap=%.0f | %.3fmm feed=%.2f junction=%.2f\n",
           (unsigned long)ms, names[m], hold, step_ticker.paused(), step_ticker.resumable(), used, cap,
           b->millimeters, b->nominal_speed, b->max_entry_speed);
}

void MachineTask::tick()
{
    if(!on_task()) __debugbreak();
    watchdog.alive();

    if(jog_leased && jog_lease_ms != 0 &&
       (xTaskGetTickCount() - jog_renewed_at) >= pdMS_TO_TICKS(jog_lease_ms)) {
        abort_jog();
    }

    if(THECONVEYOR.is_idle())
        jog_leased= jog_moving= false;

    // here, not in the loop: a wait for the queue runs the tick itself and cannot end before this
    StepTicker::Motion m= step_ticker.motion();
    if(m == StepTicker::HELD && !step_ticker.resumable()) {
        spindle_hold= SPINDLE_RUN;
        THECONVEYOR.flush_queue();
        step_ticker.release(false);
    } else if(m == StepTicker::HELD || m == StepTicker::IDLE) {
        if(is_feed_hold() && spindle_hold == SPINDLE_WANT_PAUSE) {
            spindle_hold= (spindle_control != nullptr && spindle_control->pause())
                          ? SPINDLE_PAUSED : SPINDLE_RUN;
        } else if(!is_feed_hold()) {
            if(spindle_hold == SPINDLE_PAUSED && !spin_up_paused_spindle())
                return;
            if(m == StepTicker::HELD) {
                THECONVEYOR.resume_held();
                step_ticker.release(true);
            }
        }
    }

    THECONVEYOR.service();
    TickType_t now= xTaskGetTickCount();
    if(THECONVEYOR.is_idle()) {
        rested_at= now;
    } else if(!is_halted() && !stopping && !clearing && !draining && !THECONVEYOR.flushing() &&
              step_ticker.motion() == StepTicker::MOVING && !is_feed_hold() &&
              now - rested_at >= pdMS_TO_TICKS(k_rest_ms) &&
              step_ticker.steps().ticks_queued() >= (uint32_t)(step_ticker.rate() * (k_rest_cushion_ms / 1000.0F))) {
        vTaskDelay(k_rest_ticks);
        rested_at= xTaskGetTickCount();
        return;
    }
    ulTaskNotifyTakeIndexed(k_notify_index, pdTRUE, pdMS_TO_TICKS(k_poll_ms));
    TickType_t after= xTaskGetTickCount();
    if(after - now >= k_rest_ticks)
        rested_at= after;
}

// from interrupts too, so it only sets flags and cuts power: no queue, no waiting
void MachineTask::halt(uint8_t why, const char *what)
{
    if(!is_halted() || (mainbutton.is_sleeping() && reason == MANUAL && why != MANUAL)) {
        if(why != MANUAL) mainbutton.set_sleeping(false);
        reason= why;
        strncpy(msg, what != nullptr ? what : "halted", sizeof(msg) - 1);
        msg[sizeof(msg) - 1]= '\0';
        // a halt mid-move cuts the drivers at speed; a limit, e-stop or driver fault means the position is unknown
        StepTicker::Motion m= step_ticker.motion();
        bool fault= why == HARD_LIMIT || why == E_STOP || (why >= MOTOR_ERROR_X && why <= MOTOR_ERROR_Z);
        position_lost= fault || m == StepTicker::MOVING || m == StepTicker::BRAKING;
    }
    halt_bits.fetch_or(k_halt_active, std::memory_order_release);
    jog_leased= jog_moving= false;
    spindle_hold= SPINDLE_RUN;
    Killable::kill_all();
    halt_bits.fetch_or(k_halt_active | k_halt_pending, std::memory_order_release);
}

void MachineTask::dispatch_halt()
{
    bool report= (halt_bits.fetch_and(uint8_t(~k_halt_pending), std::memory_order_acq_rel) & k_halt_pending) != 0;

    if(!report) return;

    printk("ALARM: %s\n", msg);
    Killable::cleanup_all();
    if(position_lost) {
        endstops.unhome_all();
        printk("position lost: $H before an absolute move; G53 and G91 moves stay allowed\n");
    }
}

// not a ticket: a stop must work from any task, and with the ring full
void MachineTask::abort(uint8_t why, const char *what)
{
    halt(why, what);
}

void MachineTask::hold(bool on, bool stop_spindle)
{
    if(!is_feed_hold_enabled()) return;
    if(on && stop_spindle && spindle_hold == SPINDLE_RUN) spindle_hold= SPINDLE_WANT_PAUSE;
    if(!on && spindle_hold == SPINDLE_WANT_PAUSE) spindle_hold= SPINDLE_RUN;
    if(is_feed_hold() == on) return;
    set_hold(on);
}

bool MachineTask::spin_up_paused_spindle()
{
    spindle_hold= SPINDLE_RUN;
    if(spindle_control == nullptr) return true;
    spindle_control->resume();
    TickType_t start= xTaskGetTickCount();
    while(xTaskGetTickCount() - start < pdMS_TO_TICKS(4000)) {
        watchdog.alive();
        if(is_halted() || stopping || is_feed_hold())
            return false;
        spindle_status ss{};
        spindle_control->get_status(&ss);
        if(ss.target_rpm <= 0.0F || ss.current_rpm >= ss.target_rpm * 0.85F)
            return true;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if(!is_halted() && !stopping && !is_feed_hold())
        halt(SPINDLE_STALL, "spindle spin-up timeout");
    return false;
}

void MachineTask::stop_motion()
{
    step_ticker.stop();
    while(!is_halted() && (step_ticker.motion() == StepTicker::MOVING ||
                      step_ticker.motion() == StepTicker::BRAKING)) {
        tick();
    }
    if(is_halted()) return;

    THECONVEYOR.flush_queue();
    THEROBOT.reset_feed_mode();
    step_ticker.release(false);
    while(!is_halted() && THECONVEYOR.flushing()) tick();
    spindle_hold= SPINDLE_RUN;
    if(is_feed_hold())
        set_hold(false);
}

void MachineTask::set_hold(bool on)
{
    feed_hold.store(on, std::memory_order_release);
    step_ticker.hold(on);
    if(tracing) {
        uint32_t now= us_ticker_read();
        printk("[hold] +%lums %s\n", (unsigned long)((now - traced_at) / 1000), on ? "on" : "off");
        traced_at= now;
    }
}

bool MachineTask::unlock(StreamOutput *stream)
{
    if(!is_halted()) return false;
    clear_halt();

    // the caller goes on to home or move, so the machine is clear by the time this returns
    wait_idle();

    stream->printf("[Caution: Unlocked]\n");
    stream->printf("WARNING: After HALT you should HOME as position may currently be unknown\n");
    return true;
}

void MachineTask::clear_halt()
{
    mainbutton.set_sleeping(false);
    feed_hold.store(false, std::memory_order_release);
    step_ticker.hold(false);   // a hold from before the halt would keep the ticker from fetching
    step_ticker.clear_limit(); // re-arm direction-aware limit checks after explicit unlock
    Killable::restore_all();

    vTaskSuspendAll();
    xEventGroupClearBits(state, k_idle);
    clearing= true;
    xTaskResumeAll();

    xTaskNotifyGiveIndexed(handle, k_notify_index);
}

void MachineTask::finish_clear()
{
    clearing= false;
    draining.store(false, std::memory_order_relaxed);
    stopping.store(false, std::memory_order_relaxed);

    drop_all();
    THECONVEYOR.flush_queue();
    THEROBOT.reset_feed_mode();

    while(THECONVEYOR.flushing()) tick();

    THEROBOT.restore_keepout();

    // last: a line accepted before this would plan from the old position
    uint8_t expected= k_halt_active;
    if(halt_bits.compare_exchange_strong(expected, 0, std::memory_order_acq_rel))
        xEventGroupClearBits(state, k_halted);
}

void MachineTask::free_slot(uint8_t slot)
{
    xQueueSend(free_slots, &slot, 0);
    notify_host();
    wake_main();
}

void MachineTask::loop()
{
    while(true) {
        // halt() runs in interrupts and cannot touch an event group, so the bit follows here
        if(is_halted() && !(xEventGroupGetBits(state) & k_halted)) {
            xEventGroupSetBits(state, k_halted);
            notify_host();
            wake_main();
        }

        dispatch_halt();
        if(clearing) finish_clear();

        // a drain has to run here to set running false, which sends the lookahead to the ticker
        bool drain= draining.exchange(false, std::memory_order_acq_rel);
        bool stop= stopping.exchange(false, std::memory_order_acq_rel);

        // jobs posted ahead of the stop would run after it: they go the way they do on a halt
        if(stop) {
            drop_all();
            stop_motion();
        }
        else if(drain) THECONVEYOR.wait_for_idle();

        if(!THECONVEYOR.flushing())
            serve_tickets();

        vTaskSuspendAll();
        EventBits_t was= xEventGroupGetBits(state);
        bool quiet= !draining && !stopping && !clearing
                 && uxQueueMessagesWaiting(full_slots) == 0 && THECONVEYOR.is_idle();
        if(quiet) xEventGroupSetBits(state, k_idle);
        if(is_feed_hold()) xEventGroupSetBits(state, k_held);
        else xEventGroupClearBits(state, k_held);
        bool changed= (xEventGroupGetBits(state) ^ was) & (k_idle | k_held);
        xTaskResumeAll();
        if(changed || tracing || job_waits_for_blocks()) {
            notify_host();
            wake_main();
        }

        tick();
    }
}

// current machine/hardware state (host job state is merged via StatusSummary)
uint8_t MachineTask::get_state() const
{
    if (mainbutton.is_sleeping() && (!is_halted() || halt_reason() == MANUAL)) {
        return SLEEP;
    } else if (is_halted()) {
        return ALARM;
    } else if (endstops.is_homing()) {
        return HOME;
    } else if (is_feed_hold()) {
        return HOLD;
    } else if (is_jogging()) {
        return JOG;
    } else if (THECONVEYOR.is_idle()) {
        return IDLE;
    } else {
        return RUN;
    }
}
