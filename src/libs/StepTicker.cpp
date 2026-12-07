/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/


#include "StepTicker.h"

#include "libs/nuts_bolts.h"
#include "libs/Module.h"
#include "libs/Kernel.h"
#include "StepperMotor.h"
#include "Logging.h"
#include "Block.h"
#include "Conveyor.h"
#include "StepCompress.h"
#include "DeferredWake.h"

#include "system_LPC17xx.h" // mbed.h lib
#include <math.h>
#include <mri.h>
#include <stdlib.h>
#include "modules/robot/MachineTask.h"

#ifdef STEPTICKER_DEBUG_PIN
// debug pins, only used if defined in src/makefile
#include "gpio.h"
GPIO stepticker_debug_pin(STEPTICKER_DEBUG_PIN);
#define SET_STEPTICKER_DEBUG_PIN(n) {if(n) stepticker_debug_pin.set(); else stepticker_debug_pin.clear(); }
#else
#define SET_STEPTICKER_DEBUG_PIN(n)
#endif

StepTicker *StepTicker::instance;

static StepStream step_stream;

static const uint32_t k_min_lead= 32;
static const uint32_t k_min_split_ticks= 500;   // 20 us at 25 MHz: coalesce above 50 kHz path rate
static const uint32_t k_armed= 0xFFFFFFFFU;     // sentinel: run_tick() already armed MR0

StepTicker::StepTicker() : stream(step_stream)
{
    timer_hz= SystemCoreClock / 4.0F;
    inv_timer_hz2= 1.0F / (timer_hz * timer_hz);
    poll_ticks= (int32_t)(timer_hz / 10000.0F);
    dir_lead_ticks= (uint32_t)(timer_hz * 5e-6F);
    low_ticks= (uint32_t)(timer_hz * 0.03F);
}

void StepTicker::init()
{
    instance = this;
    // Configure the timer
    LPC_TIM0->MR0 = 10000000;       // Initial dummy value for Match Register
    LPC_TIM0->MCR = 1;              // interrupt on MR0; the count runs on, MR0 is moved ahead of it
    LPC_TIM0->TCR = 0;              // Disable interrupt

    LPC_SC->PCONP |= (1 << 2);      // Power Ticker ON
    LPC_TIM1->MR0 = 1000000;
    LPC_TIM1->MCR = 5;              // match on Mr0, stop on match
    LPC_TIM1->TCR = 0;              // Disable interrupt

    // Default start values
    this->set_frequency(100000);
    this->set_unstep_time(100);

    this->unstep = 0;
    this->num_motors = 0;

    this->state_ = IDLE;
    this->current_block = nullptr;

    #ifdef STEPTICKER_DEBUG_PIN
    // setup debug pin if defined
    stepticker_debug_pin.output();
    stepticker_debug_pin= 0;
    #endif
}

//called when everything is setup and interrupts can start
#if defined(__arm__)
// core cycle counter
#define DWT_CTRL   (*(volatile uint32_t *)0xE0001000)
#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004)

struct IsrClock {
    StepTicker &t; uint32_t start; bool on;
    explicit IsrClock(StepTicker &ticker) : t(ticker), start(0), on(ticker.counting())
    {
        if(on) start= DWT_CYCCNT;
    }
    ~IsrClock()
    {
        if(!on) return;
        t.isr_cycles += DWT_CYCCNT - start;
        t.isr_ticks++;
    }
};
#endif

void StepTicker::start()
{
#if defined(__arm__)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA;   // the cycle counter for the interrupt
    DWT_CYCCNT= 0;
    DWT_CTRL |= 1;                                // CYCCNTENA
#endif
    NVIC_SetVector(TIMER0_IRQn, (uintptr_t)&_TIMER0_isr);
    NVIC_SetVector(TIMER1_IRQn, (uintptr_t)&_TIMER1_isr);

    NVIC_EnableIRQ(TIMER0_IRQn);     // Enable interrupt handler
    NVIC_EnableIRQ(TIMER1_IRQn);     // Enable interrupt handler
    current_tick= 0;

    // one port write steps every motor due in a tick, so the pins have to share a port
    step_port= nullptr;
    for (uint8_t m = 0; m < num_motors; m++) {
        step_bit[m]= motor[m]->step_bit();
        if(step_bit[m] == 0) continue;
        if(step_port == nullptr) {
            step_port= motor[m]->step_port();
            step_inv= motor[m]->step_inverting();
        } else if(motor[m]->step_port() != step_port || motor[m]->step_inverting() != step_inv) {
            printk("FATAL: step pins must share one port and polarity, motor %d will not step\n", m);
            step_bit[m]= 0;
        }
    }
    step_out= &step_sink;
    if(step_port != nullptr)
        step_out= step_inv ? &step_port->FIOCLR : &step_port->FIOSET;
}

void StepTicker::arm_at(uint32_t target)
{
    uint32_t next= target;
    if((int32_t)(next - LPC_TIM0->TC) < (int32_t)k_min_lead) next= LPC_TIM0->TC + k_min_lead;
    LPC_TIM0->MR0= next;
    // MR0 matches TC on equality: a write that lands at or behind the count fires after the 32-bit wrap
    while((int32_t)(LPC_TIM0->TC - LPC_TIM0->MR0) >= 0 && !(LPC_TIM0->IR & 1)) {
        LPC_TIM0->MR0= LPC_TIM0->TC + k_min_lead;
    }
}

void StepTicker::arm(uint32_t ticks)
{
    arm_at(LPC_TIM0->MR0 + ticks);
}

// Set the base stepping frequency
void StepTicker::set_frequency( float frequency )
{
    this->frequency = frequency;
    StepCompress::configure(this->timer_hz, 0.002F);   // an entry may stray 0.2% of its interval
    this->period = floorf(timer_hz / frequency);
    LPC_TIM0->MR0 = this->period;
    LPC_TIM0->TCR = 3;  // Reset
    LPC_TIM0->TCR = 1;  // start
}

// Set the reset delay, must be called after set_frequency
void StepTicker::set_unstep_time( float microseconds )
{
    uint32_t delay = floorf(timer_hz * (microseconds / 1000000.0F));
    LPC_TIM1->MR0 = delay;
    uint32_t gap = delay + (uint32_t)(timer_hz * 2e-6F);
    min_gap_ticks = gap > 75 ? gap : 75;

    // TODO check that the unstep time is less than the step period, if not slow down step ticker
}

// Reset step pins on any motor that was stepped
void StepTicker::unstep_tick()
{
    uint32_t bits = this->unstep;
    this->unstep = 0;
    if(step_inv) step_port->FIOSET= bits; else step_port->FIOCLR= bits;
}

// The actual interrupt handler where we do all the work
void StepTicker::_TIMER0_isr(void)
{
    if(!(LPC_TIM0->IR & 1)) return;
    // Reset interrupt register (write-1-to-clear)
    LPC_TIM0->IR = 1 << 0;
    instance->step_tick();
}

void StepTicker::_TIMER1_isr(void)
{
    if(!(LPC_TIM1->IR & 1)) return;
    LPC_TIM1->IR = 1 << 0;
    instance->unstep_tick();
}

// slightly lower priority than TIMER0, the whole end of block/start of block is done here allowing the timer to continue ticking
void StepTicker::handle_finish (void)
{
    // all moves finished signal block is finished
    if(finished_fnc) finished_fnc();
}

// step clock
void StepTicker::set_limits(const Limit *l, uint8_t count, uint16_t hyst)
{
    for (uint8_t i = 0; i < count; i++) limits[i]= l[i];
    limit_hysteresis= hyst;
    n_limits= count;
    limit_seen= false;
    limit_tripped= false;
}

// stops dead rather than ramping: the travel left past the switch is unknown
// the distance into a switch adds up from its first edge for as long as it stays pressed, so
// creeping into it block by block trips like one move would
StepTicker::Motion StepTicker::check_limits()
{
    if(limit_seen && !limits[limit_idx].pin.get()) limit_seen= false;

    uint8_t closing= n_limits;
    for (uint8_t i = 0; i < n_limits; i++) {
        const Limit &l= limits[i];
        if(!motor[l.motor]->is_moving() || !l.pin.get()) continue;
        if(l.at_end && motor[l.motor]->which_direction() == l.at_max) continue;
        closing= i;
        break;
    }
    if(closing == n_limits) return state_;

    if(!limit_seen || closing != limit_idx) {
        limit_seen= true;
        limit_idx= closing;
        int32_t now[k_max_actuators];
        for (uint8_t m = 0; m < num_motors; m++) now[m]= motor[m]->get_current_step();
        latch_.take(now, num_motors);
    }
    const Limit &l= limits[limit_idx];
    int32_t into= motor[l.motor]->get_current_step() - latch_.steps[l.motor];
    if(!l.at_end) {
        into= abs(into);
    } else if(!l.at_max) {
        into= -into;
    }

    if(into < limit_hysteresis)
        return state_;

    latch_.trigger();
    limit_tripped= true;
    machine_task.halt(HARD_LIMIT, "hard limit");
    return state_;
}

void StepTicker::brake(bool may_resume, float scale)
{
#if defined(__arm__)
    uint32_t primask;
    asm volatile("mrs %0, primask\ncpsid i" : "=r"(primask) :: "memory");
#endif
    if(state_ == BRAKING || state_ == HELD) {
        if(!may_resume) resumable_= false;
        if(scale > brake_scale) brake_scale= scale;
#if defined(__arm__)
        if(!primask) asm volatile("cpsie i" ::: "memory");
#endif
        return;
    }
    if(state_ != MOVING) {
#if defined(__arm__)
        if(!primask) asm volatile("cpsie i" ::: "memory");
#endif
        return;
    }

    resumable_= may_resume;
    brake_scale= scale;
    braking_written= false;
    state_= BRAKING;
#if defined(__arm__)
    if(!primask) asm volatile("cpsie i" ::: "memory");
#endif
    defer_wake();
}

static float path_per_mm(const Block *b)
{
    return b->millimeters > 0.0F ? (float)b->steps_event_count() / b->millimeters : 0.0F;
}

void StepTicker::start_brake()
{
    if(last_interval == 0 || path_decel <= 0 || current_block == nullptr) {
        return;
    }
    braking_written= true;

    float v= timer_hz / (float)last_interval;
    brake_v2= v * v;
    brake_c= (float)last_interval;   // what the Newton step refines from
    brake_dv2= 2.0F * (float)path_decel;
    brake_per_mm= path_per_mm(current_block);
    // the brake is the profile's leg to rest: its deceleration follows 16 t^2 (1 - t)^2 of the
    // peak over its time T = v / mean, so it starts and ends without a jerk step
    // a stream already slowing keeps that deceleration as the floor, or the hold would let go first;
    // a non-resumable stop (jog release) brakes immediately at peak without the S-curve lead-in
    float peak= (float)path_decel * brake_scale;
    float d0= !resumable_ ? peak
            : brake_v2 * (float)stream.slope() / ((float)(1 << StepStream::k_add_shift) * brake_c);
    if(d0 < 0.0F) d0= 0.0F;
    if(d0 > peak) d0= peak;
    brake_d0= 2.0F * d0;
    float T= v / (d0 + (peak - d0) / StepCompress::k_peak_over_mean) * timer_hz;
    brake_t= 0.0F;
    brake_inv_T= T > 1.0F ? 1.0F / T : 1.0F;
}

// a brake that runs into the next block keeps its physical deceleration: the speed and the
// interval are in path steps, and the next block's path step may be another length
void StepTicker::rescale_brake()
{
    float k= path_per_mm(current_block);
    if(k > 0.0F && brake_per_mm > 0.0F) {
        float r= k / brake_per_mm;
        brake_v2*= r * r;
        brake_c/= r;
        brake_d0*= r;
        brake_per_mm= k;
    }
    brake_dv2= 2.0F * (float)path_decel;
}

void StepTicker::hold(bool on)
{
    paused_= on;
    if(on) {
        brake(true, 1.0F);
    }else{
        defer_wake();
    }
}

void StepTicker::stop_jog()
{
    brake(false, jog_limit);
}

// the closed-loop steppers hold the last step: a watch hit needs no brake, and a search is not resumed
void StepTicker::stand()
{
    if(state_ != MOVING && state_ != BRAKING) return;
    for (uint8_t m = 0; m < num_motors; m++) motor[m]->stop_moving();
    sub_idx= sub_count= 0;
    origin_valid= false;
    resumable_= false;
    current_tick= 0;
    state_= HELD;
    defer_wake();
}


uint32_t StepTicker::held_path() const
{
    return state_ == HELD && current_block != nullptr ? player.made : 0;
}

void StepTicker::release(bool resume)
{
    if(!resume)
        held_block= nullptr;
    if(state_ != HELD) {
        return;
    }

    resumable_= true;
    braking_written= false;

    held_block= resume ? current_block : nullptr;
    current_block= nullptr;
    sub_idx= sub_count= 0;
    origin_valid= false;
    if(!resume) {
        player.reset();
    }

    state_= IDLE;
}

StepTicker::Motion StepTicker::check_watch()
{
    bool asserted= watch->inputs.any();
    if(asserted && !watch->seen) watch->witnessed= watch->witness.any();

    int32_t now[k_max_actuators];
    for (uint8_t m = 0; m < num_motors; m++) now[m]= motor[m]->get_current_step();
    if(!watch->sample(asserted, now, num_motors, latch_)) return state_;

    if(!watch->observe) stand();
    return state_;
}

void StepTicker::step_tick (void)
{
    // the step worked out at the last tick goes out first, on one path without branches: the
    // store happens with no step due too, writing no pins
    uint32_t fire= due;
    due= 0;
    uint32_t closed= (gate_port->FIOPIN ^ gate_idle) & gate_pins;
    fire&= ~(uint32_t)((int32_t)(closed | (0U - closed)) >> 31);
    if(closed != 0) {
        sub_idx= sub_count= 0;
    }
    *step_out= fire;
    if(fire != 0) {
        LPC_TIM1->TCR = 3;
        unstep|= fire;
        LPC_TIM1->TCR = 1;
        send(fire);
    }

#if defined(__arm__)
    IsrClock clock(*this);
#endif

    if(sub_idx < sub_count && !machine_task.is_halted()) {
        const SubEvent &e= sub[sub_idx++];
        due= e.fire;
        due_last= e.last;
        arm_at(e.at);
        return;
    }

    uint32_t next= run_tick();
    if(next != k_armed) {
        origin_valid= false;
        arm(next != 0 ? next : period);
    }
}

// returns the ticks until the next step, or 0 to come back at the polling interval
inline uint32_t StepTicker::run_tick (void)
{
    //SET_STEPTICKER_DEBUG_PIN(state_ != IDLE ? 1 : 0);

    // a halt clears the ticker from any state; the unlock's flush still needs the queue dropped here
    if(machine_task.is_halted()) {
        stream.clear();
        current_block= nullptr;
        held_block= nullptr;
        player.reset();
        sub_idx= sub_count= 0;
        origin_valid= false;
        current_tick= 0;
        state_= IDLE;
        THECONVEYOR.drop_queue();
        return 0;
    }

    Motion motion= state_;

    // BRAKING with nothing left to play is already a stand: report it as HELD
    if(motion == BRAKING && current_block == nullptr && stream.empty()) {
        motion= HELD;
        state_= HELD;
        defer_wake();
    }

    // local copy of state_
    motion= state_;
    if(motion == IDLE || motion == HELD) THECONVEYOR.drop_queue();
    if(motion == HELD) return 0;

    if(motion == BRAKING && !braking_written) {
        start_brake();
    }

    if(stream.at_mark()) {
        if(paused_ && motion == IDLE) return 0;
        // let TIMER1 finish the outgoing block's final step pulse only if DIR will flip
        if(unstep != 0) {
            const Block *next= THECONVEYOR.peek_block(stream.mark());
            if(next != nullptr && next != held_block) {
                for (uint8_t m = 0; m < num_motors; m++) {
                    if(next->steps[m] != 0 && motor[m]->which_direction() != ((next->direction_bits >> m) & 1)) {
                        dir_lead+= dir_lead_ticks;
                        return dir_lead_ticks;
                    }
                }
            }
        }
        if(current_block != nullptr) THECONVEYOR.block_finished();
        current_block= THECONVEYOR.take_block(stream.mark());
        path_decel= stream.mark_decel();
        stream.take_mark();
        if(!start_next_block()) return 0;

        if(motion == BRAKING && braking_written) rescale_brake();
        if(motion != BRAKING) {
            motion= MOVING;
            state_= MOVING;
        }

        if(dir_lead != 0) return dir_lead_ticks;
    }

    // the final step staged on the last tick has just been pulsed and counted
    if(current_block != nullptr && played_out()) {
        end_block(motion);
        return 0;
    }

    if(motion == IDLE) {
        if(current_block == nullptr) return 0;
        motion= MOVING;
        state_= MOVING;
    }

    // the step is worked out first and the time to the next one afterwards; while braking the
    // next interval decides whether this step happens at all
    if(!(motion == BRAKING && braking_written) && stream.ready()) {
        if(!poll(last_interval, motion)) {
            return 0;
        }
        uint32_t ticks= stream.take();
        if(dir_lead != 0) {
            if(ticks > dir_lead + 1)
                ticks-= dir_lead;
            dir_lead= 0;
        }
        last_interval= ticks;
        return schedule_step(ticks, motion);
    }

    // 0 is the stream saying it has nothing: a real interval is never 0, take() floors it at
    // 1. The mark case was handled above, so this is the ring having run dry.
    uint32_t ticks= stream.take();

    if(ticks == 0) {
        if(current_block != nullptr && played_out()) end_block(motion);
        if(!ring_low) {
            defer_wake();
            ring_low= true;
        }
        if(watch != nullptr && !watch->hit) {
            check_watch();
        }
        if(n_limits != 0 && !limit_tripped) {
            check_limits();
        }
        return 0;
    }

    if(dir_lead != 0) {
        if(ticks > dir_lead + 1) ticks-= dir_lead;
        dir_lead= 0;
    }

    // A brake takes its step from the stream as usual, so the path and the blocks keep their
    // bookkeeping; only the interval is its own. v^2 reaching zero is the stand.
    if(motion == BRAKING && braking_written) {
        brake_t+= brake_c;
        float tau= brake_t * brake_inv_T;
        float w= tau * (1.0F - tau);
        brake_v2-= brake_d0 + (brake_dv2 * brake_scale - brake_d0) * 16.0F * w * w;
        if(brake_v2 <= 0.0F || tau >= 1.0F) {
            for (uint8_t m = 0; m < num_motors; m++) motor[m]->stop_moving();
            sub_idx= sub_count= 0;
            current_tick= 0;
            state_= HELD;
            defer_wake();
            return 0;
        }
        brake_c*= (3.0F - brake_v2 * brake_c * brake_c * inv_timer_hz2) * 0.5F;
        ticks= (uint32_t)brake_c;
        if(ticks < 1) ticks= 1;
    }
    last_interval= ticks;
    if(!poll(ticks, motion)) {
        return 0;
    }
    return schedule_step(ticks, motion);
}

// TIMER1 takes the pins down again after the pulse
inline void StepTicker::send(uint32_t fire)
{
    for (uint8_t m = 0; m < num_motors; m++) {
        if(!(fire & step_bit[m]))
            continue;

        motor[m]->count_step();
        if(due_last & step_bit[m])
            motor[m]->stop_moving();
    }
}

void StepTicker::end_block(Motion motion)
{
    for (uint8_t m = 0; m < num_motors; m++) motor[m]->stop_moving();
    sub_idx= sub_count= 0;
    current_tick= 0;
    if(current_block != nullptr) THECONVEYOR.block_finished();
    current_block= nullptr;
    player.reset();
    state_= motion == BRAKING ? HELD : IDLE;
    defer_wake();
}

// polled before the pulse, so a switch seen now stops the axis without this step; false: stopped
inline bool StepTicker::poll(uint32_t ticks, Motion &motion)
{
    poll_left-= (int32_t)ticks;
    if(poll_left <= 0) {
        poll_left= poll_ticks;
        if(watch != nullptr && !watch->hit) {
            motion= check_watch();
        }
        if(n_limits != 0 && !limit_tripped) {
            motion= check_limits();
        }
        if(state_ == HELD || limit_tripped) {
            sub_idx= sub_count= 0;
            return false;
        }
    }
    return true;
}

// Stage the path step's motor pulses at their exact sub-interval crossing times within
// [step_origin, step_origin + ticks], coalescing pulses closer than min_gap_ticks.
inline uint32_t StepTicker::schedule_step(uint32_t ticks, Motion motion)
{
    current_tick++;

    // woken by the time left in the ring, not by its entries: a plateau is a few long entries,
    // written only its margin ahead
    bool low= stream.ticks_queued() < low_ticks;
    if(low && !ring_low) {
        defer_wake();
    }
    ring_low= low;

    if(!origin_valid) {
        step_origin= LPC_TIM0->MR0;
        last_armed_at= step_origin;
        origin_valid= true;
    }

    const bool split= motion != BRAKING && ticks >= k_min_split_ticks;
    uint32_t arm_target= step_origin + ticks;
    bool have_events= false;

    if(player.tick()) {
        struct Cand { uint32_t dt, fire, last; };
        Cand cands[k_max_actuators];
        uint8_t n= 0;
        for (uint8_t m = 0; m < num_motors; m++) {
            uint32_t u16= 0;
            if(!player.motor(m, u16))
                continue;
            uint32_t dt= split
                ? (uint32_t)(((uint64_t)ticks * u16 + 0x8000U) >> 16)
                : (ticks >> 1);
            uint32_t fbit= step_bit[m];
            uint32_t lbit= player.left[m] == 0 ? fbit : 0;
            uint8_t j= n++;
            while(j > 0 && cands[j - 1].dt > dt) {
                cands[j]= cands[j - 1];
                j--;
            }
            cands[j]= {dt, fbit, lbit};
        }
        if(n > 0) {
            have_events= true;
            SubEvent grp[k_max_actuators];
            uint8_t g= 0;
            for (uint8_t i = 0; i < n; i++) {
                uint32_t t= step_origin + cands[i].dt;
                if(g == 0) {
                    uint32_t earliest= last_armed_at + min_gap_ticks;
                    if((int32_t)(t - earliest) < 0) t= earliest;
                    grp[g++]= {cands[i].fire, cands[i].last, t};
                } else if((int32_t)(t - grp[g - 1].at) < (int32_t)min_gap_ticks) {
                    grp[g - 1].fire|= cands[i].fire;
                    grp[g - 1].last|= cands[i].last;
                } else {
                    grp[g++]= {cands[i].fire, cands[i].last, t};
                }
            }
            due= grp[0].fire;
            due_last= grp[0].last;
            arm_target= grp[0].at;
            sub_idx= 0;
            sub_count= g - 1;
            for (uint8_t i = 1; i < g; i++)
                sub[i - 1]= grp[i];
            last_armed_at= grp[g - 1].at;
        }
    }
    step_origin+= ticks;

    if(!have_events) {
        sub_idx= sub_count= 0;
        if(played_out() && due == 0) {
            end_block(motion);
            return 0;
        }
        if(stream.empty() && due == 0) return 0;
        arm_target= step_origin - (ticks >> 1);
        if((int32_t)(arm_target - (last_armed_at + min_gap_ticks)) < 0)
            arm_target= last_armed_at + min_gap_ticks;
        last_armed_at= arm_target;
    }

    arm_at(arm_target);
    return k_armed;
}

// only called from the step tick ISR (single consumer)
bool StepTicker::start_next_block()
{
    if(current_block == nullptr) return false;

    bool resume= current_block == held_block;
    held_block= nullptr;

    if(!resume) {
        player.start(*current_block, num_motors);
        bool flipped= false;
        for (uint8_t m = 0; m < num_motors; m++) {
            if(player.left[m] == 0)
                continue;

            bool dir= (current_block->direction_bits >> m) & 1;
            if(motor[m]->which_direction() != dir)
                flipped= true;
            motor[m]->set_direction(dir);
        }
        if(flipped)
            dir_lead+= dir_lead_ticks;
    }

    bool ok= false;
    for (uint8_t m = 0; m < num_motors; m++) {
        if(player.left[m] == 0)
            continue;

        ok= true;
        motor[m]->start_moving();
    }
    current_tick= 0;

    if(ok) {
        return true;
    }

    // a block with no steps for any motor
    THECONVEYOR.block_finished();
    current_block= nullptr;
    return false;
}


// returns index of the stepper motor in the array and bitset
int StepTicker::register_motor(StepperMotor* m)
{
    motor[num_motors++] = m;
    return num_motors - 1;
}
