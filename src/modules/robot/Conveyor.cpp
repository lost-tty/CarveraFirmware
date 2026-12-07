/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl) with additions from Sungeun K. Jeon (https://github.com/chamnit/grbl)
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "nuts_bolts.h"
#include "Gcode.h"
#include "Module.h"
#include "Kernel.h"
#include "Watchdog.h"
#include "Timer.h" // mbed.h lib
#include "wait_api.h" // mbed.h lib
#include "Block.h"
#include "Conveyor.h"
#include "mri.h"
#include "checksumm.h"
#include "Logging.h"
#include "us_ticker_api.h"
#include "Program.h"
#include "Robot.h"
#include "MachineTask.h"
#include "StepperMotor.h"
#include "libs/StepCompress.h"
#include "libs/DeferredWake.h"

#include <functional>

#include "mbed.h"



/*
 * The conveyor holds the queue of blocks, takes care of creating them, and starting the executing chain of blocks
 *
 * The Queue is implemented as a ringbuffer- with a twist
 *
 * Since delete() is not thread-safe, we must marshall deletable items out of ISR context
 *
 * To do this, we have implmented a *double* ringbuffer- two ringbuffers sharing the same ring, and one index pointer
 *
 * as in regular ringbuffers, HEAD always points to a clean, free block. We are free to prepare it as we see fit, at our leisure.
 * When the block is fully prepared, we increment the head pointer, and from that point we must not touch it anymore.
 *
 * also, as in regular ringbuffers, we can 'use' the TAIL block, and increment tail pointer when we're finished with it
 *
 * Both of these are implemented here- see queue_head_block() (where head is pushed) and service() (where tail is consumed)
 *
 * The double ring is implemented by adding a third index pointer that lives in between head and tail. We call it isr_tail_i.
 *
 * in ISR context, we use HEAD as the head pointer, and isr_tail_i as the tail pointer.
 * As HEAD increments, ISR context can consume the new blocks which appear, and when we're finished with a block, we increment isr_tail_i to signal that they're finished, and ready to be cleaned
 *
 * in IDLE context, we use isr_tail_i as the head pointer, and TAIL as the tail pointer.
 * When isr_tail_i != tail, we clean up the tail block (performing ISR-unsafe delete operations) and consume it (increment tail pointer), returning it to the pool of clean, unused blocks which HEAD is allowed to prepare for queueing
 *
 * Thus, our two ringbuffers exist sharing the one ring of blocks, and we safely marshall used blocks from ISR context to IDLE context for safe cleanup.
 */


void Conveyor::init()
{
    running = false;
    flush = false;
}

void Conveyor::on_module_loaded()
{
    initialized= true;
}

// we allocate the queue here after config is completed so we do not run out of memory during config
void Conveyor::start(uint8_t n_actuators)
{
    if(!initialized) {
        printk("FATAL: conveyor not configured, the machine will not move\n");
        return;
    }
    Block::init(n_actuators);

    running = true;
}

void Conveyor::cleanup()
{
    THEROBOT.reset_feed_mode();
    flush_queue();
}

void Conveyor::resume_held()
{
    StepTicker &ticker= THEKERNEL->step_ticker;
    if(ticker.motion() != StepTicker::HELD || queue.isr_tail_i == queue.head_i) return;

    ticker.steps().clear();
    StepCompress::rewind();
    fed_i= queue.isr_tail_i;
    swept= false;
    fed_from= ticker.held_path();
    fed_steps= 0;
    fed_started= false;
    entry2= 0.0F;
}

// path step K moves each motor by (vel + acc K + jrk K (K - 1) / 2) / 2^32 steps
static void lengths_of(const Block *b, StepCompress::Span &s)
{
    s.ds= b->millimeters / (float)b->steps_event_count();
    s.bend= 0.0F;
    s.curve= 0.0F;
    s.cube= 0.0F;
    s.quart= 0.0F;
    bool bends= false;
    for (uint8_t m = X_AXIS; m <= Z_AXIS; m++)
        bends= bends || b->acc[m] != 0 || b->jrk[m] != 0;
    if(!bends)
        return;

    float c= 0.0F;
    for (uint8_t m = X_AXIS; m <= Z_AXIS; m++) {
        float per= 1.0F / (4294967296.0F * THEROBOT.motor_steps_per_mm(m));
        float h= 0.5F * (float)b->jrk[m] * per;
        float r= (float)b->vel[m] * per, q= (float)b->acc[m] * per - h;
        c+= r * r;
        s.bend+= 2.0F * r * q;
        s.curve+= q * q + 2.0F * r * h;
        s.cube+= 2.0F * q * h;
        s.quart+= h * h;
    }
    s.ds= sqrtf(c);
}

// A block's acceleration against speed^2, linear between knots, constant past the last; D at
// each knot is the mm from rest. A view into the cache's pool, good until the next lookup.
struct AccelCurve {
    struct Knot {
        float w, a, D;
    };
    const Knot *k;
    uint8_t n;

    float slope(uint8_t i) const
    {
        return i + 1 < n ? (k[i + 1].a - k[i].a) / (k[i + 1].w - k[i].w) : 0.0F;
    }

    // mm for dw of speed^2 on a piece where a = a0 + be (w - w0)
    static float span(float a0, float be, float dw)
    {
        return be == 0.0F ? dw / (2.0F * a0) : log1pf(be * dw / a0) / (2.0F * be);
    }

    // speed^2 gained over x mm on such a piece
    static float unspan(float a0, float be, float x)
    {
        return be == 0.0F ? 2.0F * a0 * x : a0 * expm1f(2.0F * be * x) / be;
    }

    // mm from rest to speed^2 v2
    float dist(float v2) const
    {
        uint8_t i= n - 1;
        while(i > 0 && k[i].w > v2)
            i--;
        return k[i].D + span(k[i].a, slope(i), v2 - k[i].w);
    }

    // speed^2 after x mm from rest
    float speed2(float x) const
    {
        if(!(x > 0.0F))
            return 0.0F;

        uint8_t i= n - 1;
        while(i > 0 && k[i].D > x)
            i--;
        return k[i].w + unspan(k[i].a, slope(i), x - k[i].D);
    }
};

// The curves of the blocks lately swept or planned, a queue's worth: their knots share one
// pool, taken round-robin, and a curve whose knots are taken again goes. A curve holds while
// the torque settings do.
struct CurveCache {
    static const uint8_t k_curves= 16;
    static const uint8_t k_knots= 96;
    struct Slot {
        uint32_t serial, stamp;
        uint8_t at, n;   // its knots in the pool; n 0: free
    };
    AccelCurve::Knot knots[k_knots];
    Slot slot[k_curves];
    uint8_t next_slot, next_knot;

    AccelCurve of(const Block *b)
    {
        uint32_t now= THEROBOT.accel_stamp;
        for (uint8_t i = 0; i < k_curves; i++) {
            const Slot &s= slot[i];
            if(s.n != 0 && s.serial == b->serial && s.stamp == now)
                return AccelCurve{knots + s.at, s.n};
        }
        float w[Robot::k_max_knots], a[Robot::k_max_knots];
        uint8_t n= THEROBOT.accel_knots(*b, w, a);
        if(next_knot + n > k_knots)
            next_knot= 0;

        uint8_t at= next_knot;
        next_knot= at + n;
        for (uint8_t i = 0; i < k_curves; i++) {
            Slot &s= slot[i];
            if(s.n != 0 && s.at < at + n && at < s.at + s.n)
                s.n= 0;
        }
        slot[next_slot]= Slot{b->serial, now, at, n};
        next_slot= (uint8_t)((next_slot + 1) % k_curves);
        AccelCurve::Knot *k= knots + at;
        k[0]= AccelCurve::Knot{w[0], a[0], 0.0F};
        for (uint8_t i = 1; i < n; i++) {
            float be= (a[i] - a[i - 1]) / (w[i] - w[i - 1]);
            float D= k[i - 1].D + AccelCurve::span(a[i - 1], be, w[i] - w[i - 1]);
            k[i]= AccelCurve::Knot{w[i], a[i], D};
        }
        return AccelCurve{k, n};
    }
};
static CurveCache curves;

// Plans the speeds for the rest of the block, from step at0 to its end, on the block's a(v).
// If it starts faster than its top speed (the feed override went down), it brakes to it first.
static void solve(const Block *b, float top2, float entry2, float &exit2, StepCompress::Span &s)
{
    AccelCurve c= curves.of(b);
    uint32_t total= s.whole - s.at0;
    float d= s.dist(0, total);
    float per_mm= (float)total / d;
    bool slows_in= entry2 > top2;
    if(exit2 > top2)
        exit2= top2;

    float de= c.dist(entry2), dx= c.dist(exit2);
    if(dx > de + d) {
        dx= de + d;
        exit2= c.speed2(dx);
    }
    // within rounding the asked exit stands: a block ending at rest ends at zero
    if(dx < de - d - 1e-3F * de) {
        dx= de - d;
        exit2= c.speed2(dx);
    }

    float dp, peak2;
    if(slows_in) {
        dp= c.dist(top2);
        if(dp < dx)
            dp= dx;
        peak2= c.speed2(dp);
    } else {
        dp= 0.5F * (d + de + dx);
        peak2= c.speed2(dp);
        if(peak2 > top2) {
            peak2= top2;
            dp= c.dist(peak2);
        }
        // up and down leave the cruise ratio of the block to the plateau
        float dp_most= 0.5F * (de + dx + (1.0F - THEKERNEL->planner.cruise_ratio()) * d);
        if(dp > dp_most) {
            dp= dp_most;
            peak2= c.speed2(dp);
        }
        if(dp < de) {
            dp= de;
            peak2= entry2;
        }
        if(dp < dx) {
            dp= dx;
            peak2= exit2;
        }
    }

    // rounded up: a ramp a part step short would hold the whole plateau below the peak
    uint32_t up= (uint32_t)ceilf(fabsf(dp - de) * per_mm - 1e-3F);
    uint32_t down= (uint32_t)ceilf((dp - dx) * per_mm - 1e-3F);
    // on a short block the two rounded-up ramps can be longer than the block: round both down
    if(up + down > total) {
        up= (uint32_t)(fabsf(dp - de) * per_mm);
        down= (uint32_t)((dp - dx) * per_mm);
    }
    if(up > total)
        up= total;
    if(down > total - up)
        down= total - up;
    s.up= up;
    s.down= down;
    s.flat= total - up - down;

    // plateau: never exceed what the (possibly floored) ramps can reach from entry2 / to exit2
    float most= dp;
    if(!slows_in && de + (float)up / per_mm < most)
        most= de + (float)up / per_mm;
    if(down == 0 && dx < most) {
        if(s.flat > 0) {
            down= s.down= 1;
            s.flat--;
        } else {
            exit2= c.speed2(most);
        }
    }
    if(down != 0 && dx + (float)down / per_mm < most)
        most= dx + (float)down / per_mm;
    if(most < dp)
        peak2= c.speed2(most);

    s.v_entry= sqrtf(entry2);
    s.v_flat= sqrtf(peak2);
    s.v_exit= sqrtf(exit2);
    s.accel= THEROBOT.path_accel(*b, s.v_flat);
    s.accel_in= THEROBOT.path_accel(*b, s.v_entry);
    s.accel_out= THEROBOT.path_accel(*b, s.v_exit);
}

// the spans solve() worked out lately
struct PlanMemo {
    static const uint8_t k_size= 8;
    struct Entry {
        bool used;
        uint32_t serial, at0, stamp;
        float top2, entry2, asked2, exit2;
        uint32_t up, flat, down;
        float v_entry, v_flat, v_exit, accel, accel_in, accel_out;
    } e[k_size];
    uint8_t next;
};
static PlanMemo memo;

static void plan(const Block *b, float top2, float entry2, float &exit2, StepCompress::Span &s)
{
    uint32_t stamp= THEROBOT.accel_stamp;
    for (uint8_t k = 0; k < PlanMemo::k_size; k++) {
        const PlanMemo::Entry &m= memo.e[k];
        if(!m.used || m.serial != b->serial || m.at0 != s.at0 || m.stamp != stamp
           || m.top2 != top2 || m.entry2 != entry2 || m.asked2 != exit2)
            continue;

        s.up= m.up;
        s.flat= m.flat;
        s.down= m.down;
        s.v_entry= m.v_entry;
        s.v_flat= m.v_flat;
        s.v_exit= m.v_exit;
        s.accel= m.accel;
        s.accel_in= m.accel_in;
        s.accel_out= m.accel_out;
        exit2= m.exit2;
        return;
    }
    float asked2= exit2;
    solve(b, top2, entry2, exit2, s);
    PlanMemo::Entry &m= memo.e[memo.next];
    memo.next= (uint8_t)((memo.next + 1) % PlanMemo::k_size);
    m= {true, b->serial, s.at0, stamp, top2, entry2, asked2, exit2, s.up, s.flat, s.down,
        s.v_entry, s.v_flat, s.v_exit, s.accel, s.accel_in, s.accel_out};
}

bool Conveyor::span_of(unsigned int i, uint32_t from, float top2, float entry2, float &exit2,
                       StepCompress::Span &s) const
{
    const Block *b= queue.item_ref(i);
    uint32_t whole= b->steps_event_count();
    if(whole <= from || b->millimeters <= 0.0F) return false;
    lengths_of(b, s);
    s.v_max_entry= b->max_entry_speed;

    s.at0= from;
    s.whole= whole;

    plan(b, top2, entry2, exit2, s);
    return true;
}

// reverse pass, in squared speeds; it stops at the first old block whose limit is unchanged
void Conveyor::sweep()
{
    float rest= THEKERNEL->planner.rest_speed();
    float next2= rest * rest;
    unsigned int end= end_i();
    if(end == fed_i)
        return;

    uint32_t stamp= THEROBOT.accel_stamp;
    float f= factor;
    bool again= swept && stamp == swept_stamp && f == swept_factor;
    if(again && end == swept_end)
        return;

    unsigned int last= queue.prev(swept_end);
    bool old= false;
    unsigned int i= queue.prev(end);
    float here2= top2(queue.item_ref(i), f);
    while(i != fed_i) {
        const Block *b= queue.item_ref(i);
        float l2= b->max_entry_speed * b->max_entry_speed;
        float before2= top2(queue.item_ref(queue.prev(i)), f);
        if(here2 < l2)
            l2= here2;
        if(before2 < l2)
            l2= before2;
        if(l2 > next2) {
            AccelCurve c= curves.of(b);
            float reach2= c.speed2(c.dist(next2) + b->millimeters);
            if(reach2 < l2)
                l2= reach2;
        }
        if(i == last)
            old= true;
        if(again && old && limit2[i] == l2)
            break;

        limit2[i]= l2;
        next2= l2;
        here2= before2;
        i= queue.prev(i);
    }
    swept= true;
    swept_end= end;
    swept_stamp= stamp;
    swept_factor= f;
}

void Conveyor::feed_stream()
{
    unsigned int end= end_i();
    if(flush || fed_i == end) {
        return;
    }
    sweep();
    feed_blocks(end);
}

void Conveyor::feed_blocks(unsigned int end)
{
    StepTicker &ticker= THEKERNEL->step_ticker;
    float rest= THEKERNEL->planner.rest_speed();
    float rest2= rest * rest;

    while(fed_i != end) {
        Block *b= queue.item_ref(fed_i);
        if(!b->is_ready) {
            break;
        }

        unsigned int n= queue.next(fed_i);
        float exit2= n == end ? rest2 : limit2[n];
        if(!fed_started) {
            fed_exit2= exit2;
            fed_top2= top2(b);
            if(!span_of(fed_i, fed_from, fed_top2, entry2, fed_exit2, fed)) {
                fed_i= n;
                fed_from= 0;
                continue;
            }
        } else if(fed_steps >= fed.up && fed_steps < fed.up + fed.flat) {
            // replan the plateau not written yet when the exit speed rose or the override changed;
            // a ramp is written in one go, so a change during it takes effect at its plateau
            float most2= top2(b);
            if(exit2 > most2)
                exit2= most2;
            if(exit2 != fed_exit2 || most2 != fed_top2) {
                fed_from+= fed_steps;
                fed_steps= 0;
                fed_exit2= exit2;
                fed_top2= most2;
                fed.at0= fed_from;
                plan(b, most2, fed.v_flat * fed.v_flat, fed_exit2, fed);
            }
        }
        const StepCompress::Span &s= fed;
        uint32_t total= s.up + s.flat + s.down;

        // enough queued to brake from the block's speed with margin: a late machine task then
        // costs a controlled stop at worst, never a stand at speed
        float hz= ticker.rate();
        uint32_t margin= (uint32_t)(hz * feed_ahead(s));
        if(!fed_started && ticker.steps().ticks_queued() >= margin) {
            break;
        }

        if(ticker.steps().full()) {
            break;
        }

        if(!fed_started) {
            // the planner's acceleration is the mean; a brake decelerates at the profile's peak
            int32_t decel= (int32_t)(s.accel * StepCompress::k_peak_over_mean / s.ds);
            if(decel < 1) decel= 1;
            if(!ticker.steps().push_mark(fed_i, decel)) {
                break;
            }
            fed_started= true;
        }

        unsigned int chain_i= fed_i;
        uint8_t chain_j= 0;
        float chain_exit2= fed_exit2;
        auto next= [&](uint8_t j, StepCompress::Span &out) {
            if(j != chain_j + 1) {
                chain_i= fed_i;
                chain_j= 0;
                chain_exit2= fed_exit2;
            }
            while(chain_j < j) {
                chain_i= queue.next(chain_i);
                if(chain_i == end)
                    return false;

                if(!queue.item_ref(chain_i)->is_ready) return false;
                unsigned int after= queue.next(chain_i);
                float exit2= after == end ? rest2 : limit2[after];
                if(!span_of(chain_i, 0, top2(queue.item_ref(chain_i)), chain_exit2, exit2, out))
                    return false;

                chain_exit2= exit2;
                chain_j++;
            }
            return true;
        };

        uint32_t up= s.up;
        uint32_t plateau_end= s.up + s.flat;

        if(fed_steps < up) {
            StepCompress::Target t= StepCompress::target(StepCompress::ACCEL, fed_steps, s, next);
            fed_steps= StepCompress::ramp(ticker.steps(), t, s, 0, up, fed_steps);
            if(fed_steps < up) {
                break;                   // the ring filled inside the ramp
            }
        }

        if(fed_steps >= up && fed_steps < plateau_end) {
            uint32_t steps= plateau_end - fed_steps;
            // only as far ahead as the margin, so a new exit speed or override still takes effect
            uint32_t queued= ticker.steps().ticks_queued();
            if(queued >= margin) {
                break;
            }
            float room= (float)(margin - queued) * s.v_flat / (hz * s.step(fed_steps));
            if(room < (float)steps) steps= (uint32_t)room + 1;
            fed_steps+= StepCompress::plateau(ticker.steps(), s.v_flat, s, fed_steps, steps);
        }

        if(fed_steps >= plateau_end && fed_steps < total) {
            StepCompress::Target t= StepCompress::target(StepCompress::DECEL, fed_steps, s, next);
            uint32_t into= StepCompress::ramp(ticker.steps(), t, s, plateau_end, s.down,
                                              fed_steps - plateau_end);
            fed_steps= plateau_end + into;
        }

        if(fed_steps < total) {
            break;
        }

        fed_i= queue.next(fed_i);
        fed_from= 0;
        fed_steps= 0;
        fed_started= false;
        entry2= fed_exit2;
    }
}

float Conveyor::feed_ahead(const StepCompress::Span &s)
{
    float ahead= k_feed_ahead_ms / 1000.0F;
    if(s.accel > 0.0F)
        ahead+= 1.5F * s.v_flat / (s.accel * StepCompress::k_peak_over_mean);
    return ahead;
}

void Conveyor::flush_smoothing()
{
    if(flush || !THEROBOT.smoothing_pending() || THEROBOT.smoothing_busy() ||
       queue.is_full() || THEKERNEL->get_feed_hold() || machine_task.interrupted())
        return;

    StepTicker &ticker= THEKERNEL->step_ticker;
    bool now= false;
    if(queue.is_empty()) {
        if(!machine_task.work_pending() && !program.playing()) {
            now= true;
        } else {
            now= ticker.motion() == StepTicker::IDLE && ticker.steps().ticks_queued() == 0
                 && us_ticker_read() - THEROBOT.smoothing_since() > k_pending_ms * 1000U;
        }
    } else if(fed_i == queue.head_i) {
        now= true;
    } else if(queue.next(fed_i) == queue.head_i) {
        if(!fed_started) {
            uint32_t margin= (uint32_t)(ticker.rate() * (k_feed_ahead_ms / 1000.0F));
            now= ticker.steps().ticks_queued() < margin;
        } else if(fed_steps >= fed.up + fed.flat) {
            now= true;
        } else {
            float left= (float)(fed.up + fed.flat - fed_steps) * fed.step(fed_steps);
            now= left < 2.0F * feed_ahead(fed) * fed.v_flat;
        }
    }
    if(now)
        THEROBOT.flush_smoothing();
}

void Conveyor::service()
{
    apply_fence();
    flush_smoothing();
    // running is false while the main task drains: then every block goes to the ticker at once
    feed_stream();

    collect();

    // the actions went with the blocks they were written after. the moves went with them too,
    // so the planner is now ahead of the machine and has to be pulled back
    if(flush && queue.is_empty()) {
        pending_actions.clear();
        fence.on= false;
        flush= false;
        fed_i= queue.head_i;
        swept= false;
        fed_from= 0;
        fed_steps= 0;
        fed_started= false;
        entry2= 0.0F;
        StepCompress::rewind();
        // the dropped blocks never went through block_finished: everything queued is over now,
        // or a later refusal waits on a mark that is never reached
        finished= queued;
        playing= 0;
        THEROBOT.reset_position_from_current_actuator_position();
    }
}

// a block the step ticker has finished with is only freed here
void Conveyor::collect()
{
    if (queue.tail_i == queue.isr_tail_i) return;

    if (queue.is_empty()) {
        __debugbreak();
        return;
    }

    Block* block = queue.tail_ref();
    block->clear();
    queue.consume_tail();

    // a halt has already stopped the outputs: an action now would switch one back on
    if(machine_task.is_halted()) {
        pending_actions.clear();
        fence.on= false;
        fed_i= queue.isr_tail_i;
        swept= false;
        fed_from= 0;
        fed_steps= 0;
        fed_started= false;
        entry2= 0.0F;
        StepCompress::rewind();
    }

    run_actions();
}

void Conveyor::run_actions()
{
    // an action handler reaches the conveyor again through its own calls; it must not recurse here
    if(in_actions != nullptr) return;
    in_actions= xTaskGetCurrentTaskHandle();
    if(fence.on) {
        pending_actions.run_upto(finished, fence.edge, fence.edge_mark);
    } else {
        pending_actions.run_upto(finished);
    }
    in_actions= nullptr;
}

void Conveyor::ask_fence(Fence op)
{
    fence.op= op;
    fence.asked++;
    force_queue();
}

void Conveyor::ask_fence_mark(uint32_t mark)
{
    fence.target_mark= mark;
    fence.op= FENCE_MARK;
    fence.asked++;
    force_queue();
}

Conveyor::Fenced Conveyor::fenced() const
{
    unsigned int i= fence.at;
    if(!fence.on || i == queue.head_i)
        return Fenced{false, 0};

    return Fenced{true, queue.item_ref(i)->mark};
}

unsigned int Conveyor::past_line(unsigned int i) const
{
    uint32_t mark= queue.item_ref(i)->mark;
    do {
        i= queue.next(i);
    } while(i != queue.head_i && queue.item_ref(i)->mark == mark);
    return i;
}

void Conveyor::apply_fence()
{
    // moves a running code queues itself, like the clamp homing or a laser sweep, have mark 0:
    // they pass, or the code would wait on them until the next step
    while(fence.on && fence.at != queue.head_i && queue.item_ref(fence.at)->mark == 0) {
        place_fence(queue.next(fence.at));
    }
    if(fence.done == fence.asked)
        return;

    switch(fence.op) {
        case FENCE_LINE:
            if(!fence_after_playing())
                return;

            break;
        case FENCE_PASS:
            if(fence.on && fence.at != queue.head_i)
                place_fence(past_line(fence.at));

            break;
        case FENCE_LIFT:
            fence.on= false;
            break;
        case FENCE_MARK:
            fence_at_mark(fence.target_mark);
            break;
    }
    fence.done= fence.asked;
    run_actions();
}

// place a fence before the first unfed block carrying `mark` (moving an existing fence earlier only)
void Conveyor::fence_at_mark(uint32_t mark)
{
    unsigned int start= fed_i;
    if(start != queue.head_i && fed_started)
        start= queue.next(start);

    unsigned int limit= fence.on ? fence.at : queue.head_i;
    for(unsigned int i= start; i != limit; i= queue.next(i)) {
        if(queue.item_ref(i)->mark == mark) {
            place_fence(i);
            return;
        }
    }
}

// false while braking: a held block is written again on resume, an idle one is not written yet
bool Conveyor::fence_after_playing()
{
    StepTicker &ticker= THEKERNEL->step_ticker;
    StepTicker::Motion m= ticker.motion();
    bool unwritten= m == StepTicker::IDLE && fed_i == queue.isr_tail_i && !fed_started;
    if(m != StepTicker::HELD && !unwritten)
        return false;

    unsigned int i= queue.isr_tail_i;
    if(i != queue.head_i)
        i= past_line(i);
    place_fence(i);
    return true;
}

// the blocks from i on are unfed: their corner at the fence can still become a stop
void Conveyor::place_fence(unsigned int i)
{
    unsigned int behind= (queue.head_i + BLOCK_QUEUE_LENGTH - i) % BLOCK_QUEUE_LENGTH;
    fence.edge= queued - behind;
    fence.edge_mark= i == queue.isr_tail_i ? executed : queue.item_ref(queue.prev(i))->mark;
    fence.at= i;
    fence.on= true;
    swept= false;
}

void Conveyor::executed_unless_overtaken(uint32_t block, uint32_t mark)
{
    __disable_irq();
    if(finished == block) {
        executed= mark;
    }
    __enable_irq();
}

bool Conveyor::is_idle() const
{
    if(flush || THEROBOT.smoothing_pending() || THEROBOT.smoothing_busy())
        return false;

    if(queue.is_empty()) {
        return !THEROBOT.any_motor_moving();
    }

    return false;
}

// Wait for the queue to be empty and for all the jobs to finish in step ticker
bool Conveyor::wait_for_idle(bool wait_for_motors)
{
    if(machine_task.interrupted()) return false;
    // draining from inside an action would undo its place in the path
    if(in_actions == xTaskGetCurrentTaskHandle()) return true;

    THEROBOT.flush_smoothing();
    bool halted= false;

    // wait for the job queue to empty, this means cycling everything on the block queue into the job queue
    // forcing them to be jobs
    running = false;
    while (!queue.is_empty()) {
        if(!wait_for_block(halted)) break;
    }

    if(wait_for_motors) {
        // now we wait for all motors to stop moving
        while(!halted && !is_idle()) {
            if(!wait_for_block(halted)) break;
        }
    }

    running = true;
    // returning now means that everything has totally finished
    return !halted;
}

/*
 * push the pre-prepared head block onto the queue
 */
void Conveyor::queue_head_block()
{
    // upstream caller will block on this until there is room in the queue
    bool halted= false;
    while (queue.is_full()) {
        if(!wait_for_block(halted)) break;
    }

    // nothing more goes on the queue once a halt or a stop is in: the block is dropped, and
    // produce_head would otherwise spin on a queue that is still full
    if(machine_task.interrupted()) {
        queue.head_ref()->clear();
        return;
    }

    queue.head_ref()->serial= queued;
    queue.produce_head();
    queued++;

    // not sure if this is the correct place but we need to turn on the motors if they were not already on
    THEROBOT.enable_motors(true);
}


void Conveyor::wake_on_block(TaskHandle_t t)
{
    server= t;
    defer_wake_to(WAKE_MACHINE, t, k_notify_index);
}

// called from step ticker ISR when block is finished, do not do anything slow here
Block *Conveyor::take_block(unsigned int i)
{
    queue.isr_tail_i= i;
    Block *b= queue.item_ref(i);
    playing= b->mark;
    current_feedrate= b->top_speed(factor);
    nominal_feedrate= b->nominal_speed;
    return b;
}

void Conveyor::block_finished()
{
    const Block *b= queue.item_ref(queue.isr_tail_i);
    if(b->mark != 0) {
        executed= b->mark;
    }
    playing= 0;
    // we increment the isr_tail_i so we can get the next block
    queue.isr_tail_i= queue.next(queue.isr_tail_i);
    finished++;

    defer_wake();
}

// the step ticker only notifies when a block ends, so the timeout is there to re-check whether
// the motors have stopped
// a pending stop ends a wait the way a halt does: the waiter may be the very job that holds the
// machine task away from the loop that would run the stop
bool Conveyor::wait_for_block(bool &halted)
{
    if(machine_task.interrupted()) {
        halted= true;
        return false;
    }

    machine_task.tick();
    return true;
}

/*
    In most cases this will not totally flush the queue, as when streaming
    gcode there is one stalled waiting for space in the queue, in
    queue_head_block() so after this flush, once main_loop runs again one more
    gcode gets stuck in the queue, this is bad. Current work around is to call
    this when the queue in not full and streaming has stopped
*/
void Conveyor::force_queue()
{
    if(server != nullptr) xTaskNotifyGiveIndexed(server, k_notify_index);
}

bool Conveyor::hold_action(const McodeRegistry::Mcode *code, const Gcode &gcode)
{
    THEROBOT.flush_smoothing();
    if(queued == finished && pending_actions.empty()) return false;
    if(pending_actions.hold(code, gcode, queued)) return true;
    // action queue full or too many words: drain in order so this never overtakes earlier ones
    wait_for_idle();
    return false;
}

// the blocks are dropped, not run, so there is nothing to wait for
void Conveyor::flush_queue()
{
    THEROBOT.drop_smoothing();
    flush= true;
}

// from the step ISR, only while it stands: the queue is dropped in one move
void Conveyor::drop_queue()
{
    if(flush) {
        THEKERNEL->step_ticker.steps().clear();
        queue.isr_tail_i= queue.head_i;   // the feeder's own place is reset when the flush completes
    }
}

// Debug function
void Conveyor::dump_queue()
{
    for (unsigned int index = queue.tail_i, i = 0; true; index = queue.next(index), i++ ) {
        printk("block %03d > ", i);
        queue.item_ref(index)->debug();

        if (index == queue.head_i)
            break;
    }
}
