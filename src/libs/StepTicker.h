/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/



#pragma once

#include <stdint.h>
#include <array>
#include <bitset>
#include <functional>
#include <atomic>

#include "ActuatorCoordinates.h"
#include "Watch.h"
#include "Pin.h"
#include "TSRingBuffer.h"
#include "StepStream.h"
#include "StepPlayer.h"

class StepperMotor;
class Block;

// handle 2.62 Fixed point
#define STEPTICKER_FPSCALE (1LL<<62)
#define STEPTICKER_FROMFP(x) ((float)(x)/STEPTICKER_FPSCALE)

class StepTicker{
    public:
        StepTicker();
        void init();
        void set_frequency( float frequency );
        void set_unstep_time( float microseconds );
        int register_motor(StepperMotor* motor);
        float get_frequency() const { return frequency; }
        void unstep_tick();
        const Block *get_current_block() const { return current_block; }
        // steps/sec of the longest axis now, from the interval the last step was armed with
        float path_rate() const
        {
            if(state_ == HELD || last_interval == 0) {
                return 0.0F;
            }
            return timer_hz / (float)last_interval;
        }

        float rate() const { return timer_hz; }

        void set_watch(Watch *w)   // the first step checks it
        {
            watch= w;
            gate_pins= 0;
            if(w != nullptr && !w->observe && w->hysteresis == 0) {
                LPC_GPIO_TypeDef *p;
                w->inputs.first(p, gate_pins, gate_idle);
                if(p != nullptr)
                    gate_port= p;
            }
            poll_left= 0;
            if(w != nullptr) latch_.arm();
        }
        bool watching() const { return watch != nullptr; }
        ProbeLatch &latch() { return latch_; }

        struct Limit { Pin pin; uint8_t motor; bool at_end; bool at_max; };
        void set_limits(const Limit *l, uint8_t count, uint16_t hyst);
        bool limit_hit() const { return limit_tripped; }
        void clear_limit() { limit_tripped= false; limit_seen= false; }

        // a hold or a stop brakes the path to HELD; whether the block may then be resumed is all the ticker remembers
        enum Motion { IDLE, MOVING, BRAKING, HELD };
        Motion motion() const { return state_; }
        bool resumable() const { return resumable_; }
        bool paused() const { return paused_; }

        void hold(bool on);   // on: brake, and no block starts until off
        void stop() { brake(false, 1.0F); }
        void stop_jog();
        void set_jog_limit(float b) { jog_limit= b; }
        void release(bool resume);                    // HELD -> IDLE
        uint32_t held_path() const;                   // path steps the held block ran

        StepStream &steps() { return stream; }

        void step_tick (void);
        // cycles the tick has cost so far, while `prof on` has the counting switched in
        volatile uint32_t isr_cycles{0};
        volatile uint32_t isr_ticks{0};
        bool counting() const { return counting_; }
        void count(bool on) { isr_cycles= 0; isr_ticks= 0; counting_= on; }
        void handle_finish (void);
        void start();

        // whatever setup the block should register this to know when it is done
        std::function<void()> finished_fnc{nullptr};

    private:
        static StepTicker *instance;
        static void _TIMER0_isr(void);
        static void _TIMER1_isr(void);

        bool start_next_block();
        void arm(uint32_t ticks);
        void arm_at(uint32_t target);
        __attribute__((always_inline)) inline uint32_t run_tick(void);
        __attribute__((always_inline)) inline bool poll(uint32_t ticks, Motion &motion);
        __attribute__((always_inline)) inline uint32_t schedule_step(uint32_t ticks, Motion motion);
        __attribute__((always_inline)) inline void send(uint32_t fire);
        void end_block(Motion motion);
        bool played_out() const
        {
            return player.made >= player.total && !stream.at_mark();
        }
        Motion check_watch();
        Motion check_limits();

        float frequency;
        float timer_hz;
        uint32_t period;
        uint32_t last_interval{0};
        std::array<StepperMotor*, k_max_actuators> motor;
        LPC_GPIO_TypeDef *step_port{nullptr};
        bool step_inv{false};
        uint32_t step_bit[k_max_actuators];
        volatile uint32_t unstep;

        Watch *watch{nullptr};
        // a watch that stops on contact holds its first port's step back; no pins, no hold
        LPC_GPIO_TypeDef *gate_port{LPC_GPIO0};
        uint32_t gate_pins{0}, gate_idle{0};
        volatile uint32_t step_sink{0};
        volatile uint32_t *step_out{&step_sink};   // FIOSET, or FIOCLR for inverted pins
        uint32_t due{0}, due_last{0};         // the next step's pins, and its motors' last steps
        struct SubEvent { uint32_t fire, last, at; };
        SubEvent sub[k_max_actuators];
        uint8_t sub_idx{0}, sub_count{0};
        uint32_t step_origin{0};              // logical start of the current path-step interval
        uint32_t last_armed_at{0};            // target time of the most recently armed event
        uint32_t min_gap_ticks{75};           // min spacing between distinct sub-step pulses
        bool origin_valid{false};
        ProbeLatch latch_;
        Limit    limits[k_max_actuators * 2];
        uint8_t  n_limits{0};
        uint16_t limit_hysteresis{0};
        bool     limit_seen{false};
        uint8_t  limit_idx{0};
        volatile bool limit_tripped{false};
        Block *current_block;
        uint32_t current_tick{0};

        StepStream &stream;
        StepPlayer player;
        const Block *held_block{nullptr};

        int32_t poll_ticks{0};
        int32_t poll_left{0};

        uint32_t dir_lead_ticks{0};
        uint32_t low_ticks{0};    // the feeder is woken when less than this is queued
        uint32_t dir_lead{0};

        void brake(bool may_resume, float scale);
        void stand();
        void start_brake();
        void rescale_brake();

        volatile Motion state_{IDLE};
        volatile bool resumable_{true};
        volatile bool paused_{false};   // no block starts while a hold is on
        volatile bool counting_{false};
        int32_t path_decel{0};
        volatile bool braking_written{false};
        bool ring_low{false};
        float brake_v2{0.0F};
        float brake_dv2{0.0F};
        float brake_d0{0.0F};
        float brake_c{0.0F};         // the braking interval in ticks, refined a step at a time
        float brake_per_mm{0.0F};    // path steps per mm of the block the brake is in
        float brake_t{0.0F};
        float brake_inv_T{0.0F};
        float jog_limit{1.0F};
        volatile float brake_scale{1.0F};
        float inv_timer_hz2{0.0F};   // 1 / timer_hz^2, for that refinement

        uint8_t num_motors;
};

extern StepTicker step_ticker;
