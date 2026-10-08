/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include <stdint.h>
#include <math.h>

class StepStream;

// Every ramp is a quintic in time with zero acceleration and zero jerk at its ends, run across
// the blocks that continue it: a constant-acceleration ramp jolts the frame at every phase
// change and block boundary, and a leg with finite jerk at its ends rings it at every stop.
// Its peak is 15/8 of the mean the planner plans distances with.
class StepCompress
{
public:
    static constexpr float k_peak_over_mean= 1.875F;

    static void configure(float timer_hz, float tolerance);
    static void rewind();

    // mm per path step, the three spans in steps, speeds in mm/s; the block's acceleration at
    // v_flat, v_entry and v_exit
    struct Span {
        float ds;
        // path step K is sqrt(ds^2 + bend K + curve K^2 + cube K^3 + quart K^4) long
        float bend{0.0F}, curve{0.0F}, cube{0.0F}, quart{0.0F};
        uint32_t up, flat, down;
        float v_entry, v_flat, v_exit;
        float v_max_entry, accel, accel_in, accel_out;

        // the span starts at step at0 of the block's `whole`
        uint32_t at0{0}, whole{0};

        bool curved() const
        {
            return bend != 0.0F || curve != 0.0F || cube != 0.0F || quart != 0.0F;
        }

        float length(float K) const
        {
            if(!curved())
                return ds;

            float q= ds * ds + (bend + (curve + (cube + quart * K) * K) * K) * K;
            return sqrtf(q > 0.0F ? q : 0.0F);
        }

        float step(uint32_t k) const { return length((float)(k + at0)); }

        // Simpson's rule over the step lengths: within a span they change too gently for more
        float dist(uint32_t a, uint32_t b) const
        {
            if(!curved())
                return (float)(b - a) * ds;

            float from= (float)(a + at0) - 0.5F, n= (float)(b - a);
            return n * (length(from) + 4.0F * length(from + 0.5F * n) + length(from + n)) / 6.0F;
        }
    };
    enum Kind { ACCEL, DECEL };
    // the junctions inside a chain that can bind: where, the limit, the planned speed there
    static const uint8_t k_junctions= 12;
    static constexpr float k_lead= 1.35F;   // the quintic runs at most 1.3x ahead of the plan
    struct Target {
        float v1, d;
        uint8_t n{0};
        float at[k_junctions], limit[k_junctions], v[k_junctions];
    };

    // next(j, s) fills the j-th block after `first`, false where the plan ends
    template<class F>
    static Target target(Kind kind, uint32_t at, const Span &first, F next)
    {
        Target t;
        float accel= first.accel_out;
        // a block entered above its top speed brakes to it first: only braking blocks join it
        bool brakes= first.v_flat < first.v_entry;
        if(kind == ACCEL) {
            t.d= first.dist(at, first.up);
            if(first.flat + first.down != 0) { t.v1= first.v_flat; return t; }
        } else {
            t.d= first.dist(at, first.up + first.flat + first.down);
        }
        t.v1= first.v_exit;
        for (uint8_t j = 1; ; j++) {
            Span s;
            if(!next(j, s) || !mergeable(accel, s))
                return t;

            if(s.v_entry * k_lead > s.v_max_entry) {
                if(t.n == k_junctions)
                    return t;

                t.at[t.n]= t.d;
                t.limit[t.n]= s.v_max_entry;
                t.v[t.n]= t.v1;
                t.n++;
            }
            if(kind == ACCEL) {
                if(s.up == 0 || (s.v_flat < s.v_entry) != brakes)
                    return t;

                t.d+= s.dist(0, s.up);
                if(s.flat + s.down != 0) { t.v1= s.v_flat; return t; }
            } else {
                if(s.up + s.flat != 0) return t;
                t.d+= s.dist(0, s.down);
            }
            t.v1= s.v_exit;
            accel= s.accel_out;
        }
    }

    // `steps` of the span from its step `offset` on, `done` of them already written
    static uint32_t ramp(StepStream &out, const Target &t, const Span &s, uint32_t offset,
                         uint32_t steps, uint32_t done);
    static uint32_t plateau(StepStream &out, float v, const Span &s, uint32_t offset,
                            uint32_t steps);

    static float profile_v();
    static float profile_a();

private:
    // a leg has one acceleration, so the blocks in it have to agree on theirs where they meet;
    // ramp() holds the leg below each junction's limit
    static bool mergeable(float accel, const Span &b)
    {
        return fabsf(b.accel_in - accel) <= 0.1F * accel;
    }

    static float timer_hz_;
    static float tolerance_;
};
