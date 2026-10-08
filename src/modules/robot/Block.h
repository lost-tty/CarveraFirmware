/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include <cstdint>
#include <cstdlib>
#include <math.h>
#include "ActuatorCoordinates.h"

#pragma pack(push, 4) // word aligned: LDRD/STRD work, no int64 padding
class Block {
    public:
        Block();

        static void init(uint8_t);

        void debug() const;
        void ready() { is_ready= true; }
        void clear();

        // 0.32 fraction, rounded up so the last step is never short; all ones for the longest
        static uint32_t share_of(uint32_t steps, uint32_t longest)
        {
            if(steps >= longest)
                return 0xFFFFFFFFUL;

            return (uint32_t)((((uint64_t)steps << 32) + longest - 1) / longest);
        }

        // Per motor steps(u) = b u + c u^2 over u in [0, 1], one way through: path_steps so no
        // motor makes more than one step per path step. acc is rounded first and vel set from it
        // in 64 bits, so every motor lands on its steps; its speed never goes below zero.
        void fit(const float b[], const float c[], const int32_t s[], uint8_t n)
        {
            float peak= 1.0F;
            for (uint8_t m = 0; m < n; m++) {
                float r0= fabsf(b[m]), r1= fabsf(b[m] + 2.0F * c[m]);
                if(r0 > peak)
                    peak= r0;
                if(r1 > peak)
                    peak= r1;
            }
            path_steps= (uint32_t)(peak / 0.999F) + 1;
            int64_t len= path_steps, half= len * (len - 1) / 2;
            for (uint8_t m = 0; m < n; m++) {
                vel[m]= 0;
                acc[m]= 0;
                if(s[m] == 0)
                    continue;

                float bend= s[m] < 0 ? -c[m] : c[m];
                int64_t a= llroundf(2.0F * bend / ((float)len * (float)len) * 4294967296.0F);
                int64_t v;
                for (;;) {
                    int64_t whole= ((int64_t)labs(s[m]) << 32) - a * half;
                    v= (whole + len / 2) / len;
                    if(len < 2 || v + a * (len - 1) >= 0)
                        break;

                    a= -v / (len - 1) + 1;
                }
                if(v > 0xFFFFFFFFLL)
                    v= 0xFFFFFFFFLL;
                vel[m]= (uint32_t)v;
                acc[m]= (int32_t)a;
            }
        }

        uint32_t steps_event_count() const { return path_steps; }
        // steps per second
        float nominal_rate() const { return steps_event_count() * top_speed(1.0F) / millimeters; }


    public:
        std::array<uint32_t, k_max_actuators> steps; // Number of steps for each axis for this block
        uint32_t vel[k_max_actuators];   // each motor's steps per path step, share_of
        int32_t acc[k_max_actuators];    // vel's change per path step, 0.32
        uint32_t path_steps;             // the longest motor's steps
        float nominal_speed;      // F, mm/s
        float speed_cap;          // what the axes allow, mm/s
        // the feed override scales F on cutting moves
        float top_speed(float feed_factor) const
        {
            float top= cutting ? nominal_speed * feed_factor : nominal_speed;
            return top < speed_cap ? top : speed_cap;
        }
        float millimeters;        // Distance for this move
        float acceleration;       // the acceleration for this block
        float share[3];           // mm of X, Y and Z per mm of path

        float max_entry_speed;
        uint32_t mark;
        uint32_t serial;          // one per block queued

        uint8_t direction_bits;   // one bit per motor


        static uint8_t n_actuators;

        struct {
            bool is_ready:1;
            bool primary_axis:1;                 // set if this move is a primary axis
            bool cutting:1;                      // G1/G2/G3: the laser fires only on these

            uint16_t s_value:12;                 // for laser 1.11 Fixed point
        };
};
#pragma pack(pop)
