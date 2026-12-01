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
#include <initializer_list>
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

        static float peak_rate(const float b[], const float c[], const float d[], uint8_t n)
        {
            float peak= 1.0F;
            for (uint8_t m = 0; m < n; m++) {
                float u= d[m] != 0.0F ? fminf(fmaxf(-c[m] / (3.0F * d[m]), 0.0F), 1.0F) : 0.0F;
                for (float x : {0.0F, u, 1.0F})
                    peak= fmaxf(peak, fabsf(b[m] + (2.0F * c[m] + 3.0F * d[m] * x) * x));
            }
            return peak;
        }

        // jrk's rounding moves the middle by up to N^3 / 6 of its last bit: a fifth of a step here
        static const uint32_t k_cubic_steps= 2048;

        void fit(const float c[], const float d[], const int32_t s[], uint8_t n)
        {
            // the curve vel plays: moved to end on the whole steps
            float landed[k_max_actuators];
            for (uint8_t m = 0; m < n; m++)
                landed[m]= (float)s[m] - c[m] - d[m];
            path_steps= (uint32_t)(peak_rate(landed, c, d, n) / 0.999F) + 1;
            int64_t len= path_steps, half= len * (len - 1) / 2;
            int64_t sixth= len <= (int64_t)k_cubic_steps ? len * (len - 1) * (len - 2) / 6 : 0;
            float n2= (float)len * (float)len;
            for (uint8_t m = 0; m < n; m++) {
                vel[m]= 0;
                acc[m]= 0;
                jrk[m]= 0;
                if(s[m] == 0)
                    continue;

                float sign= s[m] < 0 ? -1.0F : 1.0F;
                int64_t j= len <= (int64_t)k_cubic_steps
                               ? llroundf(sign * 6.0F * d[m] / (n2 * (float)len) * 4294967296.0F)
                               : 0;
                int64_t a= llroundf(sign * 2.0F * c[m] / n2 * 4294967296.0F) + j;
                int64_t v, tri= (len - 1) * (len - 2) / 2;
                for (uint8_t k = 0;; k++) {
                    int64_t whole= ((int64_t)labs(s[m]) << 32) - a * half - j * sixth;
                    v= (whole + len / 2) / len;
                    int64_t last= v + a * (len - 1) + j * tri;
                    if(len < 2 || (v >= 0 && last >= 0))
                        break;

                    if(k == 8) {
                        a= j= 0;
                    } else if(v < 0) {
                        a-= (-v * len + half - 1) / half;
                    } else {
                        a+= (-last * 2 + len - 2) / (len - 1);
                    }
                }
                // the rate's extremum between the ends must fit a step too
                if(j != 0) {
                    int64_t k= (j - 2 * a) / (2 * j);
                    if(k > 0 && k < len - 1) {
                        int64_t vk= v + a * k + j * (k * (k - 1) / 2);
                        if(vk < 0 || vk > 0xFFFFFFFFLL) {
                            a= j= 0;
                            v= (((int64_t)labs(s[m]) << 32) + len / 2) / len;
                        }
                    }
                }
                if(v > 0xFFFFFFFFLL)
                    v= 0xFFFFFFFFLL;
                vel[m]= (uint32_t)v;
                acc[m]= (int32_t)a;
                jrk[m]= (int32_t)j;
            }
        }

        uint32_t steps_event_count() const { return path_steps; }
        // steps per second
        float nominal_rate() const { return steps_event_count() * top_speed(1.0F) / millimeters; }


    public:
        std::array<uint32_t, k_max_actuators> steps; // Number of steps for each axis for this block
        uint32_t vel[k_max_actuators];   // each motor's steps per path step, share_of
        int32_t acc[k_max_actuators];    // vel's change per path step, 0.32
        int32_t jrk[k_max_actuators];    // acc's change per path step, 0.32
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
