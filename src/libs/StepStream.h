/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include <stdint.h>

class StepStream
{
public:
    static const uint8_t k_add_shift = 8;
    static const uint16_t k_entries = 128;

    static const uint32_t k_mark = 0;

    struct Entry {
        uint32_t interval;
        uint32_t count;
        int32_t  add;
    };

    bool full() const { return next(head) == tail; }

    bool empty() const { return head == tail && left == 0; }
    uint16_t free_slots() const { return (uint16_t)(k_entries - 1 - used()); }
    uint16_t used() const { return (uint16_t)((head - tail + k_entries) % k_entries); }

    bool push(uint32_t interval, uint32_t count, int32_t add)
    {
        if(full()) {
            return false;
        }
        ring[head]= Entry{interval, count, add};
        if(count != k_mark) {
            pushed_ticks+= span(ring[head]);
            pushed_steps+= count;
        }
#if defined(__arm__)
        asm volatile("dmb" ::: "memory");
#else
        asm volatile("" ::: "memory");
#endif
        head= next(head);
        return true;
    }

    bool ready() const { return left != 0 || (!empty() && ring[tail].count != k_mark); }
    bool at_mark() const { return !empty() && left == 0 && ring[tail].count == k_mark; }
    uint32_t mark() const { return ring[tail].interval; }
    int32_t slope() const { return add; }
    int32_t mark_decel() const { return ring[tail].add; }
    void take_mark() { if(at_mark()) tail= next(tail); }

    bool push_mark(uint32_t move, int32_t decel) { return push(move, k_mark, decel); }

    uint32_t take()
    {
        if(left == 0 && !load()) {
            return 0;
        }

        int64_t t= (scaled + (1 << (k_add_shift - 1))) >> k_add_shift;
        uint32_t ticks= t > 1 ? (uint32_t)t : 1;
        scaled+= add;
        left--;
        // at the end of a run, use the total it was pushed with, so both counters stay in step
        played_ticks= left != 0 ? played_ticks + ticks : run_end;
        played_steps++;
        // after the step, not before the next one
        if(left == 0) {
            load();
        }
        return ticks;
    }

    bool load()
    {
        while(left == 0) {
            if(empty() || ring[tail].count == k_mark) {
                return false;
            }
            const Entry &e= ring[tail];
            scaled= (int64_t)e.interval << k_add_shift;
            add= e.add;
            left= e.count;
            run_end+= span(e);
            tail= next(tail);
        }
        return true;
    }

    void clear()
    {
        head= tail= 0;
        left= 0;
        pushed_ticks= played_ticks= run_end= 0;
        pushed_steps= played_steps= 0;
    }

    // valid while fewer than 2^31 ticks are queued; clamp if rounded steps slightly lead span()
    uint32_t ticks_queued() const
    {
        int32_t d= (int32_t)(pushed_ticks - played_ticks);
        return d > 0 ? (uint32_t)d : 0;
    }
    uint32_t queued_steps() const { return pushed_steps - played_steps; }


private:
    static uint16_t next(uint16_t i) { return (uint16_t)((i + 1) % k_entries); }

    static uint32_t span(const Entry &e)
    {
        int64_t mid= (int64_t)((uint64_t)e.interval << k_add_shift)
                   + ((int64_t)e.add * (int64_t)(e.count - 1)) / 2;
        if(mid < (1 << k_add_shift)) mid= 1 << k_add_shift;
        return (uint32_t)(((uint64_t)mid * e.count) >> k_add_shift);
    }


    Entry ring[k_entries];
    volatile uint16_t head{0};
    volatile uint16_t tail{0};

    int64_t scaled{0};
    int32_t add{0};
    uint32_t left{0};
    uint32_t run_end{0};   // value of played_ticks when the current run ends

    volatile uint32_t pushed_ticks{0}, pushed_steps{0};     // the producer writes these
    volatile uint32_t played_ticks{0}, played_steps{0};     // the interrupt writes these

};
