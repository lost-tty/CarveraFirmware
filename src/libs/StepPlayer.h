#pragma once

#include "Block.h"

#include <stdint.h>

// Per motor a 0.32 fraction: the motor steps when it carries
struct StepPlayer {
    uint32_t left[k_max_actuators];
    uint32_t frac[k_max_actuators];
    uint32_t vel[k_max_actuators];
    int32_t acc[k_max_actuators];
    int32_t jrk[k_max_actuators];
    uint32_t made{0}, total{0};

    void reset() { made= total= 0; }

    void start(const Block &b, uint8_t n)
    {
        for (uint8_t m = 0; m < n; m++) {
            left[m]= b.steps[m];
            vel[m]= b.vel[m];
            acc[m]= b.acc[m];
            jrk[m]= b.jrk[m];
            frac[m]= 0x80000000UL;   // half a step in
        }
        made= 0;
        total= b.path_steps;
    }

    bool tick()
    {
        if(made >= total)
            return false;

        ++made;
        return true;
    }

    bool motor(uint8_t m)
    {
        if(left[m] == 0)
            return false;

        uint32_t was= frac[m];
        frac[m]+= vel[m];
        vel[m]+= (uint32_t)acc[m];
        acc[m]+= jrk[m];
        if(frac[m] >= was)
            return false;

        --left[m];
        return true;
    }

    // Same as motor(m), plus exact Q0.16 crossing fraction u16 in [0, 65535] within the path step.
    bool motor(uint8_t m, uint32_t &u16)
    {
        if(left[m] == 0)
            return false;

        uint32_t was= frac[m];
        uint32_t v= vel[m];
        frac[m]+= v;
        vel[m]+= (uint32_t)acc[m];
        acc[m]+= jrk[m];
        if(frac[m] >= was)
            return false;

        --left[m];
        uint32_t rem= 0U - was;
        uint32_t lz= __builtin_clz(v);
        uint32_t den= ((v << lz) >> 16) + 1U;
        u16= (rem << lz) / den;
        return true;
    }
};
