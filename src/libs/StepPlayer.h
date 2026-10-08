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
};
