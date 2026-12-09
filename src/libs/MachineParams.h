#pragma once

// Machine-side named parameter registration table (implemented in MachineExec.cpp).
// Kept out of MachineExec.h so the host<->machine boundary stays pure value types.
struct MachineParam {
    const char *name;
    float (*get)(void *context);
    bool machine;
};

struct MachineParamTable {
    const MachineParam *rows;
    unsigned count;
    void *context;
    MachineParamTable *next;
};

void machine_add_params(MachineParamTable &slot, const MachineParam *rows, unsigned count,
                        void *context);

template<unsigned N>
inline void machine_add_params(MachineParamTable &slot, const MachineParam (&rows)[N], void *context)
{
    machine_add_params(slot, rows, N, context);
}

void machine_init_params();
