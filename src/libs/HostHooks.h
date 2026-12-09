#pragma once

// In-process RTOS host wakeup/backpressure hooks (implemented in MachineExec.cpp).
// Kept out of MachineExec.h so the host<->machine boundary stays wire-ready.
void set_host_hooks(void (*wake)(), bool (*should_park)());
void notify_host();
bool host_should_park();
