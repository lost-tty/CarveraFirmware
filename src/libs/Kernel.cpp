/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "libs/Kernel.h"
#include "libs/Module.h"
#include "ConfigTable.h"
#include "ConfigStore.h"
#include <mri.h>

#include "libs/StepTicker.h"
#include "libs/DeferredWake.h"
#include "libs/Watchdog.h"
#include "modules/robot/MachineTask.h"
#include "modules/communication/SerialConsole.h"
#include "modules/robot/Planner.h"
#include "modules/robot/Conveyor.h"
#include "modules/tools/endstops/Endstops.h"
#include "Persist.h"
#include "mbed.h"

#define KERNEL_CONFIG(X) \
    X(float, base_stepping_frequency, "base_stepping_frequency", 100000.0f) \
    X(float, microseconds_per_step_pulse, "microseconds_per_step_pulse", 1.0f) \
    X(float, jog_brake_limit, "jog_brake_limit", 2.0f) \
    X(bool, leds_disable, "leds_disable", false) \
    X(bool, enable_feed_hold, "enable_feed_hold", true)
CONFIG_STRUCT(KernelConfig, KERNEL_CONFIG);
CONFIG_KEYS(kernel_config_keys, KernelConfig, KERNEL_CONFIG);
static void kernel_config_changed(const ConfigTable::Group *, const void *c)
{
    THEKERNEL->configure(c);
}
CONFIG_GROUPS(kernel_config_groups,
    CFG_GROUP("", kernel_config_keys, KernelConfig, kernel_config_changed));

// Step timing is fixed in init(); only these settings change at runtime.
void Kernel::configure(const void *cfg)
{
    const KernelConfig &c = *(const KernelConfig *)cfg;
    this->enable_feed_hold = c.enable_feed_hold;
    step_ticker.set_jog_limit(c.jog_brake_limit);
    this->use_leds = !c.leds_disable;
}


void Kernel::init()
{
    feed_hold = false;
    enable_feed_hold = false;
    bad_mcu= true;
    laser_mode = false;
    vacuum_mode = false;
    sleeping = false;

    // a static, so config errors can be reported
    this->serial = &serial_console;

    // Built after the serial console so that config errors can be reported.
    ConfigStore::recover(ConfigStore::DEFAULT_PATH);
    ConfigTable::build(ConfigStore::source(ConfigStore::DEFAULT_PATH));
#ifdef CONFIG_XCHECK
    extern void config_xcheck_run();
    config_xcheck_run();
#endif

    // Configure UART depending on MRI config
    // Match up the SerialConsole to MRI UART. This makes it easy to use only one UART for both debug and actual commands.
    NVIC_SetPriorityGrouping(0);

    configure(ConfigTable::block(kernel_config_groups));

    this->add_module( this->serial );

    this->adc.init();

    // TODO : These should go into platform-specific files
    // LPC17xx-specific
    NVIC_SetPriorityGrouping(0);
    NVIC_SetPriority(TIMER0_IRQn, 2);
    NVIC_SetPriority(TIMER1_IRQn, 1);
    NVIC_SetPriority(TIMER2_IRQn, 4);
    NVIC_SetPriority(TIMER3_IRQn, 4);

    // Set other priorities lower than the timers
    NVIC_SetPriority(ADC_IRQn, 5);

    // NVIC_SetPriority shifts by the chip's bits, FreeRTOS compares the raw register
    NVIC_SetVector(RIT_IRQn, (uintptr_t)&RIT_IRQHandler);
    NVIC_SetPriority(RIT_IRQn, configMAX_SYSCALL_INTERRUPT_PRIORITY >> (8 - __NVIC_PRIO_BITS));
    NVIC_EnableIRQ(RIT_IRQn);

    // If MRI is enabled
    if( MRI_ENABLE ) {
        if( NVIC_GetPriority(UART0_IRQn) > 0 ) { NVIC_SetPriority(UART0_IRQn, 5); }
        if( NVIC_GetPriority(UART1_IRQn) > 0 ) { NVIC_SetPriority(UART1_IRQn, 5); }
        if( NVIC_GetPriority(UART2_IRQn) > 0 ) { NVIC_SetPriority(UART2_IRQn, 5); }
        if( NVIC_GetPriority(UART3_IRQn) > 0 ) { NVIC_SetPriority(UART3_IRQn, 5); }
    } else {
        NVIC_SetPriority(UART0_IRQn, 5);
        NVIC_SetPriority(UART1_IRQn, 5);
        NVIC_SetPriority(UART2_IRQn, 5);
        NVIC_SetPriority(UART3_IRQn, 5);
    }

    // Configure the step ticker
    const KernelConfig &kc = ConfigTable::config<KernelConfig>(kernel_config_groups);
    this->base_stepping_frequency = kc.base_stepping_frequency;
    float microseconds_per_step_pulse = kc.microseconds_per_step_pulse;

    // Configure the step ticker
    step_ticker.init();
    step_ticker.set_frequency(this->base_stepping_frequency);
    step_ticker.set_unstep_time(microseconds_per_step_pulse);

    this->i2c.frequency(200000);

    persist.init(&this->i2c);

    this->planner.init();
}

// some boards don't have leds.. TOO BAD!

// get current state
uint8_t Kernel::get_state()
{
    bool homing = endstops.is_homing();
    uint8_t jf = job_flags;
    if (sleeping && (!machine_task.is_halted() || machine_task.halt_reason() == MANUAL)) {
        return SLEEP;
    } else if (machine_task.is_halted()) {
        return ALARM;
    } else if (homing) {
        return HOME;
    } else if (feed_hold) {
        return HOLD;
    } else if (machine_task.is_jogging()) {
        return JOG;
    } else if ((jf & JOB_PAUSED) && THECONVEYOR.fence_settled() && THECONVEYOR.fence_reached()
               && (THECONVEYOR.fenced().any || machine_task.idle())) {
        return SUSPEND;
    } else if (THECONVEYOR.is_idle() && !(jf & JOB_RUNNING)) {
        return IDLE;
    } else {
        return RUN;
    }
}

// Add a module to Kernel. We don't actually hold a list of modules we just call its on_module_loaded
void Kernel::add_module(Module* module)
{
    module->on_module_loaded();
}

Kernel::Service *Kernel::io_services = nullptr;
Kernel::Service *Kernel::main_services = nullptr;

static void append_service(Kernel::Service *&head, Kernel::Service &slot, void (*fn)(void *), void *ctx)
{
    slot.fn = fn;
    slot.ctx = ctx;
    Kernel::Service **tail = &head;
    while (*tail != nullptr) {
        if (*tail == &slot)
            return;
        tail = &(*tail)->next;
    }
    slot.next = nullptr;
    *tail = &slot;
}

void Kernel::add_io_service(Service &slot, void (*fn)(void *), void *ctx)
{
    append_service(io_services, slot, fn, ctx);
}

void Kernel::add_main_service(Service &slot, void (*fn)(void *), void *ctx)
{
    append_service(main_services, slot, fn, ctx);
}

void Kernel::serve_io()
{
    watchdog.alive();
    for (Service *s = io_services; s != nullptr; s = s->next)
        s->fn(s->ctx);
}

void Kernel::serve_main()
{
    machine_task.trace();
    serve_io();
    for (Service *s = main_services; s != nullptr; s = s->next)
        s->fn(s->ctx);
}

