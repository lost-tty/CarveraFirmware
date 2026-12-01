#include "Watchdog.h"
#include "Kernel.h"

#include <lpc17xx_wdt.h>

#include <mri.h>

#include "gpio.h"
extern GPIO leds[];

// TODO : comment this
// Basically, when stuff stop answering, reset, or enter MRI mode, or something
void Watchdog::arm() {
    WDT_Init(WDT_CLKSRC_IRC, (action == WDT_MRI)?WDT_MODE_INT_ONLY:WDT_MODE_RESET);
    WDT_Start(timeout);
    WDT_Feed();
    if(action == WDT_MRI) {
        // enable the interrupt
        NVIC_EnableIRQ(WDT_IRQn);
        NVIC_SetPriority(WDT_IRQn, 1);
    }
}

void Watchdog::feed()
{
    WDT_Feed();
}

void Watchdog::watch(TaskHandle_t task)
{
    if(n_watched < WATCHED)
        watched[n_watched++] = task;
}

void Watchdog::alive()
{
    TaskHandle_t me = xTaskGetCurrentTaskHandle();
    for(int i = 0; i < n_watched; i++) {
        if(watched[i] == me) {
            taskENTER_CRITICAL();
            alive_bits |= 1 << i;
            taskEXIT_CRITICAL();
        }
    }
}

void Watchdog::tick()
{
    uint8_t all = (1 << n_watched) - 1;
    taskENTER_CRITICAL();
    bool ready = alive_bits == all;
    if(ready)
        alive_bits = 0;
    taskEXIT_CRITICAL();
    if(!ready)
        return;

    feed();
}

void Watchdog::on_module_loaded()
{
    feed();
    feed_timer.start();
}


// when watchdog triggers, set a led pattern and enter MRI which turns everything off into a safe state
// TODO handle when MRI is disabled
extern "C" void WDT_IRQHandler(void)
{
    if(THEKERNEL->is_using_leds()) {
        // set led pattern to show we are in watchdog timeout
        leds[0]= 0;
        leds[1]= 1;
        leds[2]= 0;
        leds[3]= 1;
    }

    WDT_ClrTimeOutFlag(); // bootloader uses this flag to enter DFU mode
    WDT_Feed();
    __debugbreak();
}
