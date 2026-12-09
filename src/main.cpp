/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "libs/StepTicker.h"
#include "libs/Adc.h"
#include "libs/DeferredWake.h"
#include "libs/Persist.h"
#include "libs/MainWake.h"
#include "modules/robot/Planner.h"
#include "I2C.h"
#include "modules/utils/simpleshell/FileTransfer.h"

#include "modules/tools/laser/Laser.h"
#include "modules/tools/ToolHead.h"
#include "modules/tools/spindle/SpindleMaker.h"
#include "modules/tools/temperaturecontrol/TemperatureControlPool.h"
#include "modules/tools/endstops/Endstops.h"
#include "modules/tools/zprobe/ZProbe.h"
#include "modules/tools/switch/SwitchPool.h"
#include "modules/tools/atc/ATCHandler.h"
#include "modules/utils/script/Program.h"
#include "modules/utils/script/MacroFS.h"
#include "modules/utils/wifi/WifiProvider.h"
#include "modules/utils/webserver/WebServer.h"
#include "modules/robot/Conveyor.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Robot.h"
#include "modules/utils/simpleshell/SimpleShell.h"
#include "modules/utils/player/Player.h"
#include "modules/utils/mainbutton/MainButton.h"
#include "modules/communication/GcodeDispatch.h"
#include "modules/communication/WirelessProbe.h"
#include "modules/communication/usb/UsbHost.h"
#include "modules/communication/ConsoleWatch.h"
#include "modules/communication/SerialConsole.h"
#include "checksumm.h"
#include "ConfigTable.h"
#include "ConfigStore.h"
#include "Robot.h"

// FreeRTOS
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

#include <mri.h>

// #include "libs/ChaNFSSD/SDFileSystem.h"
#include "libs/nuts_bolts.h"
#include "libs/utils.h"

// Debug
#include "libs/SerialMessage.h"

//#include "libs/USBDevice/SDCard/SDCard.h"
#include "libs/USBDevice/SDCard/SDFileSystem.h"
// #include "libs/USBDevice/USBSerial/USBSerial.h"
// #include "libs/USBDevice/DFU.h"
#include "libs/SDFAT.h"
#include "Logging.h"

#include "libs/Watchdog.h"

#include "version.h"
#include "PlayerTask.h"

// disable MSD
#define DISABLEMSD
#define second_usb_serial_enable_checksum  CHECKSUM("second_usb_serial_enable")

#define MAIN_CONFIG(X) \
    X(float, watchdog_timeout, "watchdog_timeout", 30.0f) \
    X(float, base_stepping_frequency, "base_stepping_frequency", 100000.0f) \
    X(float, microseconds_per_step_pulse, "microseconds_per_step_pulse", 1.0f) \
    X(float, jog_brake_limit, "jog_brake_limit", 2.0f) \
    X(bool, leds_disable, "leds_disable", false) \
    X(bool, enable_feed_hold, "enable_feed_hold", true)
CONFIG_STRUCT(MainConfig, MAIN_CONFIG);
CONFIG_KEYS(main_config_keys, MainConfig, MAIN_CONFIG);
volatile bool use_leds = true;
static void main_config_changed(const ConfigTable::Group *, const void *cfg)
{
    const MainConfig &c = *(const MainConfig *)cfg;
    machine_task.set_feed_hold_enabled(c.enable_feed_hold);
    step_ticker.set_jog_limit(c.jog_brake_limit);
    use_leds = !c.leds_disable;
}
CONFIG_GROUPS(main_config_groups,
    CFG_GROUP("", main_config_keys, MainConfig, main_config_changed));


extern "C" void vPortSVCHandler(void);
extern "C" void xPortPendSVHandler(void);
extern "C" void xPortSysTickHandler(void);

#if (configSUPPORT_STATIC_ALLOCATION == 1)

// Static allocation for the Idle Task
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

// Static allocation for the Timer Task
#if (configUSE_TIMERS == 1)
static StaticTask_t xTimerTaskTCBBuffer;
static StackType_t xTimerStack[configTIMER_TASK_STACK_DEPTH];
#endif

extern "C" {

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer,
                                    StackType_t **ppxIdleTaskStackBuffer,
                                    uint32_t *pulIdleTaskStackSize ) {
    *ppxIdleTaskTCBBuffer   = &xIdleTaskTCBBuffer;
    *ppxIdleTaskStackBuffer = xIdleStack;
    *pulIdleTaskStackSize   = configMINIMAL_STACK_SIZE;
}

#if (configUSE_TIMERS == 1)

void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer,
                                     StackType_t **ppxTimerTaskStackBuffer,
                                     uint32_t *pulTimerTaskStackSize ) {
    *ppxTimerTaskTCBBuffer   = &xTimerTaskTCBBuffer;
    *ppxTimerTaskStackBuffer = xTimerStack;
    *pulTimerTaskStackSize   = configTIMER_TASK_STACK_DEPTH;
}

#endif // configUSE_TIMERS

} // extern "C"

#endif // configSUPPORT_STATIC_ALLOCATION

SDFileSystem sd (P0_18, P0_17, P0_15, P0_16, 12000000);

// in the AHB SRAM, for DMA
SDFAT mounter("sd", &sd);

GPIO leds[4] = {
    GPIO(P4_29),
    GPIO(P4_28),
	GPIO(P0_4),
    GPIO(P1_17)
};

Watchdog watchdog (10000, WDT_RESET);  // 10 seconds default, WDT_RESET
SerialConsole serial_console(P2_8, P2_9, DEFAULT_SERIAL_BAUD_RATE);
Planner planner;
StepTicker step_ticker;
Adc adc;
Conveyor THECONVEYOR;
Robot THEROBOT;
GcodeDispatch gcode_dispatch;
SimpleShell simpleshell;
WifiProvider wifi_provider;
WebServer web_server(&wifi_provider);

Player player;
WirelessProbe wireless_probe;
MainButton mainbutton;
ATCHandler atc_handler;
Program program;
extern const char _binary_macros_cpio_start[], _binary_macros_cpio_end[];
MacroFS macro_fs(_binary_macros_cpio_start, _binary_macros_cpio_end);
Endstops endstops;
Laser laser;
// the pools keep the M code slots they register, so they outlive the registry
SwitchPool switch_pool;
TemperatureControlPool temperature_control_pool;
ZProbe zprobe;
UsbHost usb_host;
ConsoleWatch console_watch;

serial_t console;

static void board_init()
{
    const MainConfig &mc = ConfigTable::config<MainConfig>(main_config_groups);
    main_config_changed(nullptr, &mc);

    adc.init();

    // LPC17xx-specific interrupt priorities
    NVIC_SetPriorityGrouping(0);
    NVIC_SetPriority(TIMER0_IRQn, 2);
    NVIC_SetPriority(TIMER1_IRQn, 1);
    NVIC_SetPriority(TIMER2_IRQn, 4);
    NVIC_SetPriority(TIMER3_IRQn, 4);
    NVIC_SetPriority(ADC_IRQn, 5);

    // NVIC_SetPriority shifts by the chip's bits, FreeRTOS compares the raw register
    NVIC_SetVector(RIT_IRQn, (uintptr_t)&RIT_IRQHandler);
    NVIC_SetPriority(RIT_IRQn, configMAX_SYSCALL_INTERRUPT_PRIORITY >> (8 - __NVIC_PRIO_BITS));
    NVIC_EnableIRQ(RIT_IRQn);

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

    step_ticker.init();
    step_ticker.set_frequency(mc.base_stepping_frequency);
    step_ticker.set_unstep_time(mc.microseconds_per_step_pulse);

    static mbed::I2C i2c(P0_27, P0_28);
    i2c.frequency(200000);
    persist.init(&i2c);

    planner.init();
}

void init() {
    // Default pins to low status
    for (int i = 0; i < 4; i++){
        leds[i].output();
        leds[i]= 0;
    }

    ConfigStore::recover(ConfigStore::DEFAULT_PATH);
    ConfigTable::build(ConfigStore::source(ConfigStore::DEFAULT_PATH));

    board_init();
    serial_console.on_module_loaded();

    THECONVEYOR.init();
    THECONVEYOR.on_module_loaded();

    gcode_dispatch.init();
    gcode_dispatch.on_module_loaded();

    THEROBOT.init();
    THEROBOT.on_module_loaded();

    simpleshell.on_module_loaded();

    printk("Smoothie Running @%luMHz\r\n", (unsigned long)(SystemCoreClock / 1000000));
    printk("version = %s\n", VERSION);

    bool sdok = (sd.disk_initialize() == 0);
    if(!sdok) printk("SDCard failed to initialize\r\n");

    #ifdef NONETWORK
        printk("NETWORK is disabled\r\n");
    #endif

    // Create and add main modules
    player.on_module_loaded();
    console_watch.on_module_loaded();
    atc_handler.on_module_loaded();
    program.on_module_loaded();
    wireless_probe.on_module_loaded();
    usb_host.on_module_loaded();
    mainbutton.on_module_loaded();
    wifi_provider.on_module_loaded();
    web_server.on_module_loaded();

    // these modules can be completely disabled in the Makefile by adding to EXCLUDE_MODULES
    #ifndef NO_TOOLS_SWITCH
    switch_pool.load_tools();
    #endif

    // #ifndef NO_TOOLS_TEMPERATURECONTROL
    // Note order is important here must be after extruder so Tn as a parameter will get executed first
    temperature_control_pool.load_tools();

    // #endif
    #ifndef NO_TOOLS_ENDSTOPS
    endstops.on_module_loaded();
    #endif
    #ifndef NO_TOOLS_LASER
    laser.on_module_loaded();
    #endif
    tool_head.on_module_loaded();

    #ifndef NO_TOOLS_SPINDLE
    SpindleMaker sm;
    sm.load_spindle();
    #endif
    #ifndef NO_TOOLS_ZPROBE
    zprobe.on_module_loaded();
    #endif

    // 10 second watchdog timeout (or config as seconds)
    float t= ConfigTable::config<MainConfig>(main_config_groups).watchdog_timeout;
    if (t > 0.1F) {
        watchdog.configure(t * 1000000, WDT_RESET);
        watchdog.arm();
        // NOTE setting WDT_RESET with the current bootloader would leave it in DFU mode which would be suboptimal
        watchdog.on_module_loaded();
        printk("Watchdog enabled for %1.3f seconds\n", t);
    } else {
        printk("WARNING Watchdog is disabled\n");
    }

    // Every module has copied its runtime settings, so the config structs can be freed.
    ConfigTable::release();

    if(use_leds) {
        // set some leds to indicate status... led0 init done, led1 mainloop running, led2 idle loop running, led3 sdcard ok
        leds[0]= 1; // indicate we are done with init
        leds[3]= sdok?1:0; // 4th led indicates sdcard is available (TODO maye should indicate config was found)
    }

    // start the timers and interrupts
    THECONVEYOR.start(THEROBOT.get_number_registered_motors());
    
    step_ticker.start();
    machine_task.start();
}

// newlib's heap is shared by every task and its own lock hooks are empty. the scheduler, not
// the interrupts: malloc is too long to run with those off
extern "C" void __malloc_lock(struct _reent *)
{
    if(xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) vTaskSuspendAll();
}

extern "C" void __malloc_unlock(struct _reent *)
{
    if(xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) xTaskResumeAll();
}

extern "C" void vApplicationIdleHook(void)
{
    __WFI();
}

// no printf: this can run on the 512 byte main stack with interrupts off, and vfprintf
// needs more than that. the file and line are in the registers for the debugger to read
extern "C" void vAssertCalled(const char *file, int line) {
    volatile const char *f= file;
    volatile int l= line;
    (void)f; (void)l;
    __debugbreak();
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    /* Log or print the overflow information */
    printk("Stack overflow detected in task: %s\n", pcTaskName);

    /* Trigger MRI abort */
    abort();
}

void vTaskMainLoop(void *pvParameters) {
    main_wake_init(xTaskGetCurrentTaskHandle());
    watchdog.watch(xTaskGetCurrentTaskHandle());
    init();

    player_task.start();

    printk("Mainloop started\n");

    while (true) {
        if(use_leds) {
            // flash led 2 to show we are alive
            leds[1]= (xTaskGetTickCount() & 0x1000) ? 1 : 0;
        }

        machine_task.trace();
        watchdog.alive();
        serial_console.service();
        file_transfer.service();
        wireless_probe.service();
        usb_host.service();
        wifi_provider.service();
        console_watch.service();
        wait_main(pdMS_TO_TICKS(1000));
    }
}

#ifndef MAINLOOP_STACK_SIZE
#define MAINLOOP_STACK_SIZE 576
#endif

StackType_t mainLoopStackBuffer[MAINLOOP_STACK_SIZE];
StaticTask_t mainLoopTaskBuffer;

int main() {
    serial_init(&console, P2_8, P2_9);
    serial_baud(&console, DEFAULT_SERIAL_BAUD_RATE);

    NVIC_SetVector(SVCall_IRQn, (uintptr_t)vPortSVCHandler);
    NVIC_SetVector(PendSV_IRQn, (uintptr_t)xPortPendSVHandler);
    NVIC_SetVector(SysTick_IRQn, (uintptr_t)xPortSysTickHandler);

    // Create a FreeRTOS task main loop
    xTaskCreateStatic(
        vTaskMainLoop,        // Task function
        "Main",               // Task name (for debugging)
        MAINLOOP_STACK_SIZE,  // Stack size (in words, not bytes)
        NULL,                 // Task parameters (none)
        1,                    // Task priority
        mainLoopStackBuffer,
        &mainLoopTaskBuffer
    );

    // Start the FreeRTOS scheduler
    vTaskStartScheduler();

    // The program should never reach this point
    // This is only reached if there is insufficient memory to start the scheduler
    abort();

    return 0;
}
