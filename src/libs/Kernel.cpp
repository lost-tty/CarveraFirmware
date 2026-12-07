/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "libs/Kernel.h"
#include "libs/Module.h"
#include "libs/Killable.h"
#include "libs/nuts_bolts.h"
#include "ConfigTable.h"
#include "libs/StreamOutputPool.h"
#include <mri.h>
#include "checksumm.h"

#include "libs/StepTicker.h"
#include "libs/DeferredWake.h"
#include "libs/Watchdog.h"
#include "modules/robot/MachineTask.h"
#include "modules/utils/script/Program.h"
#include "modules/communication/GcodeDispatch.h"
#include "modules/communication/SerialConsole.h"
#include "modules/communication/WirelessProbe.h"
#include "modules/robot/Planner.h"
#include "modules/robot/Conveyor.h"
#include "modules/tools/zprobe/ZProbe.h"
#include "modules/tools/laser/Laser.h"
#include "modules/tools/spindle/SpindleControl.h"
#include "modules/utils/player/Player.h"
#include "modules/tools/endstops/Endstops.h"
#include "modules/utils/mainbutton/MainButton.h"
#include "modules/tools/atc/ATCHandler.h"
#include "modules/utils/wifi/WifiProvider.h"
#include "modules/communication/usb/UsbHost.h"
#include "modules/communication/ConsoleWatch.h"
#include "Persist.h"
#include "modules/robot/Robot.h"
#include "StepperMotor.h"
#include "BaseSolution.h"
#include "SimpleShell.h"
#include "TemperatureControlPublicAccess.h"
#include "TemperatureControlPool.h"
#include "LaserPublicAccess.h"
#include "ATCHandlerPublicAccess.h"
#include "PlayerPublicAccess.h"
#include "SpindlePublicAccess.h"
#include "SwitchPublicAccess.h"
#include "SwitchPool.h"
#include "mbed.h"
#include "utils.h"

#ifndef NO_TOOLS_LASER
#include "Laser.h"
#endif

#include <malloc.h>
#include <cstdarg>
#include <cstdio>
#include <array>
#include <string>
#include "Kernel.h"

#define laser_checksum CHECKSUM("laser")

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
    ConfigTable::build("/sd/config.txt");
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
    } else if (program.paused() && !program.loaded()) {
        return SUSPEND;
    } else if (THECONVEYOR.is_idle() && !program.running()) {
        return IDLE;
    } else {
        return RUN;
    }
}

namespace {

// Appends to the kernel's report buffer; a field that no longer fits is cut, the end always fits
struct Report {
    char *buf;
    size_t n;

    explicit Report(char *b) : buf(b), n(0) {}

    void put(const char *format, ...) __attribute__((format(printf, 2, 3)))
    {
        size_t room= Kernel::k_report_size - k_end - n;
        va_list args;
        va_start(args, format);
        int w= vsnprintf(buf + n, room, format, args);
        va_end(args);
        if(w > 0)
            n+= (size_t)w < room ? (size_t)w : room - 1;
    }

    const char *end(const char *close, size_t &len)
    {
        while(*close)
            buf[n++]= *close++;
        buf[n]= '\0';
        len= n;
        return buf;
    }

    // the closing pair and the terminator
    static const size_t k_end= 3;
};

// rotary axes have no WCS offset, so MPos and WPos carry the same values for them
void put_rotary(Report &r)
{
#if MAX_ROBOT_ACTUATORS > 3
    for (int i = A_AXIS; i < THEROBOT.get_number_registered_motors(); ++i)
        r.put(",%1.4f", THEROBOT.motor_position(i));
#endif
}

}

// a GRBL-like status report, for ?
const char *Kernel::get_query_string(size_t &len)
{
    Report r(report);
    bool ok = false;

    uint8_t state = this->get_state();
    bool running = state == RUN || state == HOME || state == JOG;
    r.put("<%s", state_name(state));

    // at rest the milestone is the position; in motion, held or paused only the actuators know
    float mpos[3];
    if(THECONVEYOR.is_idle()) {
        Robot::wcs_t m = THEROBOT.get_axis_position();
        mpos[0] = std::get<X_AXIS>(m); mpos[1] = std::get<Y_AXIS>(m); mpos[2] = std::get<Z_AXIS>(m);
    } else {
        THEROBOT.get_real_machine_position(mpos);
    }

    // machine position
    r.put("|MPos:%1.4f,%1.4f,%1.4f", THEROBOT.from_millimeters(mpos[0]),
          THEROBOT.from_millimeters(mpos[1]), THEROBOT.from_millimeters(mpos[2]));
    put_rotary(r);

    // work space position
    Robot::wcs_t pos = THEROBOT.mcs2wcs(mpos);
    r.put("|WPos:%1.4f,%1.4f,%1.4f", THEROBOT.from_millimeters(std::get<X_AXIS>(pos)),
          THEROBOT.from_millimeters(std::get<Y_AXIS>(pos)),
          THEROBOT.from_millimeters(std::get<Z_AXIS>(pos)));
    put_rotary(r);
    float wcs_rot = THEROBOT.get_current_wcs_rotation();
    if (wcs_rot != 0.0F) {
        r.put("|R:%1.4f", wcs_rot);
    }
    Robot::wcs_t g92 = THEROBOT.get_g92_offset();
    if (std::get<X_AXIS>(g92) != 0.0F || std::get<Y_AXIS>(g92) != 0.0F || std::get<Z_AXIS>(g92) != 0.0F) {
        r.put("|G52:%1.4f,%1.4f,%1.4f",
              THEROBOT.from_millimeters(-std::get<X_AXIS>(g92)) + 0.0F,
              THEROBOT.from_millimeters(-std::get<Y_AXIS>(g92)) + 0.0F,
              THEROBOT.from_millimeters(-std::get<Z_AXIS>(g92)) + 0.0F);
    }

    // current feedrate and requested fr and override
    uint8_t modal= gcode_dispatch.get_modal_command();
    float fr= running ? THEROBOT.from_millimeters(THECONVEYOR.get_current_feedrate()*60.0F) : 0;
    float frr= (THEROBOT.is_inverse_time_mode() && modal != 0)
        ? (running ? THEROBOT.from_millimeters(THECONVEYOR.get_nominal_feedrate()*60.0F) : 0.0F)
        : THEROBOT.from_millimeters(THEROBOT.get_feed_rate(modal));
    float fro= THECONVEYOR.feed_factor() * 100.0F;
    r.put("|F:%1.1f,%1.1f,%1.1f", fr, frr, fro);

    // current spindle rpm and request rpm and override
    struct spindle_status ss;
    if (spindle_control != nullptr) {
        spindle_control->get_status(&ss);
        r.put("|S:%1.1f,%1.1f,%1.1f,%d", ss.current_rpm, ss.target_rpm, ss.factor,
              int(this->get_vacuum_mode()));
    }

    // get spindle temperature
    struct pad_temperature temp;
    ok = TemperatureControlPool::get_temperature(spindle_temperature_checksum, &temp);
	if (ok) {
        r.put(",%1.1f", temp.current_temperature);
	}

    // current tool number and tool offset
    struct tool_status tool;
    if (atc_handler.get_tool_status(&tool)) {
        r.put("|T:%d,%1.3f", tool.active_tool, tool.tool_offset);
    }

    // wireless probe current voltage
    float wp_voltage;
    wp_voltage = wireless_probe.get_voltage();
    if (ok) {
        r.put("|W:%1.2f", wp_voltage);
    }

    // current Laser power and override
    struct laser_status ls;
	laser.get_status(&ls);
	r.put("|L:%d, %d, %d, %1.1f,%1.1f", int(ls.mode), int(ls.state), int(ls.testing), ls.power,
	      ls.scale);

    // current running file info
	struct pad_progress p;
	if (player.get_progress(p)) {
		r.put("|P:%lu,%d,%lu,1", p.played_lines, p.percent_complete, p.elapsed_secs);
	}

    // if doing atc
    if (atc_handler.state() != 0) {
        r.put("|A:%d", atc_handler.state());
    }

    // if auto leveling is active
    if (THEROBOT.is_compensating()) {
        r.put("|O:%1.3f", THEROBOT.get_max_delta());
    }

    // if halted
    if (machine_task.is_halted()) {
        r.put("|H:%d", machine_task.halt_reason());
    }

    return r.end(">\n", len);
}

// return a Diagnose string
const char *Kernel::get_diagnose_string(size_t &len)
{
    Report r(report);
    bool ok = false;

    r.put("{");

    // get spindle state
    struct spindle_status ss;
    if (spindle_control != nullptr) {
        spindle_control->get_status(&ss);
        r.put("S:%d,%d", (int)ss.state, (int)ss.target_rpm);
    }

    // get laser state
    struct laser_status ls;
    laser.get_status(&ls);
    r.put("|L:%d,%d", (int)ls.state, (int)ls.power);

    // get switchs state
    struct pad_switch pad;
    ok = SwitchPool::get_state(get_checksum("vacuum"), &pad);
    if (ok) {
        r.put("|V:%d,%d", (int)pad.state, (int)pad.value);
    }
    ok = SwitchPool::get_state(get_checksum("spindlefan"), &pad);
    if (ok) {
        r.put("|F:%d,%d", (int)pad.state, (int)pad.value);
    }
    ok = SwitchPool::get_state(get_checksum("light"), &pad);
    if (ok) {
        r.put("|G:%d", (int)pad.state);
    }
    // beep, extend in, extend out state, extend out value (Controller >= 0.9.13 layout)
    ok = SwitchPool::get_state(get_checksum("extend"), &pad);
    if (!ok) { pad.state = false; pad.value = 0; }
    r.put(",0,0,%d,%d", (int)pad.state, (int)pad.value);
    ok = SwitchPool::get_state(get_checksum("toolsensor"), &pad);
    if (ok) {
        r.put("|T:%d", (int)pad.state);
    }
    ok = SwitchPool::get_state(get_checksum("air"), &pad);
    if (ok) {
        r.put("|R:%d", (int)pad.state);
    }
    ok = SwitchPool::get_state(get_checksum("probecharger"), &pad);
    if (ok) {
        r.put("|C:%d", (int)pad.state);
    }

    // get states
    char data[11] = {};
    endstops.get_endstop_states(data);
    r.put("|E:%d,%d,%d,%d,%d,%d", data[0], data[1], data[2], data[3], data[4], data[5]);

    // get probe and calibrate states
    data[6] = (char)zprobe.getProbeStatus();
    data[7] = (char)zprobe.getCalibrateStatus();
    r.put("|P:%d,%d", data[6], data[7]);

    // get atc endstop and tool senser states
    atc_handler.get_pin_status(&data[8]);
    r.put("|A:%d,%d", data[8], data[9]);

    // get e-stop states
    data[10] = (char)mainbutton.e_stop_state();
    r.put("|I:%d", data[10]);

    return r.end("}\n", len);
}

void Kernel::send_query(StreamOutput *to, uint8_t type)
{
    size_t n;
    const char *s = get_query_string(n);
    to->send(type, s, n);
}

void Kernel::send_diagnose(StreamOutput *to, uint8_t type)
{
    size_t n;
    const char *s = get_diagnose_string(n);
    to->send(type, s, n);
}

// Add a module to Kernel. We don't actually hold a list of modules we just call its on_module_loaded
void Kernel::add_module(Module* module)
{
    module->on_module_loaded();
}

void Kernel::serve_io()
{
    watchdog.alive();
    serial->service();
    usb_host.service();
    wifi_provider.service();
    wireless_probe.service();
    simpleshell.service_transfer();
}

void Kernel::serve_main()
{
    machine_task.trace();
    serve_io();
    console_watch.service();
}

