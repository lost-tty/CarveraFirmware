/*
    This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
    Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
    Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
    You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "Laser.h"
#include "Module.h"
#include "Kernel.h"
#include "GcodeDispatch.h"
#include "SimpleShell.h"
#include "nuts_bolts.h"
#include "ConfigTable.h"
#include "Logging.h"
#include "SerialMessage.h"
#include "Block.h"
#include "Robot.h"
#include "utils.h"
#include "Pin.h"
#include "Gcode.h"
#include "PwmOut.h" // mbed.h lib
#include "Conveyor.h"

#include "LaserPublicAccess.h"



#include <algorithm>

// laser_module_maximum_s_value belongs to Robot, which scales S.
#define LASER_CONFIG(X) \
    X(bool,  enable,            "laser_module_enable",          true) \
    X(pin,   pin,               "laser_module_pin",             "2.12") \
    X(pin,   pwm_pin,           "laser_module_pwm_pin",         "2.4") \
    X(pin,   ttl_pin,           "laser_module_ttl_pin",         "nc") \
    X(int,   pwm_period,        "laser_module_pwm_period",      20) \
    X(float, test_power,        "laser_module_test_power",      0.01f) \
    X(float, maximum_power,     "laser_module_maximum_power",   1.0f) \
    X(float, minimum_power,     "laser_module_minimum_power",   0.0f)
CONFIG_STRUCT(LaserConfig, LASER_CONFIG);
CONFIG_KEYS(laser_config_keys, LaserConfig, LASER_CONFIG);
extern Laser laser;
static void laser_config_changed(const ConfigTable::Group *, const void *c)
{
    laser.configure(c);
}
CONFIG_GROUPS(laser_config_groups,
    CFG_GROUP("", laser_config_keys, LaserConfig, laser_config_changed));

void Laser::configure(const void *cfg)
{
    const LaserConfig &c = *(const LaserConfig *)cfg;
    this->test_power = c.test_power;
    this->maximum_power = c.maximum_power;
    this->minimum_power = c.minimum_power;
}


void Laser::on_module_loaded()
{
    laser_on = false;
    scale = 1;
    testing = false;

    const LaserConfig &laser_config = ConfigTable::config<LaserConfig>(laser_config_groups);
    configure(&laser_config);
    if( !laser_config.enable ) {
        return;
    }

    uint32_t period = laser_config.pwm_period;
    if(period < 1 || period > 1000000) {
        printk("ERROR: laser_module_pwm_period %lu out of range, laser disabled\n", period);
        return;
    }

    // Get smoothie-style pin from config
    this->laser_pin = new Pin();
    this->laser_pin->from_spec(laser_config.pin)->as_output();
    if (!this->laser_pin->connected()) {
        delete this->laser_pin;
        this->laser_pin= nullptr;
        return;
	}

	Pin *dummy_pin = new Pin();
	dummy_pin->from_spec(laser_config.pwm_pin)->as_output();
    pwm_pin = dummy_pin->hardware_pwm();
    if (pwm_pin == NULL) {
        printk("Error: Laser cannot use P%d.%d (P2.0 - P2.5, P1.18, P1.20, P1.21, P1.23, P1.24, P1.26, P3.25, P3.26 only). Laser module disabled.\n", dummy_pin->port_number, dummy_pin->pin);
        delete dummy_pin;
        return;
    }


    this->pwm_inverting = dummy_pin->is_inverting();

    delete dummy_pin;
    dummy_pin = NULL;

    // TTL settings
    this->ttl_pin = new Pin();
    ttl_pin->from_spec(laser_config.ttl_pin)->as_output();
    this->ttl_used = ttl_pin->connected();
    this->ttl_inverting = ttl_pin->is_inverting();
    if (ttl_used) {
        ttl_pin->set(0);
    } else {
        delete ttl_pin;
        ttl_pin = NULL;
    }

    this->pwm_pin->period_us(period);
    this->pwm_pin->write(this->pwm_inverting ? 1 : 0);

    set_laser_power(0);

    //register for events
    ADD_MCODE(m321, 321, BARRIER, Laser::enter_laser_mode);
    ADD_MCODE(m322, 322, BARRIER, Laser::enter_cnc_mode);
    ADD_MCODE(m323, 323, IMMEDIATE, Laser::test_mode_on);
    ADD_MCODE(m324, 324, IMMEDIATE, Laser::test_mode_off);
    ADD_MCODE(m325, 325, BESIDE_JOB, Laser::set_scale);
    static const SimpleShell::Command k_cmds[] = {
        { "laser", &Laser::shell, "laser on|off|status|test - laser mode", SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_slot, k_cmds, this);

    // no point in updating the power more than the PWM frequency, but not faster than 1KHz
    uint32_t tick_hz = std::min<uint32_t>(1000, std::max<uint32_t>(1, 1000000 / period));
    ms_per_tick = 1000 / tick_hz;
    laser_power_timer.setFrequency(tick_hz);
	laser_power_timer.start();
    // THEKERNEL->attach_periodic_timer(std::min(4000UL, 1000000 / period), this, &Laser::set_proportional_power);
    // THEKERNEL->attach_periodic_timer(1, this, &Laser::set_proportional_power);

}

const SimpleShell::Sub<Laser> Laser::SUBS[] = {
    {"on",     &Laser::sub_on,     "laser mode on"},
    {"off",    &Laser::sub_off,    "laser mode off, back to CNC"},
    {"status", &Laser::sub_status, "is laser mode on"},
    {"test",   &Laser::sub_test,   "fire at the test power, laser mode only"},
    {nullptr, nullptr, nullptr},
};

void Laser::shell(void *self, const char *cmd, std::string args, StreamOutput *stream)
{
    SimpleShell::dispatch(static_cast<Laser *>(self), SUBS, cmd, args, stream);
}

void Laser::sub_on(std::string, StreamOutput *)
{
    laser_mode.store(true, std::memory_order_relaxed);
    laser_pin->set(true);
    printk("turning laser mode on\n");
}

void Laser::sub_off(std::string, StreamOutput *)
{
    laser_mode.store(false, std::memory_order_relaxed);
    laser_pin->set(false);
    testing = false;
    set_laser_power(0);
    printk("turning laser mode off and return to CNC mode\n");
}

void Laser::sub_status(std::string, StreamOutput *)
{
    printk("laser mode state: %s\n", is_laser_mode() ? "on" : "off");
}

void Laser::sub_test(std::string, StreamOutput *stream)
{
    if(is_laser_mode()) testing = true;
    else stream->printf("error:not in laser mode\n");
}

// returns instance
void Laser::kill()
{
    if(pwm_pin != nullptr) pwm_pin->write(this->pwm_inverting ? 1 : 0);
    if(ttl_used) ttl_pin->set(false);
    if(laser_pin != nullptr) laser_pin->set(false);
}

void Laser::get_status(struct laser_status *t)
{
    t->mode = is_laser_mode();
    t->state = this->laser_on;
    t->testing = this->testing;
    float p = pwm_pin->read();
    t->power = (this->pwm_inverting ? 1 - p : p) * 100;
    t->scale = this->scale * 100;
}


void Laser::start(Gcode *gcode)
{
    if(gcode->has_letter('S')) THEROBOT.set_s_value(gcode->get_value('S'));
    this->laser_on = true;
    this->testing = false;
}

void Laser::stop(Gcode *gcode)
{
    this->laser_on = false;
    this->testing = false;
}

// M321: into laser mode. The laser_on script empties the spindle and moves the Z origin.
void Laser::enter_laser_mode(Gcode *gcode)
{
    if(is_laser_mode()) return;
    laser_mode.store(true, std::memory_order_relaxed);
    this->laser_pin->set(true);
    printk("turning laser mode on\n");
}

void Laser::enter_cnc_mode(Gcode *gcode)
{
    laser_mode.store(false, std::memory_order_relaxed);
    this->laser_pin->set(false);
    this->laser_on = false;
    this->testing = false;
    printk("turning laser mode off and return to CNC mode\n");
}

// M323, M324: test mode fires the laser without a move
void Laser::test_mode_on(Gcode *gcode)
{
    this->testing = true;
    printk("turning laser test mode on\n");
}

void Laser::test_mode_off(Gcode *gcode)
{
    this->testing = false;
    printk("turning laser test mode off\n");
}

// M325 S<percent>: scale every power the program asks for
void Laser::set_scale(Gcode *gcode)
{
    if(!gcode->has_letter('S')) {
        printk("Laser power scale at %6.2f %%\n", this->scale * 100.0F);
        return;
    }
    this->scale = gcode->get_value('S') / 100.0F;
}

// calculates the current speed ratio from the currently executing block
float Laser::current_speed_ratio(const Block *block) const
{
    // figure out the ratio of its speed, from 0 to 1 based on where it is on the trapezoid,
    // this is based on the fraction it is of the requested rate (nominal rate)
    float ratio = THEKERNEL->step_ticker.path_rate() / block->nominal_rate();

    return ratio;

    /*
    // find the primary moving actuator (the one with the most steps)
    size_t pm = block->move_axis;
    // figure out the ratio of its speed, from 0 to 1 based on where it is on the trapezoid,
    // this is based on the fraction it is of the requested rate (nominal rate)
    float ratio = block->get_trapezoid_rate(pm) / block->nominal_rate;

    return ratio;
    */

}

// get laser power for the currently executing block, returns false if nothing running or a G0
bool Laser::get_laser_power(float& power) const
{
    const Block *block = THEKERNEL->step_ticker.get_current_block();

    // Note to avoid a race condition where the block is being cleared we check the is_ready flag which gets cleared first,
    // as this is an interrupt if that flag is not clear then it cannot be cleared while this is running and the block will still be valid (albeit it may have finished)
    if (block != nullptr && block->is_ready && block->cutting) {
    	// 2024
        float requested_power = (float)block->s_value / (1 << 11);
        float ratio = current_speed_ratio(block);
        power = requested_power * ratio * scale;
        return true;

        /*
		int axis = block->move_axis;
		int shift_steps = block->tick_info[axis].steps_to_move / int(block->s_count);
		int idx = block->tick_info[axis].step_count / shift_steps;

        float requested_power = (float)block->s_values[idx] / (1 << 11) / this->laser_maximum_s_value; // s_value is 1.11 Fixed point
        float ratio = current_speed_ratio(block);
        power = requested_power * ratio * scale;
        return true;
        */

    }

    return false;
}

// called every millisecond from timer ISR
void Laser::set_proportional_power()
{
	if (!is_laser_mode()) {
		return;
	}
    if (this->testing) {
        set_laser_power(this->test_power * scale);
        return;
    }

    if (laser_on) {
        float power;
        if(get_laser_power(power)) {
            // adjust power to maximum power and actual velocity
            float proportional_power = ( (this->maximum_power - this->minimum_power) * power ) + this->minimum_power;
            set_laser_power(proportional_power);

        } else {
            // turn laser off
            set_laser_power(0);
        }
    } else {
        // turn laser off
        set_laser_power(0);
    }

    return;
}

bool Laser::set_laser_power(float power)
{
    // Ensure power is >=0 and <= 1
    power = confine(power, 0.0F, 1.0F);

    if(power > 0.0001F) {
        this->pwm_pin->write(this->pwm_inverting ? 1 - power : power);
        if(!laser_on && this->ttl_used) this->ttl_pin->set(true);
        return true;
    } else {
        this->pwm_pin->write(this->pwm_inverting ? 1 : 0);
        if (this->ttl_used) this->ttl_pin->set(false);
        return false;
    }
}

void Laser::cleanup()
{
    this->laser_on = false;
    this->testing = false;
    laser_mode.store(false, std::memory_order_relaxed);
}
