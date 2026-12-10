/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include <math.h>
#include "TemperatureControl.h"
#include "TemperatureControlPool.h"
#include "SpindleTempConfig.h"
#include "Laser.h"

#include "Logging.h"
#include "Gcode.h"
#include "utils.h"
#include "libs/MachineTelemetry.h"

// Temp sensor implementations:
#include "Thermistor.h"
#include "SwitchPool.h"
#include "modules/robot/MachineTask.h"

TemperatureControl::~TemperatureControl()
{
    delete sensor;
}

uint16_t TemperatureControl::get_report_mcode() const { return cfg.report_mcode; }

// The sensor is set up once in load_config(); only these settings change at runtime.
void TemperatureControl::configure(int group, const void *c)
{
    if (group == 0) {
        const SpindleTempConfigT &t = *static_cast<const SpindleTempConfigT *>(c);
        cfg.min_temp = (int16_t)t.min_temp;
        cfg.max_temp = (int16_t)t.max_temp;
        strncpy(cfg.designator, t.designator, sizeof(cfg.designator));
    } else if (group == 1) {
        const TempSwitchConfigT &s = *static_cast<const TempSwitchConfigT *>(c);
        cfg.threshold_temp = (int16_t)s.threshold_temp;
        cfg.power_init = (uint8_t)s.cooldown_power_init;
        cfg.power_step = (uint8_t)s.cooldown_power_step;
        cfg.power_laser = (uint8_t)s.cooldown_power_laser;
        cfg.cooldown_delay = (uint16_t)s.cooldown_delay;
        uint8_t fan= s.fan_switch;
        fan_switch_cs= fan == ConfigTable::ENUM_INVALID ? 0 : get_checksum(switch_names[fan]);
    }
}

void TemperatureControl::on_module_loaded()
{

    this->load_config();

    read_timer.start();

}

// Get configuration from the config file
void TemperatureControl::load_config()
{

    delete sensor;
    sensor = new Thermistor();
    sensor->UpdateConfig();

    // The pool registers the report M-code once, so it is read only at boot.
    const SpindleTempConfigT t = spindle_temp_cfg();
    cfg.report_mcode = t.get_m_code;
    configure(0, &t);
    const TempSwitchConfigT s = temp_switch_cfg();
    configure(1, &s);
    cooling_since= cfg.cooldown_delay + 1;   // starts off

    has_reading= false;
    bad_readings= 0;
    last_reading = 0.0;
}

void TemperatureControl::report_temperature(Gcode *gcode)
{
    printk("%s:%3.1f /0.0 @0\n", cfg.designator, this->get_temperature());
}

// the pool has already checked that S names this controller, or that there is no S at all
void TemperatureControl::sensor_settings_gcode(Gcode *gcode)
{
    if(gcode->has_letter('S')) {
        TempSensor::sensor_options_t args= gcode->get_args();
        args.erase('S'); // don't include the S
        if(args.size() > 0 && !sensor->set_optional(args)) {
            printk("Unable to properly set sensor settings, make sure you specify all required values\n");
        }
    } else {
        sensor->get_raw();
        TempSensor::sensor_options_t options;
        if(sensor->get_optional(options)) {
            for(auto &i : options) {
                printk("%s(S%d): %c %1.18f\n", cfg.designator, this->pool_index, i.first, i.second);
            }
        }
    }
}

void TemperatureControl::get_status(MachineTelemetry::TempInfo *t)
{
    t->current = this->get_temperature();
    t->target = 0;
    t->pwm = 0;
    strncpy(t->designator, cfg.designator, sizeof(t->designator) - 1);
    t->designator[sizeof(t->designator) - 1] = '\0';
    t->id = this->name_checksum;
}

float TemperatureControl::get_temperature()
{
    return last_reading;
}

// One timer: the overheat check comes first, then the fan curve. The ADC already averages,
// so this works on the reading as it comes.
void TemperatureControl::read_tick()
{
    float t= sensor->get_temperature();

    // the ADC says nothing until it has averaged its first samples, which looks the same as an
    // open sensor: give it a few ticks to come up, then a reading that is still missing is a fault
    if(!isfinite(t)) {
        if(!machine_task.is_halted() && ++bad_readings > k_settle_ticks) {
            char msg[32];
            snprintf(msg, sizeof(msg), "%s sensor open", cfg.designator);
            machine_task.halt(SPINDLE_OVERHEATED, msg);
        }
        return;
    }
    bad_readings= 0;

    last_reading= t;
    has_reading= true;

    uint32_t seq= hist_seq.load(std::memory_order_relaxed);
    if(seq == 0 || ++hist_div >= k_hist_period_s) {
        hist_div= 0;
        float clamped= t < 0.0F ? 0.0F : (t > 127.5F ? 127.5F : t);
        hist[seq % k_hist_slots]= (uint8_t)(clamped * 2.0F + 0.5F);
        hist_seq.store(seq + 1, std::memory_order_release);
    }

    if(!machine_task.is_halted() && (t < cfg.min_temp || t > cfg.max_temp)) {
        char msg[32];
        snprintf(msg, sizeof(msg), "%s at %dC, max %d", cfg.designator, (int)t, (int)cfg.max_temp);
        machine_task.halt(SPINDLE_OVERHEATED, msg);
        return;
    }

    const float wt= warn_temp();
    if(!machine_task.is_halted() && t >= wt) {
        if(!warn_sent) {
            warn_sent= true;
            printk("WARNING: %s at %dC (max %dC)\n", cfg.designator, (int)t, (int)cfg.max_temp);
        }
    } else if(t < wt - 2.0F) {
        warn_sent= false;
    }

    drive_fan(t);
}

void TemperatureControl::get_history(MachineTelemetry::TempHistory &out) const
{
    uint8_t snap[k_hist_slots];
    uint32_t s1, s2;
    do {
        s1= hist_seq.load(std::memory_order_acquire);
        memcpy(snap, hist, k_hist_slots);
        std::atomic_thread_fence(std::memory_order_acquire);
        s2= hist_seq.load(std::memory_order_relaxed);
    } while(s1 != s2);

    static_assert(k_hist_len <= MachineTelemetry::TempHistory::k_max_samples, "TempHistory capacity");
    out.period_s = k_hist_period_s;
    out.warn_c = warn_temp();
    out.max_c = (int16_t)cfg.max_temp;
    uint8_t count= s2 < k_hist_len ? (uint8_t)s2 : k_hist_len;
    if(count > MachineTelemetry::TempHistory::k_max_samples) count = MachineTelemetry::TempHistory::k_max_samples;
    out.count = count;
    uint32_t first= s2 - count;
    for(uint8_t i= 0; i < count; i++)
        out.half_c[i] = snap[(first + i) % k_hist_slots];
}

// The fan is a limiter, not a controller: off below the threshold, rising with the temperature
// above it, and running on for cooldown_delay seconds after the spindle goes cool.
void TemperatureControl::drive_fan(float temp)
{
    if(fan_switch_cs == 0) return;

    float power= 0;
    if(laser.is_laser_mode()) power= cfg.power_laser;
    else if(temp >= cfg.threshold_temp) {
        power= cfg.power_init
            + (temp - cfg.threshold_temp) * cfg.power_step;
    }

    if(power > 0) {
        cooling_since= 0;
        SwitchPool::set_state(fan_switch_cs, true, power);
        return;
    }

    if(cooling_since > cfg.cooldown_delay) return;   // already off
    if(++cooling_since > cfg.cooldown_delay) SwitchPool::set_state(fan_switch_cs, false);
}
