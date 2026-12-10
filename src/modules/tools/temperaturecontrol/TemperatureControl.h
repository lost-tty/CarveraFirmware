/*
      this file is part of smoothie (http://smoothieware.org/). the motion control part is heavily based on grbl (https://github.com/simen/grbl).
      smoothie is free software: you can redistribute it and/or modify it under the terms of the gnu general public license as published by the free software foundation, either version 3 of the license, or (at your option) any later version.
      smoothie is distributed in the hope that it will be useful, but without any warranty; without even the implied warranty of merchantability or fitness for a particular purpose. see the gnu general public license for more details.
      you should have received a copy of the gnu general public license along with smoothie. if not, see <http://www.gnu.org/licenses/>.
*/

#ifndef TEMPERATURECONTROL_H
#define TEMPERATURECONTROL_H

#include "Module.h"
class Gcode;
namespace MachineTelemetry { struct TempInfo; struct TempHistory; }
#include "TempSensor.h"
#include "TemperatureControlPublicAccess.h"
#include "SoftTimer.h"
#include <atomic>


class TemperatureControl : public Module {

    public:
        uint16_t get_name() const { return name_checksum; }
        uint16_t get_report_mcode() const;
        int get_pool_index() const { return pool_index; }
        void get_status(MachineTelemetry::TempInfo *t);
        TemperatureControl(uint16_t name, int index)
        : read_timer("SpindleTemp", 1000, true, this, &TemperatureControl::read_tick),
        pool_index(index),
        sensor(nullptr),
        name_checksum(name)
        {}

        ~TemperatureControl();

        void on_module_loaded();
        void report_temperature(Gcode *);
        void sensor_settings_gcode(Gcode *);

        void configure(int group, const void *cfg);
        float get_temperature();
        void get_history(MachineTelemetry::TempHistory &out) const;

    private:
        void load_config();
        void read_tick();
        void drive_fan(float temp);
        float warn_temp() const { return cfg.max_temp * 0.85F; }

        SoftTimer read_timer;

        uint8_t pool_index;

        TempSensor *sensor;
        float last_reading;
        bool has_reading;

        static const uint8_t k_settle_ticks= 4;   // ticks a missing reading is tolerated at startup
        static const uint8_t k_hist_period_s= 15; // 15 s per sample -> 20 samples = 5 min
        static const uint8_t k_hist_len= 20;
        static const uint8_t k_hist_slots= k_hist_len + 1; // +1 spare slot so writer never overwrites live window
        uint8_t bad_readings;
        uint8_t hist[k_hist_slots]{};             // 0.5 C steps (0..127.5 C)
        std::atomic<uint32_t> hist_seq{0};
        uint8_t hist_div{0};
        bool warn_sent{false};

        uint16_t cooling_since;
        struct {
            int16_t min_temp, max_temp, threshold_temp;
            uint8_t power_init, power_step, power_laser;
            uint16_t cooldown_delay;
            uint16_t report_mcode;
            char designator[4];
        } cfg;
        uint16_t fan_switch_cs;
        uint16_t name_checksum;
};

#endif
