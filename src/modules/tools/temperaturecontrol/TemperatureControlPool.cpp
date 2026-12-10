/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "libs/Module.h"
#include <math.h>
using namespace std;
#include <vector>
#include "TemperatureControlPool.h"
#include "TemperatureControl.h"
#include "libs/MachineTelemetry.h"
#include "SpindleTempConfig.h"
#include "TemperatureControlPublicAccess.h"
#include "Gcode.h"
#include "utils.h"

CONFIG_KEYS(spindle_temp_config_keys, SpindleTempConfigT, TEMP_CONTROL_CONFIG);

CONFIG_KEYS(temp_switch_config_keys, TempSwitchConfigT, TEMP_SWITCH_CONFIG);
extern const ConfigTable::Group temperature_control_pool_config_groups[];
static void temperature_config_changed(const ConfigTable::Group *g, const void *cfg)
{
    TemperatureControlPool::configure_all((int)(g - temperature_control_pool_config_groups), cfg);
}
CONFIG_GROUPS(temperature_control_pool_config_groups,
    CFG_GROUP("temperature_control.spindle", spindle_temp_config_keys, SpindleTempConfigT,
              temperature_config_changed),
    CFG_GROUP("temperatureswitch.spindle", temp_switch_config_keys, TempSwitchConfigT,
              temperature_config_changed));


std::vector<TemperatureControl *> TemperatureControlPool::controls;

void TemperatureControlPool::configure_all(int group, const void *cfg)
{
    for (TemperatureControl *c : controls) c->configure(group, cfg);
}

TemperatureControl *TemperatureControlPool::find(uint16_t name)
{
    for(TemperatureControl *c : controls) {
        if(c->get_name() == name) return c;
    }
    return nullptr;
}

bool TemperatureControlPool::get_temperature(uint16_t name, MachineTelemetry::TempInfo *t)
{
    TemperatureControl *c = find(name);
    if(c == nullptr) return false;
    c->get_status(t);
    return true;
}

size_t TemperatureControlPool::poll(MachineTelemetry::TempInfo *out, size_t max_out)
{
    size_t n = 0;
    for(TemperatureControl *c : controls) {
        if(n >= max_out) break;
        c->get_status(&out[n++]);
    }
    return n;
}

// every controller that asked for this code answers on one line
void TemperatureControlPool::report_temperature(Gcode *gcode)
{
    for(TemperatureControl *c : controls) {
        if(c->get_report_mcode() == gcode->m()) c->report_temperature(gcode);
    }
}

// M305 S<n> addresses one controller; without an S every controller reports
void TemperatureControlPool::sensor_settings_gcode(Gcode *gcode)
{
    for(TemperatureControl *c : controls) {
        if(gcode->has_letter('S') && gcode->get_value('S') != c->get_pool_index()) continue;
        c->sensor_settings_gcode(gcode);
    }
}

void TemperatureControlPool::claim(uint16_t code)
{
    for(size_t i = 0; i < used; i++) {
        if(report_codes[i].number == code) return;
    }
    // a refused slot was never written, so it must not count against the budget
    if(ADD_MCODE(report_codes[used], code, BESIDE_JOB, TemperatureControlPool::report_temperature)) used++;
}

void TemperatureControlPool::load_tools()
{
    if(spindle_temp_cfg().enable) {
        static TemperatureControl spindle(get_checksum("spindle"), 0);
        controls.push_back(&spindle);
        spindle.on_module_loaded();
    }

    if(controls.empty()) return;

    // the registry holds the address of each slot, so the vector must never grow again
    if(!report_codes.empty()) return;
    report_codes.resize(controls.size());
    for(TemperatureControl *c : controls) claim(c->get_report_mcode());

    ADD_MCODE(m305, 305, IMMEDIATE, TemperatureControlPool::sensor_settings_gcode);
}

namespace MachineTelemetry {
size_t list_temps(TempInfo *out, size_t max_out)
{
    return TemperatureControlPool::poll(out, max_out);
}

bool get_temp(uint16_t name_cs, TempInfo &out)
{
    out = {};
    return TemperatureControlPool::get_temperature(name_cs, &out);
}

bool get_temp_history(uint16_t name_cs, TempHistory &out)
{
    TemperatureControl *tc = TemperatureControlPool::find(name_cs);
    if (tc == nullptr) return false;
    out = {};
    tc->get_history(out);
    return true;
}
} // namespace MachineTelemetry

static void temp_fill_live(MachineTelemetry::LiveStatus &out)
{
    MachineTelemetry::TempInfo temp;
    if (TemperatureControlPool::get_temperature(spindle_temperature_checksum, &temp)) {
        out.flags |= MachineTelemetry::LiveStatus::F_HAS_SPINDLE_TEMP;
        out.spindle_temp = temp.current;
    }
}

TELEMETRY_HOOK(temp_telemetry_hook, temp_fill_live, nullptr);
