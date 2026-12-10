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
#include "SwitchPool.h"
#include "libs/MachineControl.h"
#include "libs/MachineTelemetry.h"
#include "libs/checksumm.h"
#include "Switch.h"
#include "SwitchPublicAccess.h"
#include "Switch.h"
#include "SwitchConfig.h"
#include "checksumm.h"
#include "Gcode.h"
#include "utils.h"

CONFIG_KEYS(switch_config_keys, SwitchConfigT, SWITCH_CONFIG);

static const int switch_count = sizeof(switch_names) / sizeof(switch_names[0]) - 1;
static_assert(switch_count <= SwitchPool::MAX_SWITCHES, "every named switch has a slot");

#define CMDS(on, off, pin) \
    CFG_SET(SwitchConfigT, input_on_command, on), \
    CFG_SET(SwitchConfigT, input_off_command, off), \
    CFG_SET(SwitchConfigT, output_pin, pin)
static const ConfigTable::Override vacuum_ov[] = {
    CMDS("M801", "M802", "2.13"),
    CFG_SET(SwitchConfigT, output_type, "digitalpwm"),
    CFG_SET(SwitchConfigT, pwm_pin, "2.3"),
    CFG_SET(SwitchConfigT, default_on_value, 80.0f),
    CFG_SET(SwitchConfigT, mid_job, true),
};
static const ConfigTable::Override air_ov[] = {
    CMDS("M7", "M9", "0.11"),
    CFG_SET(SwitchConfigT, mid_job, true),
};
static const ConfigTable::Override light_ov[] = {
    CMDS("M821", "M822", "2.0"),
    CFG_SET(SwitchConfigT, startup_state, true),
    CFG_SET(SwitchConfigT, ignore_on_halt, true),
    CFG_SET(SwitchConfigT, mid_job, true),
};
static const ConfigTable::Override spindlefan_ov[] = {
    CMDS("M811", "M812", "2.1"),
    CFG_SET(SwitchConfigT, output_type, "hwpwm"),
    CFG_SET(SwitchConfigT, default_on_value, 50.0f),
};
static const ConfigTable::Override extend_ov[] = {
    CMDS("M851", "M852", "2.2"),
    CFG_SET(SwitchConfigT, output_type, "hwpwm"),
    CFG_SET(SwitchConfigT, mid_job, true),
};
static const ConfigTable::Override toolsensor_ov[] = { CMDS("M831", "M832", "1.22") };
static const ConfigTable::Override probecharger_ov[] = {
    CMDS("M841", "M842", "0.23"),
    CFG_SET(SwitchConfigT, startup_state, true),
    CFG_SET(SwitchConfigT, ignore_on_halt, true),
};
#undef CMDS

static void switch_config_changed(const ConfigTable::Group *g, const void *cfg);
CONFIG_GROUPS(switch_pool_config_groups,
    CFG_GROUP_OV("switch.vacuum", switch_config_keys, SwitchConfigT, vacuum_ov,
                 switch_config_changed),
    CFG_GROUP_OV("switch.air", switch_config_keys, SwitchConfigT, air_ov,
                 switch_config_changed),
    CFG_GROUP_OV("switch.light", switch_config_keys, SwitchConfigT, light_ov,
                 switch_config_changed),
    CFG_GROUP_OV("switch.spindlefan", switch_config_keys, SwitchConfigT, spindlefan_ov,
                 switch_config_changed),
    CFG_GROUP_OV("switch.extend", switch_config_keys, SwitchConfigT, extend_ov,
                 switch_config_changed),
    CFG_GROUP_OV("switch.toolsensor", switch_config_keys, SwitchConfigT, toolsensor_ov,
                 switch_config_changed),
    CFG_GROUP_OV("switch.probecharger", switch_config_keys, SwitchConfigT, probecharger_ov,
                 switch_config_changed));


static void switch_config_changed(const ConfigTable::Group *g, const void *cfg)
{
    Switch *s = SwitchPool::find(get_checksum(switch_names[g - switch_pool_config_groups]));
    if(s != nullptr) s->configure(*(const SwitchConfigT *)cfg);
}

SwitchConfigT switch_light_config()
{
    return ConfigTable::config<SwitchConfigT>(&switch_pool_config_groups[2]);
}

Switch SwitchPool::switches[SwitchPool::MAX_SWITCHES];
uint8_t SwitchPool::n_switches= 0;

Switch *SwitchPool::find(uint16_t name)
{
    for (uint8_t i = 0; i < n_switches; i++) {
        if(switches[i].get_name() == name)
            return &switches[i];
    }
    return nullptr;
}

bool SwitchPool::get_state(uint16_t name, struct pad_switch *pad)
{
    Switch *s = find(name);
    if(s == nullptr) return false;
    s->get_state(pad);
    return true;
}

bool SwitchPool::set_state(uint16_t name, bool on)
{
    Switch *s = find(name);
    if(s == nullptr) return false;
    s->set_state(on);
    return true;
}

bool SwitchPool::set_state(uint16_t name, bool on, float value)
{
    Switch *s = find(name);
    if(s == nullptr) return false;
    s->set_state(on, value);
    return true;
}

// the same code may be one switch's on command and another's off command
void SwitchPool::run_switch_gcode(Gcode *gcode)
{
    for (uint8_t i = 0; i < n_switches; i++) {
        Switch *s= &switches[i];
        if(s->get_subcode() != gcode->subcode()) continue;
        if(s->get_on_mcode() == gcode->m()) s->on_gcode(gcode);
        else if(s->get_off_mcode() == gcode->m()) s->off_gcode(gcode);
    }
}

void SwitchPool::claim(uint16_t code, uint8_t subcode, uint8_t when)
{
    if(code == 0) return;
    for(size_t i = 0; i < used; i++) {
        if(codes[i].number == code && codes[i].subcode == subcode) {
            if(when == McodeRegistry::ACTION) codes[i].when = McodeRegistry::ACTION;
            return;
        }
    }
    // a refused slot was never written, so it must not count against the budget
    if(McodeRegistry::add<SwitchPool, &SwitchPool::run_switch_gcode>(codes[used], code, subcode, when, this)) used++;
}

void SwitchPool::load_tools()
{
    for (int i = 0; i < switch_count; i++) {
        const SwitchConfigT &cfg = ConfigTable::config<SwitchConfigT>(&switch_pool_config_groups[i]);
        if (!cfg.enable) continue;
        Switch *controller = &switches[n_switches++];
        controller->set_name(get_checksum(switch_names[i]));
        controller->on_module_loaded();
        controller->load_config(cfg);
    }

    // the registry holds the address of each slot, so they are claimed once
    if(used != 0)
        return;
    for (uint8_t i = 0; i < n_switches; i++) {
        uint8_t when = switches[i].is_mid_job() ? McodeRegistry::BESIDE_JOB : McodeRegistry::ACTION;
        claim(switches[i].get_on_mcode(), switches[i].get_subcode(), when);
        claim(switches[i].get_off_mcode(), switches[i].get_subcode(), when);
    }
}

namespace MachineTelemetry {
bool get_switch(uint16_t name_cs, bool &state)
{
    struct pad_switch pad{};
    if (!SwitchPool::get_state(name_cs, &pad))
        return false;
    state = pad.state;
    return true;
}
} // namespace MachineTelemetry

namespace MachineControl {
bool set_switch(uint16_t name_cs, bool on) { return SwitchPool::set_state(name_cs, on); }
} // namespace MachineControl

static void switch_fill_live(MachineTelemetry::LiveStatus &out)
{
    bool st = false;
    if (MachineTelemetry::get_switch(CHECKSUM("vacuum"), st) && st)
        out.flags |= MachineTelemetry::LiveStatus::F_VACUUM_ON;
    if (MachineTelemetry::get_switch(CHECKSUM("light"), st) && st)
        out.flags |= MachineTelemetry::LiveStatus::F_LIGHT_ON;
}

static uint8_t clamp_u8(float v) { return !(v > 0.0F) ? 0u : (v >= 255.0F ? 255u : (uint8_t)v); }

static void switch_fill_diag(MachineTelemetry::DiagnoseState &out)
{
    using DS = MachineTelemetry::DiagnoseState;
    auto read_sw = [&](uint16_t cs, uint8_t bit, uint8_t *val) {
        struct pad_switch pad{};
        if (SwitchPool::get_state(cs, &pad)) {
            out.switch_present |= (uint8_t)(1u << bit);
            if (pad.state) out.switch_state |= (uint8_t)(1u << bit);
            if (val != nullptr) *val = clamp_u8(pad.value);
        }
    };
    read_sw(CHECKSUM("vacuum"),       DS::SW_VACUUM,     &out.vac_val);
    read_sw(CHECKSUM("spindlefan"),   DS::SW_FAN,        &out.fan_val);
    read_sw(CHECKSUM("light"),        DS::SW_LIGHT,      nullptr);
    read_sw(CHECKSUM("extend"),       DS::SW_EXTEND,     &out.ext_val);
    read_sw(CHECKSUM("toolsensor"),   DS::SW_TOOLSENSOR, nullptr);
    read_sw(CHECKSUM("air"),          DS::SW_AIR,        nullptr);
    read_sw(CHECKSUM("probecharger"), DS::SW_CHARGER,    nullptr);
}

TELEMETRY_HOOK(switch_telemetry_hook, switch_fill_live, switch_fill_diag);





