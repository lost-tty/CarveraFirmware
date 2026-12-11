/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "ATCHandler.h"
#include "Persist.h"
#include "checksumm.h"
#include <cstring>
#include <math.h>
#include "libs/StepTicker.h"
#include "GcodeDispatch.h"
#include "ConfigTable.h"
#include "ATCConfig.h"
#include "StepperMotor.h"
#include "Robot.h"
#include "Conveyor.h"
#include "ZProbe.h"
#include "WirelessProbe.h"
#include "Gcode.h"
#include "libs/Logging.h"
#include "SwitchPool.h"
#include "ATCHandlerPublicAccess.h"
#include "libs/MachineTelemetry.h"
#include "us_ticker_api.h"
#include "modules/robot/MachineTask.h"


#define ATC_AXIS 4
static_assert(k_max_actuators >= ATC_AXIS + 1, "ATC needs MAX_ROBOT_ACTUATORS >= 5");

#define detector_switch_checksum    CHECKSUM("toolsensor")

static ATCConfigT atc_config;
static void atc_config_changed(const ConfigTable::Group *, const void *cfg)
{
    atc_config = *(const ATCConfigT *)cfg;
}
CONFIG_GROUPS(atc_config_groups,
    CFG_GROUP("atc", atc_root_config_keys, ATCConfigT, atc_config_changed),
    CFG_GROUP_MORE("atc.detector", atc_detector_config_keys, atc_config_changed),
    CFG_GROUP_MORE("atc.probe", atc_probe_config_keys, atc_config_changed),
    CFG_GROUP_MORE("coordinate", atc_coordinate_config_keys, atc_config_changed));

void ATCHandler::on_module_loaded()
{
	tool_detected = false;
    atc_home_info.clamp_status = UNHOMED;
    atc_home_info.triggered = false;


    ADD_MCODE(m490, 490, BARRIER, ATCHandler::clamp_gcode);
    ADD_MCODE(m492, 492, BARRIER, ATCHandler::detect_gcode);
    ADD_MCODE(m493, 493, BARRIER, ATCHandler::tool_gcode);
    ADD_MCODE(m494, 494, BESIDE_JOB, ATCHandler::probe_laser_gcode);
    ADD_MCODE(m497, 497, BARRIER, ATCHandler::state_gcode);

    this->on_config_reload(this);

    this->register_params();
}

void ATCHandler::on_config_reload(void *argument)
{
    atc_config = ConfigTable::config<ATCConfigT>(atc_config_groups);
    if (atc_config.tools < 0) atc_config.tools = 0;
    if (atc_config.tools > 6) atc_config.tools = 6;
	atc_home_info.pin.from_spec(atc_config.homing_endstop_pin)->as_input();
	detector_info.detect_pin.from_spec(atc_config.detect_pin)->as_input();
}

float ATCHandler::atc_tools() { return static_cast<float>(atc_config.tools); }
float ATCHandler::probe_mx() {
    return atc_config.anchor1_x + (atc_config.tools > 0 ? atc_config.toolrack_offset_x : atc_config.probe_offset_x);
}
float ATCHandler::probe_my() {
    return atc_config.anchor1_y + (atc_config.tools > 0 ? atc_config.toolrack_offset_y + 180.0f : atc_config.probe_offset_y);
}
float ATCHandler::probe_mz() {
    return atc_config.tools > 0 ? atc_config.toolrack_z - 40.0f : atc_config.probe_z;
}

void ATCHandler::cleanup()
{
    atc_state= 0;
    this->atc_home_info.clamp_status = UNHOMED;
}

void ATCHandler::countdown_probe_laser()
{
	if (this->probe_laser_countdown > 0) {
		this->probe_laser_countdown--;
		wireless_probe.fire_laser();
	} else {
		probe_laser_timer.stop();
	}
}

bool ATCHandler::laser_detect() {
    // First wait for the queue to be empty
    if (!THECONVEYOR.wait_for_idle()) return false;

    // switch on detector
    bool switch_state = true;
    bool ok = SwitchPool::set_state(detector_switch_checksum, switch_state);
    if (!ok) {
        printk("ERROR: Failed switch on detector switch.\r\n");
        return false;
    }

    // move around and check laser detector
    atc_watch.inputs.clear();
    atc_watch.witness.clear();
    atc_watch.inputs.add(detector_info.detect_pin);
    atc_watch.motors= 1 << Y_AXIS;
    atc_watch.hysteresis= 0;
    atc_watch.observe= true;

	float delta[Y_AXIS + 1] = {0};
	float half = atc_config.detect_travel_mm / 2;

	bool detected = false;
	bool moved = true;
	delta[Y_AXIS] = half;
	if(!(moved = THEROBOT.delta_move_watch(delta, atc_config.detect_rate_mm_s, Y_AXIS + 1, atc_watch))) goto done;
	detected |= atc_watch.hit;
	delta[Y_AXIS] = -atc_config.detect_travel_mm;
	if(!(moved = THEROBOT.delta_move_watch(delta, atc_config.detect_rate_mm_s, Y_AXIS + 1, atc_watch))) goto done;
	detected |= atc_watch.hit;
	delta[Y_AXIS] = half;
	if(!(moved = THEROBOT.delta_move_watch(delta, atc_config.detect_rate_mm_s, Y_AXIS + 1, atc_watch))) goto done;
	detected |= atc_watch.hit;

done:
	// switch off detector on every exit path
	switch_state = false;
    ok = SwitchPool::set_state(detector_switch_checksum, switch_state);
    if (!ok) {
        printk("ERROR: Failed switch off detector switch.\r\n");
        return false;
    }
    if (!moved) return false;

    // reset position
    THEROBOT.reset_position_from_current_actuator_position();

    return detected;
}

bool ATCHandler::probe_detect() {
    // First wait for the queue to be empty
    THECONVEYOR.wait_for_idle();

    return zprobe.probe_signalled();
}

void ATCHandler::home_clamp()
{
	printk("Homing atc...\n");
    // First wait for the queue to be empty
    if (!THECONVEYOR.wait_for_idle()) return;

    atc_home_info.triggered = false;
    atc_home_info.clamp_status = UNHOMED;

    atc_watch.inputs.clear();
    atc_watch.witness.clear();
    atc_watch.inputs.add(atc_home_info.pin);
    atc_watch.motors= 1 << ATC_AXIS;
    float steps_per_mm = THEROBOT.motor_steps_per_mm(ATC_AXIS);
    // the switch has to hold for debounce_ms at the homing rate, at least one step
    atc_watch.hysteresis= (uint16_t)ceilf(atc_config.homing_debounce_ms / 1000.0F * atc_config.homing_rate_mm_s
                                          * steps_per_mm);
    atc_watch.observe= false;

	float delta[ATC_AXIS + 1] = {0};
	delta[ATC_AXIS] = atc_config.homing_max_travel_mm; // we go the max
	bool moved = THEROBOT.delta_move_watch(delta, atc_config.homing_rate_mm_s, ATC_AXIS + 1, atc_watch);
	atc_home_info.triggered = atc_watch.hit;
	if(!moved) return;

    if (!atc_home_info.triggered) {
        machine_task.halt(ATC_HOME_FAIL, "tool changer homing failed");
        printk("ERROR: Homing atc failed - check the atc max travel settings\n");
        return;
    } else {
    	THEROBOT.reset_position_from_current_actuator_position();
    }

	float past_edge = (THEROBOT.motor_step(ATC_AXIS) - step_ticker.latch().steps[ATC_AXIS]) / steps_per_mm;
	delta[ATC_AXIS] = -atc_config.homing_retract_mm - past_edge;
	if(!THEROBOT.delta_move_sync(delta, atc_config.homing_rate_mm_s, ATC_AXIS + 1)) return;

	atc_home_info.clamp_status = CLAMPED;
	printk("ATC homed!\r\n");

}

void ATCHandler::clamp_tool()
{
	if (atc_home_info.clamp_status == CLAMPED) {
		printk("Already clamped!\n");
		return;
	}
	if (atc_home_info.clamp_status == UNHOMED) {
		home_clamp(); // homing ends at the clamped position, no stroke needed
		return;
	}

	THECONVEYOR.wait_for_idle(); // the spindle must have stopped moving before the clamp acts

	float delta[ATC_AXIS + 1] = {0};
	delta[ATC_AXIS] = atc_config.action_mm;
	if(!THEROBOT.delta_move_sync(delta, atc_config.homing_rate_mm_s, ATC_AXIS + 1)) return;

	// change clamp status
	atc_home_info.clamp_status = CLAMPED;
	printk("ATC clamped!\r\n");
}

void ATCHandler::loose_tool()
{
	if (atc_home_info.clamp_status == LOOSED) {
		printk("Already loosed!\n");
		return;
	}
	if (atc_home_info.clamp_status == UNHOMED) {
		home_clamp();
		if (atc_home_info.clamp_status != CLAMPED) return;
	}

	if (!THECONVEYOR.wait_for_idle()) return; // the spindle must have stopped moving before the clamp acts

	float delta[ATC_AXIS + 1] = {0};
	delta[ATC_AXIS] = -atc_config.action_mm;
	if(!THEROBOT.delta_move_sync(delta, atc_config.action_rate_mm_s, ATC_AXIS + 1)) return;

	// change clamp status
	atc_home_info.clamp_status = LOOSED;
	printk("ATC loosed!\r\n");
}

void ATCHandler::set_tool_offset()
{
    float px, py, pz;
    uint8_t ps;
    std::tie(px, py, pz, ps) = THEROBOT.get_last_probe_position();
    if (ps != 1) return;

    float ref = persist.reference_z();
    const float offset[3] = {0.0f, 0.0f, ref < 0 ? pz - ref : 0.0f};
    THEROBOT.saveToolOffset(offset, pz);
}

static void halt(int reason, const char *msg)
{
    machine_task.halt(reason, msg);
}

// M490: home the clamp, M490.1 clamp, M490.2 loosen
void ATCHandler::clamp_gcode(Gcode *gcode)
{
    switch (gcode->subcode()) {
        case 0: home_clamp(); break;
        case 1: clamp_tool(); break;
        case 2: loose_tool(); break;
    }
}

// M492: is the slot occupied (.0 .1 expect a tool, .2 expects none, .4 only reports), M492.3 is the probe alive
void ATCHandler::detect_gcode(Gcode *gcode)
{
    switch (gcode->subcode()) {
        case 0: case 1:
            tool_detected = laser_detect();
            if (!tool_detected && !machine_task.interrupted())
                halt(ATC_NO_TOOL, "Tool confliction occured, please check tool rack!");
            break;
        case 2:
            tool_detected = laser_detect();
            if (tool_detected && !machine_task.interrupted())
                halt(ATC_HAS_TOOL, "Tool confliction occured, please check tool rack!");
            break;
        case 3:
            if (!probe_detect() && !machine_task.interrupted())
                halt(PROBE_INVALID, "Wireless probe dead or not set, please charge or set first!");
            break;
        case 4:
            tool_detected = laser_detect(); // a script decides what a wrong result means
            break;
    }
}

// M493: measure the tool length, M493.2 T<n> say which tool is in the spindle
void ATCHandler::tool_gcode(Gcode *gcode)
{
    switch (gcode->subcode()) {
        case 0: case 1:
            set_tool_offset();
            break;
        case 2:
            if (!gcode->has_letter('T')) {
                halt(ATC_NO_TOOL, "No tool was set!");
                return;
            }
            persist.set_tool(gcode->get_value('T'));
            break;
    }
}

// M494: light the probe for two minutes, M494.2 turn it off
void ATCHandler::probe_laser_gcode(Gcode *gcode)
{
    switch (gcode->subcode()) {
        case 0: case 1:
            probe_laser_countdown = 120;
            probe_laser_timer.start();
            break;
        case 2:
            probe_laser_timer.stop();
            break;
    }
}

// M497.<n>: what the status line reports as |A:<n> while a macro runs
void ATCHandler::state_gcode(Gcode *gcode)
{
    atc_state= gcode->subcode();
}

float ATCHandler::param_clamp_state(void *c)
{
    return (float)((ATCHandler *)c)->atc_home_info.clamp_status;
}
float ATCHandler::param_tool_detected(void *c) { return (float)((ATCHandler *)c)->tool_detected; }
float ATCHandler::param_active_tool(void *) { return (float)persist.tool(); }

template<float ATCConfigT::*M> static float config_param(void *) { return atc_config.*M; }
template<float (*F)()> static float derived_param(void *) { return F(); }

void ATCHandler::get_state(MachineTelemetry::AtcState &out) const
{
    out.tool = (int16_t)persist.tool();
    out.tool_length = persist.tool_length();
    out.reference_z = persist.reference_z();
    out.tool_z = persist.tool_z();
    static_assert((uint8_t)ATCHandler::UNHOMED == (uint8_t)MachineTelemetry::ClampState::UNHOMED &&
                  (uint8_t)ATCHandler::CLAMPED == (uint8_t)MachineTelemetry::ClampState::CLAMPED &&
                  (uint8_t)ATCHandler::LOOSED  == (uint8_t)MachineTelemetry::ClampState::LOOSED,
                  "ClampState enum mismatch");
    out.clamp = static_cast<MachineTelemetry::ClampState>(atc_home_info.clamp_status);
    out.tool_detected = tool_detected ? 1 : 0;
}

void ATCHandler::get_rack(MachineTelemetry::AtcRack &out) const
{
    for (int i = 0; i < (int)MachineTelemetry::k_rack_slots; i++) {
        out.slot[i][0] = atc_config.anchor1_x + atc_config.toolrack_offset_x;
        out.slot[i][1] = atc_config.anchor1_y + atc_config.toolrack_offset_y
            + (i == 0 ? 210 : (6 - i) * 30);
        out.slot[i][2] = atc_config.toolrack_z;
    }
    out.probe[0] = probe_mx();
    out.probe[1] = probe_my();
    out.probe[2] = probe_mz();
}

void ATCHandler::register_params()
{
    static constexpr MachineParam rows[] = {
        {"_clamp_state", &ATCHandler::param_clamp_state, true},
        {"_tool_detected", &ATCHandler::param_tool_detected, true},
        {"_active_tool", &ATCHandler::param_active_tool, true},
        {"_anchor1_x", &config_param<&ATCConfigT::anchor1_x>, false},
        {"_anchor1_y", &config_param<&ATCConfigT::anchor1_y>, false},
        {"_anchor2_offset_x", &config_param<&ATCConfigT::anchor2_offset_x>, false},
        {"_anchor2_offset_y", &config_param<&ATCConfigT::anchor2_offset_y>, false},
        {"_toolrack_offset_x", &config_param<&ATCConfigT::toolrack_offset_x>, false},
        {"_toolrack_offset_y", &config_param<&ATCConfigT::toolrack_offset_y>, false},
        {"_toolrack_z", &config_param<&ATCConfigT::toolrack_z>, false},
        {"_bed_z", &config_param<&ATCConfigT::bed_z>, false},
        {"_rotation_offset_x", &config_param<&ATCConfigT::rotation_offset_x>, false},
        {"_rotation_offset_y", &config_param<&ATCConfigT::rotation_offset_y>, false},
        {"_rotation_offset_z", &config_param<&ATCConfigT::rotation_offset_z>, false},
        {"_clearance_x", &config_param<&ATCConfigT::clearance_x>, false},
        {"_clearance_y", &config_param<&ATCConfigT::clearance_y>, false},
        {"_clearance_z", &config_param<&ATCConfigT::clearance_z>, false},
        {"_atc_safe_z", &config_param<&ATCConfigT::safe_z_mm>, false},
        {"_atc_safe_z_empty", &config_param<&ATCConfigT::safe_z_empty_mm>, false},
        {"_atc_safe_z_offset", &config_param<&ATCConfigT::safe_z_offset_mm>, false},
        {"_atc_fast_z_rate", &config_param<&ATCConfigT::fast_z_rate_mm_m>, false},
        {"_atc_slow_z_rate", &config_param<&ATCConfigT::slow_z_rate_mm_m>, false},
        {"_atc_margin_rate", &config_param<&ATCConfigT::margin_rate_mm_m>, false},
        {"_atc_probe_fast_rate", &config_param<&ATCConfigT::probe_fast_rate_mm_m>, false},
        {"_atc_probe_slow_rate", &config_param<&ATCConfigT::probe_slow_rate_mm_m>, false},
        {"_atc_probe_retract", &config_param<&ATCConfigT::probe_retract_mm>, false},
        {"_atc_probe_height", &config_param<&ATCConfigT::probe_height_mm>, false},
        {"_atc_probe_tip_diameter", &config_param<&ATCConfigT::probe_tip_diameter_mm>, false},
        {"_atc_tools", &derived_param<&ATCHandler::atc_tools>, false},
        {"_probe_mx", &derived_param<&ATCHandler::probe_mx>, false},
        {"_probe_my", &derived_param<&ATCHandler::probe_my>, false},
        {"_probe_mz", &derived_param<&ATCHandler::probe_mz>, false},
    };
    machine_add_params(params_slot, rows, this);
}

bool ATCHandler::get_tool_status(struct tool_status *t) const
{
    if(persist.tool() < 0) return false;
    t->active_tool = persist.tool();
    t->ref_tool_mz = persist.reference_z();
    t->cur_tool_mz = persist.tool_z();
    t->tool_offset = persist.tool_length();
    return true;
}

void ATCHandler::get_pin_status(char *data) const
{
    data[0] = (char)this->atc_home_info.pin.get();
    data[1] = (char)this->detector_info.detect_pin.get();
}

// the current tool becomes the reference, so its offset is zero
void ATCHandler::set_ref_tool_mz()
{
    persist.set_reference_z(persist.tool_z());
    persist.set_tool_length(0);
}

namespace MachineTelemetry {
void get_atc_state(AtcState &out) { out = {}; atc_handler.get_state(out); }
void get_atc_rack(AtcRack &out)   { out = {}; atc_handler.get_rack(out); }
} // namespace MachineTelemetry

static void atc_fill_live(MachineTelemetry::LiveStatus &out)
{
    struct tool_status tool{};
    if (atc_handler.get_tool_status(&tool)) {
        out.flags |= MachineTelemetry::LiveStatus::F_HAS_TOOL;
        out.active_tool = (int16_t)tool.active_tool;
        out.tool_offset = tool.tool_offset;
    }
    out.atc_state = atc_handler.state();
}

static void atc_fill_diag(MachineTelemetry::DiagnoseState &out)
{
    char atc[2] = {};
    atc_handler.get_pin_status(atc);
    if (atc[0]) out.probe_bits |= (1u << MachineTelemetry::DiagnoseState::PB_ATC0);
    if (atc[1]) out.probe_bits |= (1u << MachineTelemetry::DiagnoseState::PB_ATC1);
}

TELEMETRY_HOOK(atc_telemetry_hook, atc_fill_live, atc_fill_diag);
