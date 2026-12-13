/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl) with additions from Sungeun K. Jeon (https://github.com/chamnit/grbl)
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "libs/Module.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Persist.h"
#include "SwitchPool.h"
#include "libs/StepTicker.h"
#include "Planner.h"
#include "us_ticker_api.h"
#include "libs/Watchdog.h"

#include "ConfigTable.h"
#include "RobotConfig.h"
#include "Robot.h"
#include "libs/Profile.h"
#include "Conveyor.h"
#include "Block.h"
#include "StepCompress.h"
#include "MachineTask.h"
#include "Endstops.h"
#include "ATCHandler.h"
#include "Laser.h"
#include "SpindleControl.h"
#include "Pin.h"
#include "StepperMotor.h"
#include "Gcode.h"
#include "arm_solutions/BaseSolution.h"
#include "arm_solutions/CartesianSolution.h"
#include "checksumm.h"
#include "utils.h"
#include "libs/StreamOutput.h"
#include "Logging.h"
#include "GcodeDispatch.h"
#include "modules/tools/ToolHead.h"
#include "ActuatorCoordinates.h"
#include "SpindlePublicAccess.h"

#include "mbed.h" // for us_ticker_read()
#include "mri.h"

#include <fastmath.h>
#include <string>
#include <algorithm>

#define vacuum_checksum              CHECKSUM("vacuum")

// Zones 1 and 2 guard the tool rack, relative to keepout.tool_z.
static const ConfigTable::Override keepout_1_ov[] = {
    CFG_SET(RobotKeepoutConfigT, x_min, -35.0f),
    CFG_SET(RobotKeepoutConfigT, x_max, 0.0f),
    CFG_SET(RobotKeepoutConfigT, z_max, -40.0f),
};
static const ConfigTable::Override keepout_2_ov[] = {
    CFG_SET(RobotKeepoutConfigT, z_max, -117.0f),
};

// X, Y, Z: 70% of what the machine took cleanly at low speed (2026-10-06, no load): X 2500,
// Y 1500, Z 3000.
#define ACTUATOR(step, dir, en, spm, rate) \
    CFG_SET(RobotActuatorConfigT, step_pin, step), \
    CFG_SET(RobotActuatorConfigT, dir_pin, dir), \
    CFG_SET(RobotActuatorConfigT, en_pin, en), \
    CFG_SET(RobotActuatorConfigT, steps_per_mm, spm), \
    CFG_SET(RobotActuatorConfigT, max_rate, rate)
// torque curves measured 2026-10-06; Y as X
#define TORQUE(knee, end, floor) \
    CFG_SET(RobotActuatorConfigT, torque_knee, knee), \
    CFG_SET(RobotActuatorConfigT, torque_end, end), \
    CFG_SET(RobotActuatorConfigT, torque_floor, floor)
static const ConfigTable::Override alpha_ov[] = {
    ACTUATOR("1.28", "1.29", "nc", 200.0f, 4000.0f),
    CFG_SET(RobotActuatorConfigT, acceleration, 1750.0f),
    TORQUE(6000.0f, 10000.0f, 200.0f),
};
static const ConfigTable::Override beta_ov[] = {
    ACTUATOR("1.26", "1.27", "nc", 200.0f, 4000.0f),
    CFG_SET(RobotActuatorConfigT, acceleration, 1050.0f),
    TORQUE(6000.0f, 10000.0f, 200.0f),
};
static const ConfigTable::Override gamma_ov[] = {
    ACTUATOR("1.24", "1.25", "nc", 200.0f, 4000.0f),
    CFG_SET(RobotActuatorConfigT, acceleration, 2100.0f),
    TORQUE(3000.0f, 8000.0f, 300.0f),
};
static const ConfigTable::Override delta_ov[] = {
    ACTUATOR("1.18", "1.20!", "3.26", 26.666667f, 10800.0f),
    CFG_SET(RobotActuatorConfigT, acceleration, 360.0f),
};
static const ConfigTable::Override epsilon_ov[] = {
    ACTUATOR("1.21", "1.23", "1.30", 43200.0f, 100.0f),
    CFG_SET(RobotActuatorConfigT, acceleration, 10.0f),
};
#undef ACTUATOR
#undef TORQUE

static void robot_config_changed(const ConfigTable::Group *g, const void *c);
enum {
    ROOT_GROUP, SOFT_ENDSTOP_GROUP, KEEPOUT_GROUP, TOOLZ_GROUP = KEEPOUT_GROUP + 16, ACTUATOR_GROUP
};
CONFIG_GROUPS(robot_config_groups,
    CFG_GROUP("", robot_root_config_keys, RobotRootConfigT, robot_config_changed),
    CFG_GROUP("soft_endstop", robot_soft_endstop_config_keys, RobotSoftEndstopConfigT,
              robot_config_changed),
    CFG_GROUP_OV("keepout.1", robot_keepout_config_keys, RobotKeepoutConfigT, keepout_1_ov,
                 robot_config_changed),
    CFG_GROUP_OV("keepout.2", robot_keepout_config_keys, RobotKeepoutConfigT, keepout_2_ov,
                 robot_config_changed),
    CFG_GROUP("keepout.3",  robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.4",  robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.5",  robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.6",  robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.7",  robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.8",  robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.9",  robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.10", robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.11", robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.12", robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.13", robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.14", robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.15", robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout.16", robot_keepout_config_keys, RobotKeepoutConfigT, robot_config_changed),
    CFG_GROUP("keepout", robot_keepout_toolz_config_keys, RobotKeepoutToolzConfigT,
              robot_config_changed),
    CFG_GROUP_OV("alpha_", robot_actuator_config_keys, RobotActuatorConfigT, alpha_ov,
                 robot_config_changed),
    CFG_GROUP_OV("beta_", robot_actuator_config_keys, RobotActuatorConfigT, beta_ov,
                 robot_config_changed),
    CFG_GROUP_OV("gamma_", robot_actuator_config_keys, RobotActuatorConfigT, gamma_ov,
                 robot_config_changed),
    CFG_GROUP_OV("delta_", robot_actuator_config_keys, RobotActuatorConfigT, delta_ov,
                 robot_config_changed),
    CFG_GROUP_OV("epsilon_", robot_actuator_config_keys, RobotActuatorConfigT, epsilon_ov,
                 robot_config_changed));

template<class T> static T robot_config(int group)
{
    return ConfigTable::config<T>(&robot_config_groups[group]);
}

static void robot_config_changed(const ConfigTable::Group *g, const void *c)
{
    THEROBOT.configure(g - robot_config_groups, c);
}

#define PI 3.14159265358979323846F // force to be float, do not use M_PI

//#define DEBUG_PRINTF printk
#define DEBUG_PRINTF(...)

// The Robot converts GCodes into actual movements, and then adds them to the Planner, which passes them to the Conveyor so they can be added to the queue
// It takes care of cutting arcs into segments, same thing for line that are too long

// G21 G90 G91.1 G94 G17. work offsets not touched
void Robot::reset_modal_state()
{
    this->inch_mode = false;
    this->absolute_mode = true;
    this->absolute_arc_centre = false;
    this->inverse_time_mode = false;
    this->inverse_feed_rate = 0.0F;
    this->select_plane(X_AXIS, Y_AXIS, Z_AXIS);
}

void Robot::init()
{
    reset_modal_state();
    memset(this->machine_position, 0, sizeof machine_position);
    memset(this->compensated_machine_position, 0, sizeof compensated_machine_position);
    this->arm_solution = NULL;
    this->compensationTransform = nullptr;
    this->wcs_offsets.fill(wcs_t(0.0F, 0.0F, 0.0F));
    this->disable_segmentation= false;
    this->disable_arm_solution= false;
    this->n_motors= 0;
    for (size_t i = X_AXIS; i <= Z_AXIS; i++)
        set_torque(i, NAN, NAN, NAN);
}

//Called when the module has just been loaded
void Robot::on_module_loaded()
{
    GcodeDispatch::add_handler(this);
    Settings::add(settings_slot, &Robot::report_settings, this);

    ADD_MCODE(m2,     2, BARRIER,   Robot::end_of_program);
    ADD_MCODE(m30,   30, BARRIER,   Robot::end_of_program);
    ADD_MCODE(m17,   17, IMMEDIATE, Robot::motors_on);
    ADD_MCODE(m18,   18, BARRIER,   Robot::motors_off);
    ADD_MCODE(m84,   84, BARRIER,   Robot::motors_off);
    ADD_MCODE(m92,   92, BARRIER,   Robot::steps_per_mm);
    ADD_MCODE(m114, 114, BESIDE_JOB, Robot::report_position);
    ADD_MCODE(m203, 203, IMMEDIATE, Robot::max_feedrates);
    ADD_MCODE(m204, 204, IMMEDIATE, Robot::set_acceleration);
    ADD_MCODE(m205, 205, IMMEDIATE, Robot::set_planner_limits);
    ADD_MCODE(m211, 211, IMMEDIATE, Robot::soft_endstops_gcode);
    ADD_MCODE(m220, 220, BESIDE_JOB, Robot::speed_override);
    ADD_MCODE(m331, 331, IMMEDIATE, Robot::vacuum_mode);
    ADD_MCODE(m332, 332, IMMEDIATE, Robot::vacuum_mode);
    ADD_MCODE(m400, 400, BARRIER,   Robot::wait_for_moves);
    ADD_MCODE(m665, 665, IMMEDIATE, Robot::arm_solution_gcode);

    // Configuration
    this->load_config();

    // load tlo data from eeprom
    float tlo[3] = {0, 0, persist.tool_length()};
    this->loadToolOffset(tlo);

    // load wcs data from eeprom
    for (uint8_t n = 0; n < MAX_WCS; n++) {
        wcs_offsets[n] = wcs_t(persist.work_offset(n, 0), persist.work_offset(n, 1), persist.work_offset(n, 2));
    }
    update_wcs_trig();
}

void Robot::load_config()
{
    // Arm solutions are used to convert positions in millimeters into position in steps for each stepper motor.
    // While for a cartesian arm solution, this is a simple multiplication, in other, less simple cases, there is some serious math to be done.
    // To make adding those solution easier, they have their own, separate object.
    static CartesianSolution cartesian;
    this->arm_solution = &cartesian;

    const RobotRootConfigT &rc= robot_config<RobotRootConfigT>(ROOT_GROUP);
    this->feed_rate           = rc.feed_rate;
    this->seek_rate           = rc.seek_rate;
    configure(ROOT_GROUP, &rc);

    // set_g92 applies only when all three values are given.
    const float *t= rc.set_g92;
    if(!isnan(t[0]) && !isnan(t[1]) && !isnan(t[2])) persist.set_g92_offset(t[0], t[1], t[2]);

    // default s value for laser
    this->s_value = rc.laser_module_default_power * this->max_s_value;

    // make each motor
    for (size_t a = 0; a < MAX_ROBOT_ACTUATORS; a++) {
        const RobotActuatorConfigT &ac= robot_config<RobotActuatorConfigT>(ACTUATOR_GROUP + a);
        Pin pins[3]; //step, dir, enable
        pins[0].from_spec(ac.step_pin)->as_output();
        pins[1].from_spec(ac.dir_pin)->as_output();
        pins[2].from_spec(ac.en_pin)->as_output();

        if(!pins[0].connected() || !pins[1].connected()) { // step and dir must be defined, but enable is optional
            if(a <= Z_AXIS) {
                printk("FATAL: motor %c is not defined in config\n", 'X'+a);
                n_motors= a; // we only have this number of motors
                return;
            }
            break; // if any pin is not defined then the axis is not defined (and axis need to be defined in contiguous order)
        }

        static StepperMotor motors[MAX_ROBOT_ACTUATORS];
        StepperMotor *sm = &motors[a];
        sm->setup(pins[0], pins[1], pins[2]);
        // register this motor (NB This must be 0,1,2) of the actuators array
        uint8_t n= register_motor(sm);
        if(n != a) {
            // this is a fatal error
            printk("FATAL: motor %d does not match index %d\n", n, a);
            return;
        }

        actuators[a]->change_steps_per_mm(ac.steps_per_mm);
        actuators[a]->set_max_rate(ac.max_rate / 60.0F); // it is in mm/min and converted to mm/sec
        actuators[a]->set_acceleration(configured_acceleration(a)); // mm/secs²
        if (a <= Z_AXIS)
            set_torque(a, ac.torque_knee, ac.torque_end, ac.torque_floor);
    }

    check_max_actuator_speeds(); // check the configs are sane

    // initialise actuator positions to current cartesian position (X0 Y0 Z0)
    // so the first move can be correct if homing is not performed
    ActuatorCoordinates actuator_pos;
    arm_solution->cartesian_to_actuator(machine_position, actuator_pos);
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        actuators[i]->change_last_milestone(actuator_pos[i]);
    }

    #if MAX_ROBOT_ACTUATORS > 3
    // initialize any extra axis to machine position
    for (size_t i = A_AXIS; i < n_motors; i++) {
         actuators[i]->change_last_milestone(machine_position[i]);
    }
    #endif

    //this->clearToolOffset();

    soft_endstop_max[X_AXIS]= -1;
    soft_endstop_max[Y_AXIS]= -1;
    soft_endstop_max[Z_AXIS]= -1;
    for (int g = SOFT_ENDSTOP_GROUP; g <= TOOLZ_GROUP; g++)
        configure(g, ConfigTable::block(&robot_config_groups[g]));
}

// Z without an acceleration of its own falls back to the legacy z_acceleration key.
float Robot::configured_acceleration(size_t a) const
{
    float acc= robot_config<RobotActuatorConfigT>(ACTUATOR_GROUP + a).acceleration;
    if (a == Z_AXIS && isnan(acc))
        acc= robot_config<RobotRootConfigT>(ROOT_GROUP).z_acceleration;
    return acc;
}

// Pins and steps per mm are not updated here; changing them requires a restart.
void Robot::configure(int group, const void *c)
{
    if (group == ROOT_GROUP) {
        const RobotRootConfigT &rc= *(const RobotRootConfigT *)c;
        this->mm_per_line_segment = rc.mm_per_line_segment;
        this->delta_segments_per_second = rc.delta_segments_per_second;
        // in mm/sec but specified in config as mm/min
        this->max_speeds[X_AXIS]  = rc.x_axis_max_speed / 60.0F;
        this->max_speeds[Y_AXIS]  = rc.y_axis_max_speed / 60.0F;
        this->max_speeds[Z_AXIS]  = rc.z_axis_max_speed / 60.0F;
        this->max_speed           = rc.max_speed / 60.0F;
        this->max_s_value = rc.laser_module_maximum_s_value;
        if(this->max_s_value <= 0.0F) this->max_s_value = 1.0F;
        this->default_acceleration= rc.acceleration; // mm/s²; per-axis settings override it.
        this->reversal_accel= rc.reversal_acceleration;
        accel_stamp++;
        cfg.mm_per_arc_segment = rc.mm_per_arc_segment;
        cfg.mm_max_arc_error = rc.mm_max_arc_error;
        cfg.arc_correction = rc.arc_correction;
        cfg.laser_offset[0] = rc.laser_module_offset_x;
        cfg.laser_offset[1] = rc.laser_module_offset_y;
        cfg.laser_offset[2] = rc.laser_module_offset_z;
        cfg.segment_z_moves = rc.segment_z_moves;
        cfg.save_g92 = rc.save_g92;
        cfg.save_g54 = rc.save_g54;
        cfg.home_on_boot = rc.home_on_boot;
        if (actuators.size() > Z_AXIS)
            actuators[Z_AXIS]->set_acceleration(configured_acceleration(Z_AXIS));
    } else if (group == SOFT_ENDSTOP_GROUP) {
        const RobotSoftEndstopConfigT &sc= *(const RobotSoftEndstopConfigT *)c;
        soft_endstop_enabled= sc.enable;
        cfg.soft_endstop_halt= sc.halt;
        soft_endstop_min[X_AXIS] = sc.x_min;
        soft_endstop_min[Y_AXIS] = sc.y_min;
        soft_endstop_min[Z_AXIS] = sc.z_min;
    } else if (group < TOOLZ_GROUP) {
        // A side left NAN is open.
        const RobotKeepoutConfigT &kc= *(const RobotKeepoutConfigT *)c;
        uint8_t idx= (uint8_t)(group - KEEPOUT_GROUP);
        KeepOut k;
        k.min[0]= kc.x_min; k.max[0]= kc.x_max;
        k.min[1]= kc.y_min; k.max[1]= kc.y_max;
        k.min[2]= kc.z_min; k.max[2]= kc.z_max;
        keepout[idx].pack(k);
        if (kc.enabled) { config_keepout_mask |= (uint16_t)(1U << idx); keepout_mask |= (uint16_t)(1U << idx); }
        else            { config_keepout_mask &= (uint16_t)~(1U << idx); keepout_mask &= (uint16_t)~(1U << idx); }
        keepout_gen++;
    } else if (group == TOOLZ_GROUP) {
        cfg.keepout_tool_z= ((const RobotKeepoutToolzConfigT *)c)->tool_z;
        keepout_gen++;
    } else if ((size_t)(group - ACTUATOR_GROUP) < actuators.size()) {
        const RobotActuatorConfigT &ac= *(const RobotActuatorConfigT *)c;
        size_t a= group - ACTUATOR_GROUP;
        actuators[a]->set_max_rate(ac.max_rate / 60.0F);
        actuators[a]->set_acceleration(configured_acceleration(a));
        if (a <= Z_AXIS)
            set_torque(a, ac.torque_knee, ac.torque_end, ac.torque_floor);

        accel_stamp++;
        check_max_actuator_speeds();
    }
}

void Robot::set_torque(size_t axis, float knee, float end, float floor)
{
    torque[axis]= {knee / 60.0F, end / 60.0F, floor};
    accel_stamp++;
}

uint8_t Robot::register_motor(StepperMotor *motor)
{
    // register this motor with the step ticker
    step_ticker.register_motor(motor);
    if(n_motors >= k_max_actuators) {
        // this is a fatal error
        printk("FATAL: too many motors, increase k_max_actuators\n");
        __debugbreak();
    }
    actuators.push_back(motor);
    motor->set_motor_id(n_motors);
    return n_motors++;
}

float Robot::jog_rate(const float delta[], uint8_t naxis, float scale) const
{
    float rate_mm_s= NAN;
    for (uint8_t i = 0; i < naxis; ++i) {
        if(delta[i] == 0) continue;
        float r= actuators[i]->get_max_rate();
        rate_mm_s= isnan(rate_mm_s) ? r : std::min(rate_mm_s, r);
    }
    if(isnan(rate_mm_s)) return 0.0F;
    return scale > 1.0F ? std::min(rate_mm_s, scale / 60.0F) : rate_mm_s * scale;
}

bool Robot::jog_move(const float delta[], uint8_t naxis, float scale)
{
    float rate= jog_rate(delta, naxis, scale);
    if(rate <= 0.0F) return false;

    if(!delta_move(delta, rate, naxis)) return false;

    THECONVEYOR.force_queue();
    return true;
}

// The move a held jog queues: as far as dir goes before it would leave the work envelope or
// enter a keepout zone. Rotary and unhomed axes have no limit to measure against and get
// k_jog_open_mm instead. Releasing the key brakes long before this in practice.
bool Robot::jog_travel(const float dir[], uint8_t naxis, float out[]) const
{
    float len= 0.0F;
    for (uint8_t i= 0; i < naxis; ++i) len+= dir[i] * dir[i];
    len= sqrtf(len);
    if(len <= 0.0F) return false;

    float from[3];
    get_axis_position(from);

    // Nothing bounds a rotary or an unhomed axis, so the fallback is how far the slowest axis
    // in this direction runs in k_jog_open_s at full rate: long enough that the operator meets
    // the end of the machine rather than a number chosen here, whatever the machine's size.
    float room= jog_rate(dir, naxis, 1.0F) * k_jog_open_s;
    if(room <= 0.0F) return false;
    if(soft_endstop_enabled) {
        for (uint8_t i= 0; i <= Z_AXIS && i < naxis; ++i) {
            if(dir[i] == 0.0F || !is_homed(i)) continue;
            float edge= dir[i] < 0.0F ? soft_endstop_min[i] : soft_endstop_max[i];
            if(isnan(edge)) continue;
            // back off a hair: converting the axis distance to a path distance and back is
            // not exact, and within_soft_limits compares against the same edge with a strict
            // test, so landing a few ULP past it has the planner refuse the whole move
            float d= (edge - from[i]) / dir[i] * len - k_jog_limit_gap_mm;
            if(d < room) room= d;
        }
        if(room <= 0.0F) return false;
    }

    // Zones bound the tool tip, which hangs below the spindle nose the position refers to.
    if(keepout_on && is_homed_all_axes()) {
        float to[3];
        for (int i= 0; i < 3; ++i) to[i]= from[i] + (i < naxis ? dir[i] : 0.0F) * room / len;

        float tz= persist.tool_z();
        float reach= isnan(cfg.keepout_tool_z) || tz == 0 ? 0 : tz - cfg.keepout_tool_z;
        float tip_from[3]{from[X_AXIS], from[Y_AXIS], from[Z_AXIS] - reach};
        float tip_to[3]{to[X_AXIS], to[Y_AXIS], to[Z_AXIS] - reach};

        // Each entry() is a fraction of the same segment, so the nearest one is the answer;
        // multiplying them together would compound into a far shorter move than any zone asks.
        float nearest= 1.0F;
        for (uint8_t n= 0; n < k_keepout_zones; n++) {
            if(!keepout_zone_enabled(n)) continue;
            KeepOut z= keepout[n].unpack();
            if(z.unbounded() || z.contains(tip_from)) continue;
            float t= z.entry(tip_from, tip_to);
            if(t < nearest) nearest= t;
        }
        // clear_of_keepout counts a move that ends on the face as crossing it, so stop short
        if(nearest < 1.0F) {
            room*= nearest;
            room-= k_jog_keepout_gap_mm;
        }
    }

    if(room <= k_jog_min_mm) return false;      // already up against whatever stops it
    for (uint8_t i= 0; i < naxis; ++i) out[i]= dir[i] * room / len;
    return true;
}

// steps one motor past the planner, so the position is recovered from the actuator afterwards
bool Robot::step_motor(uint8_t axis, bool dir, unsigned steps, unsigned steps_per_sec, const char *&err)
{
    if(axis > C_AXIS) { err= "axis must be x, y, z, a, b, c"; return false; }
    if(axis >= n_motors) { err= "axis is out of range"; return false; }

    uint32_t delayus= 1000000.0F / std::max(steps_per_sec, 1u);
    vTaskSuspendAll();
    for(unsigned s= 0; s < steps; s++) {
        if(machine_task.is_halted()) break;
        actuators[axis]->manual_step(dir);
        wait_us(delayus);
    }
    xTaskResumeAll();

    reset_position_from_current_actuator_position();
    return true;
}

bool  Robot::motor_is_moving(uint8_t i) const     { return i < n_motors && actuators[i]->is_moving(); }
Robot::NoSegmentation::NoSegmentation()
{
    saved = THEROBOT.disable_segmentation;
    THEROBOT.disable_segmentation = true;
}

Robot::NoSegmentation::~NoSegmentation()
{
    THEROBOT.disable_segmentation = saved;
}

uint8_t Robot::get_plane_code() const
{
    if(plane_axis_0 == X_AXIS && plane_axis_1 == Z_AXIS && plane_axis_2 == Y_AXIS) return 18;
    if(plane_axis_0 == Y_AXIS && plane_axis_1 == Z_AXIS && plane_axis_2 == X_AXIS) return 19;
    return 17;
}

void Robot::set_compensation(compensation_fn fn)
{
    compensationTransform.store(fn, std::memory_order_release);
}

void Robot::clear_compensation()
{
    compensationTransform.store(nullptr, std::memory_order_release);
}

bool Robot::is_compensating() const
{
    return compensationTransform.load(std::memory_order_acquire) != nullptr;
}

void Robot::get_real_machine_position(float *pos, bool debug) const
{
    get_current_machine_position(pos);
    compensation_fn fn= compensationTransform.load(std::memory_order_acquire);
    if(fn) fn(pos, true, debug);
}

Robot::compensation_fn Robot::take_compensation()
{
    return compensationTransform.exchange(nullptr, std::memory_order_acq_rel);
}

void Robot::put_compensation(compensation_fn fn)
{
    compensationTransform.store(fn, std::memory_order_release);
}

void Robot::set_s_value(float s)
{
    if(s != s_value && machine_task.on_task()) flush_smoothing();
    s_value= s;
}

bool  Robot::any_motor_moving() const
{
    for (StepperMotor *m : actuators) if(m->is_moving()) return true;
    return false;
}

bool  Robot::motor_direction(uint8_t i) const     { return i < n_motors && actuators[i]->which_direction(); }
float Robot::motor_position(uint8_t i) const      { return i < n_motors ? actuators[i]->get_current_position() : 0.0F; }
int32_t Robot::motor_step(uint8_t i) const        { return i < n_motors ? actuators[i]->get_current_step() : 0; }
float Robot::motor_steps_per_mm(uint8_t i) const  { return i < n_motors ? actuators[i]->get_steps_per_mm() : 0.0F; }
float Robot::motor_max_rate(uint8_t i) const      { return i < n_motors ? actuators[i]->get_max_rate() : 0.0F; }

void Robot::stop_motor(uint8_t i)
{
    if(i < n_motors) actuators[i]->stop_moving();
}

void Robot::stop_motors()
{
    for (StepperMotor *m : actuators) m->stop_moving();
}

void Robot::enable_motors(bool on)
{
    for (StepperMotor *m : actuators) m->enable(on);
}

void Robot::disable_motors(uint32_t axis_mask)
{
    for (uint8_t i= 0; i < n_motors; i++) {
        if(axis_mask & (1 << i)) actuators[i]->enable(false);
    }
}

void Robot::get_current_machine_position(float *pos) const
{
    // get real time current actuator position in mm
    ActuatorCoordinates current_position{
        actuators[X_AXIS]->get_current_position(),
        actuators[Y_AXIS]->get_current_position(),
        actuators[Z_AXIS]->get_current_position()
    };

    // get machine position from the actuator position using FK
    arm_solution->actuator_to_cartesian(current_position, pos);
}

uint8_t Robot::get_position(position_source src, float *pos) const
{
    // M114.1 and up report the realtime position derived from the step counts, which needs a FK
    // and then the inverse of every transform; M114 reports the last milestone instead
    if(src == LAST_MILESTONE) {
        memcpy(pos, machine_position, n_motors * sizeof(float));
        return n_motors;
    }

    if(src == COMPENSATED) {
        memcpy(pos, compensated_machine_position, n_motors * sizeof(float));
        return n_motors;
    }

    if(src == WCS_POS) {
        wcs_t wpos= mcs2wcs(machine_position);
        pos[X_AXIS]= from_millimeters(std::get<X_AXIS>(wpos));
        pos[Y_AXIS]= from_millimeters(std::get<Y_AXIS>(wpos));
        pos[Z_AXIS]= from_millimeters(std::get<Z_AXIS>(wpos));
        for (int i = A_AXIS; i < n_motors; ++i) pos[i]= machine_position[i];
        return n_motors;
    }

    if(src == ACTUATOR) {
        for (int i = 0; i < n_motors; ++i) pos[i]= actuators[i]->get_current_position();
        return n_motors;
    }

    float mpos[3];
    get_current_machine_position(mpos);
    compensation_fn fn= compensationTransform.load(std::memory_order_acquire);
    if(fn) fn(mpos, true, false);

    if(src == REALTIME_WCS) {
        wcs_t wpos= mcs2wcs(mpos);
        pos[X_AXIS]= from_millimeters(std::get<X_AXIS>(wpos));
        pos[Y_AXIS]= from_millimeters(std::get<Y_AXIS>(wpos));
        pos[Z_AXIS]= from_millimeters(std::get<Z_AXIS>(wpos));
    } else {
        memcpy(pos, mpos, 3 * sizeof(float));
    }
    for (int i = A_AXIS; i < n_motors; ++i) pos[i]= actuators[i]->get_current_position();
    return n_motors;
}

void Robot::format_position(position_source src, const char *tag, char *buf, size_t len) const
{
    float pos[k_max_actuators];
    uint8_t n= get_position(src, pos);
    int w= snprintf(buf, len, "%s: X:%1.4f Y:%1.4f Z:%1.4f", tag, pos[X_AXIS], pos[Y_AXIS], pos[Z_AXIS]);
    if(src != REALTIME_MCS && src != ACTUATOR && src != LAST_MILESTONE) return;
    for (uint8_t i = A_AXIS; i < n && w > 0 && (size_t)w < len; ++i) {
        w+= snprintf(buf + w, len - w, " %c:%1.4f", 'A' + i - A_AXIS, pos[i]);
    }
}

static inline void deg_trig(float deg, float &c, float &s)
{
    if(deg == 0.0F) { c= 1.0F; s= 0.0F; return; }
    float rad= deg * (PI / 180.0F);
    c= cosf(rad);
    s= sinf(rad);
}

static inline void rot2(float &x, float &y, float c, float s)
{
    float rx= c * x - s * y;
    y= s * x + c * y;
    x= rx;
}

float Robot::get_wcs_rotation(uint8_t wcs) const
{
    return wcs < MAX_WCS ? persist.work_rotation(wcs) : 0.0F;
}

void Robot::update_wcs_trig()
{
    deg_trig(get_wcs_rotation(current_wcs), wcs_cos, wcs_sin);
}

void Robot::wcs_trig(uint8_t wcs, float &c, float &s) const
{
    if(wcs == current_wcs) { c= wcs_cos; s= wcs_sin; return; }
    deg_trig(get_wcs_rotation(wcs), c, s);
}

void Robot::set_wcs_rotation(uint8_t wcs, float deg)
{
    if(wcs >= MAX_WCS) return;
    persist.set_work_rotation(wcs, fabsf(deg) < 1e-6F ? 0.0F : deg);
    if(wcs == current_wcs) update_wcs_trig();
}

void Robot::rotate_wcs_delta(float &dx, float &dy) const
{
    if(wcs_sin != 0.0F || wcs_cos != 1.0F) rot2(dx, dy, wcs_cos, wcs_sin);
}

float Robot::head_offset(uint8_t axis) const
{
    return (laser.is_laser_mode() && axis <= Z_AXIS) ? cfg.laser_offset[axis] : 0.0F;
}

// converts machine position (without compensation transform) to work coordinate system (inverse transform)
Robot::wcs_t Robot::get_g92_offset() const
{
    return wcs_t(persist.g92_offset(X_AXIS), persist.g92_offset(Y_AXIS), persist.g92_offset(Z_AXIS));
}

Robot::wcs_t Robot::mcs2wcs(const Robot::wcs_t& pos, uint8_t wcs) const
{
    if(wcs >= MAX_WCS) wcs= 0;
    float px= std::get<X_AXIS>(pos) + head_offset(X_AXIS) - std::get<X_AXIS>(wcs_offsets[wcs]);
    float py= std::get<Y_AXIS>(pos) + head_offset(Y_AXIS) - std::get<Y_AXIS>(wcs_offsets[wcs]);
    float pz= std::get<Z_AXIS>(pos) + head_offset(Z_AXIS) - std::get<Z_AXIS>(wcs_offsets[wcs]);
    if(get_wcs_rotation(wcs) != 0.0F) {
        float c, s;
        wcs_trig(wcs, c, s);
        rot2(px, py, c, -s);
    }
    return std::make_tuple(
        px + persist.g92_offset(X_AXIS) - std::get<X_AXIS>(tool_offset),
        py + persist.g92_offset(Y_AXIS) - std::get<Y_AXIS>(tool_offset),
        pz + persist.g92_offset(Z_AXIS) - std::get<Z_AXIS>(tool_offset)
    );
}

// converts a position in work coordinate system to machine coordinate system (machine position)
Robot::wcs_t Robot::wcs2mcs(const Robot::wcs_t& pos, uint8_t wcs) const
{
    if(wcs >= MAX_WCS) wcs= 0;
    float dx= std::get<X_AXIS>(pos) - persist.g92_offset(X_AXIS) + std::get<X_AXIS>(tool_offset);
    float dy= std::get<Y_AXIS>(pos) - persist.g92_offset(Y_AXIS) + std::get<Y_AXIS>(tool_offset);
    float dz= std::get<Z_AXIS>(pos) - persist.g92_offset(Z_AXIS) + std::get<Z_AXIS>(tool_offset);
    if(get_wcs_rotation(wcs) != 0.0F) {
        float c, s;
        wcs_trig(wcs, c, s);
        rot2(dx, dy, c, s);
    }
    return std::make_tuple(
        dx + std::get<X_AXIS>(wcs_offsets[wcs]) - head_offset(X_AXIS),
        dy + std::get<Y_AXIS>(wcs_offsets[wcs]) - head_offset(Y_AXIS),
        dz + std::get<Z_AXIS>(wcs_offsets[wcs]) - head_offset(Z_AXIS)
    );
}

// this does a sanity check that actuator speeds do not exceed steps rate capability
// we will override the actuator max_rate if the combination of max_rate and steps/sec exceeds base_stepping_frequency
void Robot::check_max_actuator_speeds()
{
    float base_freq = step_ticker.get_frequency();
    for (size_t i = 0; i < n_motors; i++) {
        float step_freq = actuators[i]->get_max_rate() * actuators[i]->get_steps_per_mm();
        if (step_freq > base_freq) {
            actuators[i]->set_max_rate(floorf(base_freq / actuators[i]->get_steps_per_mm()));
            printk("WARNING: actuator %d rate exceeds base_stepping_frequency * ..._steps_per_mm: %f, setting to %f\n", i, step_freq, actuators[i]->get_max_rate());
        }
    }
}

//A GCode has been received
//See if the current Gcode line has some orders for us
// the gcode that would restore these settings, for M503
void Robot::report_settings(void *self)
{
    ((Robot *)self)->report_settings();
}

void Robot::report_settings()
{
                printk(";Steps per unit:\nM92 ");
                for (int i = 0; i < n_motors; ++i) {
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    printk("%c%1.5f ", axis, actuators[i]->get_steps_per_mm());
                }
                printk("\n");

                // only print if not NAN
                printk(";Acceleration mm/sec^2:\nM204 S%1.5f ", default_acceleration);
                for (int i = 0; i < n_motors; ++i) {
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    if(!isnan(actuators[i]->get_acceleration())) printk("%c%1.5f ", axis, actuators[i]->get_acceleration());
                }
                printk("\n");

                printk(";X- Junction Deviation, Z- Z junction deviation, S - Minimum Planner speed mm/sec:\nM205 X%1.5f Z%1.5f S%1.5f\n", planner.junction_deviation, isnan(planner.z_junction_deviation)?-1:planner.z_junction_deviation, planner.minimum_planner_speed);

                printk(";Max cartesian feedrates in mm/sec:\nM203 X%1.5f Y%1.5f Z%1.5f S%1.5f\n", this->max_speeds[X_AXIS], this->max_speeds[Y_AXIS], this->max_speeds[Z_AXIS], this->max_speed);

                printk(";Max actuator feedrates in mm/sec:\nM203.1 ");
                for (int i = 0; i < n_motors; ++i) {
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    printk("%c%1.5f ", axis, actuators[i]->get_max_rate());
                }
                printk("\n");

                // get or save any arm solution specific optional values
                BaseSolution::arm_options_t options;
                if(arm_solution->get_optional(options) && !options.empty()) {
                    printk(";Optional arm solution specific settings:\nM665");
                    for(auto &i : options) {
                        printk(" %c%1.4f", i.first, i.second);
                    }
                    printk("\n");
                }

                // save wcs_offsets and current_wcs
                // TODO this may need to be done whenever they change to be compliant
                if(cfg.save_g54) {
                    printk(";WCS settings\n");
                    printk("%s\n", wcs2gcode(current_wcs).c_str());
                    int n = 1;
                    for(auto &i : wcs_offsets) {
                        if(i != wcs_t(0, 0, 0)) {
                            float x, y, z;
                            std::tie(x, y, z) = i;
                            printk("G10 L2 P%d X%f Y%f Z%f ; %s\n", n, x, y, z, wcs2gcode(n-1).c_str());
                        }
                        ++n;
                    }
                }
                if(cfg.save_g92) {
                    // linuxcnc saves G92, so we do too if configured, default is to not save to maintain backward compatibility
                    // also it needs to be used to set Z0 on rotary deltas as M206/306 can't be used, so saving it is necessary in that case
                    wcs_t g92 = get_g92_offset();
                    if(g92 != wcs_t(0, 0, 0)) {
                        float x, y, z;
                        std::tie(x, y, z) = g92;
                        printk("G92.3 X%f Y%f Z%f\n", x, y, z); // sets G92 to the specified values
                    }
                }
}

void Robot::on_gcode_received(Gcode *argument)
{
    Gcode *gcode = argument;

    enum MOTION_MODE_T motion_mode= NONE;

    if( gcode->has_g()) {
        switch( gcode->g() ) {
            case 0:  motion_mode = SEEK;    break;
            case 1:  motion_mode = LINEAR;  break;
            case 2:  motion_mode = CW_ARC;  break;
            case 3:  motion_mode = CCW_ARC; break;
            case 4: { // G4 Dwell
                if (gcode->has_letter('P')) {
                    float f= gcode->get_value('P');
                    if(f > 0.0F) machine_task.sleep_ms((uint32_t)(f * 1000.0F));
                }
            }
            break;

            case 10: // G10 L2 [L20] Pn Xn Yn Zn Rn set WCS
                if(gcode->has_letter('L') && (gcode->get_int('L') == 2 || gcode->get_int('L') == 20) && gcode->has_letter('P')) {
                    size_t n = gcode->get_uint('P');
                    if(n == 0) n = current_wcs; // set current coordinate system
                    else --n;
                    if(n < MAX_WCS) {
                        float x, y, z;
                        std::tie(x, y, z) = wcs_offsets[n];
                        // notify atc module to change ref tool mcs if Z wcs offset is chaned
                        if (gcode->has_letter('Z')) {
                            atc_handler.set_ref_tool_mz();
                            this->clearToolOffset();
                        }
                        if(gcode->has_letter('R')) {
                            set_wcs_rotation(n, gcode->get_value('R'));
                        }
                        if(gcode->get_int('L') == 20) {
                            // the offset is measured in the WCS being written, which is not always the active one
                            wcs_t cur= mcs2wcs(wcs_t(machine_position[X_AXIS], machine_position[Y_AXIS], machine_position[Z_AXIS]), n);
                            float wx= gcode->has_letter('X') ? to_millimeters(gcode->get_value('X')) : std::get<X_AXIS>(cur);
                            float wy= gcode->has_letter('Y') ? to_millimeters(gcode->get_value('Y')) : std::get<Y_AXIS>(cur);
                            float wz= gcode->has_letter('Z') ? to_millimeters(gcode->get_value('Z')) : std::get<Z_AXIS>(cur);
                            if(gcode->has_letter('X') || gcode->has_letter('Y')) {
                                float dx= wx - persist.g92_offset(X_AXIS) + std::get<X_AXIS>(tool_offset);
                                float dy= wy - persist.g92_offset(Y_AXIS) + std::get<Y_AXIS>(tool_offset);
                                float c, s;
                                wcs_trig(n, c, s);
                                float rx= c * dx - s * dy;
                                float ry= s * dx + c * dy;
                                x= machine_position[X_AXIS] + head_offset(X_AXIS) - rx;
                                y= machine_position[Y_AXIS] + head_offset(Y_AXIS) - ry;
                            }
                            if(gcode->has_letter('Z')) {
                                z= machine_position[Z_AXIS] + head_offset(Z_AXIS) - (wz - persist.g92_offset(Z_AXIS) + std::get<Z_AXIS>(tool_offset));
                            }
                        } else {
                            if(gcode->has_letter('X')) x = to_millimeters(gcode->get_value('X'));
                            if(gcode->has_letter('Y')) y = to_millimeters(gcode->get_value('Y'));
                            if(gcode->has_letter('Z')) z = to_millimeters(gcode->get_value('Z'));
                        }
                        wcs_offsets[n] = wcs_t(x, y, z);

                        persist.set_work_offset(n, x, y, z);
                    }
                }
                break;

            case 17: this->select_plane(X_AXIS, Y_AXIS, Z_AXIS);   break;
            case 18: this->select_plane(X_AXIS, Z_AXIS, Y_AXIS);   break;
            case 19: this->select_plane(Y_AXIS, Z_AXIS, X_AXIS);   break;
            case 20: this->inch_mode = true;   break;
            case 21: this->inch_mode = false;   break;

            case 52: { // G52 [X] [Y] [Z]: local coordinate system shift inside active WCS
                float x = 0.0F, y = 0.0F, z = 0.0F;
                if(gcode->has_letter('X') || gcode->has_letter('Y') || gcode->has_letter('Z')) {
                    std::tie(x, y, z) = get_g92_offset();
                    if(gcode->has_letter('X')) x= -to_millimeters(gcode->get_value('X')) + 0.0F;
                    if(gcode->has_letter('Y')) y= -to_millimeters(gcode->get_value('Y')) + 0.0F;
                    if(gcode->has_letter('Z')) z= -to_millimeters(gcode->get_value('Z')) + 0.0F;
                }
                persist.set_g92_offset(x, y, z);
                break;
            }

            case 54: case 55: case 56: case 57: case 58: case 59:
                // select WCS 0-8: G54..G59, G59.1, G59.2, G59.3
                current_wcs = gcode->g() - 54;
                if(gcode->g() == 59 && gcode->subcode() > 0) {
                    current_wcs += gcode->subcode();
                    if(current_wcs >= MAX_WCS) current_wcs = MAX_WCS - 1;
                }
                update_wcs_trig();
                break;

            case 22: { // G22 [Pn] [X Y Z I J K]: enable keepout (and zone n); corners set zone n
                flush_smoothing();
                const char lo[3]{'X', 'Y', 'Z'}, hi[3]{'I', 'J', 'K'};
                bool corners= false;
                for (int i = 0; i < 3; i++) corners= corners || gcode->has_letter(lo[i]) || gcode->has_letter(hi[i]);
                if(gcode->has_letter('P') || corners) {
                    unsigned n= gcode->has_letter('P') ? gcode->get_uint('P') : 1;
                    if(n < 1 || n > k_keepout_zones) {
                        gcode->error_text= "G22 P must be 1 to 16";
                        break;
                    }
                    if(corners) {
                        KeepOut z;
                        for (int i = 0; i < 3; i++) {
                            z.min[i]= gcode->has_letter(lo[i]) ? to_millimeters(gcode->get_value(lo[i])) : NAN;
                            z.max[i]= gcode->has_letter(hi[i]) ? to_millimeters(gcode->get_value(hi[i])) : NAN;
                            if(z.min[i] > z.max[i]) std::swap(z.min[i], z.max[i]);
                        }
                        keepout[n - 1].pack(z);
                    }
                    keepout_mask |= (uint16_t)(1U << (n - 1));
                }
                keepout_on= true;
                keepout_gen++;
                break;
            }
            case 23: { // G23 [Pn]: disable zone n, or disable keepout globally when P is omitted
                flush_smoothing();
                if(gcode->has_letter('P')) {
                    unsigned n= gcode->get_uint('P');
                    if(n < 1 || n > k_keepout_zones) {
                        gcode->error_text= "G23 P must be 1 to 16";
                        break;
                    }
                    set_keepout_zone((uint8_t)(n - 1), false);
                } else {
                    set_keepout(false);
                }
                break;
            }

            case 61: flush_smoothing(); planner.tolerance = 0.0F; break;
            case 64:
                if(gcode->has_letter('P')) {
                    planner.tolerance = to_millimeters(gcode->get_value('P'));
                } else {
                    planner.tolerance = planner.default_tolerance;
                }
                break;

            case 90: if(gcode->subcode() == 0) this->absolute_mode = true; else if(gcode->subcode() == 1) this->absolute_arc_centre = true; break;
            case 91: if(gcode->subcode() == 0) this->absolute_mode = false; else if(gcode->subcode() == 1) this->absolute_arc_centre = false; break;
            case 93: flush_smoothing(); this->inverse_time_mode = true; break;
            case 94: flush_smoothing(); this->inverse_time_mode = false; break;
            case 95: gcode->error_text = "G95 not supported"; break;

            case 92: {
                if(gcode->subcode() == 1 || gcode->subcode() == 2 || gcode->get_num_args() == 0) {
                    // reset G92 offsets to 0
                    persist.set_g92_offset(0, 0, 0);

                } else if (gcode->subcode() == 4) {
                    // G92.4 is a smoothie special it sets manual homing for X,Y,Z
                    // do a manual homing based on given coordinates, no endstops required
                    if(gcode->has_letter('X')){ THEROBOT.reset_axis_position(gcode->get_value('X'), X_AXIS); }
                    if(gcode->has_letter('Y')){ THEROBOT.reset_axis_position(gcode->get_value('Y'), Y_AXIS); }
                    if(gcode->has_letter('Z')){ THEROBOT.reset_axis_position(gcode->get_value('Z'), Z_AXIS); }

                    if(gcode->has_letter('A')){
                    	if (gcode->has_letter('S')) {
                    		// shrink A value
                    		float ma = actuators[A_AXIS]->get_current_position();
                    		if (fabs(ma) > 360) {
                    			THEROBOT.reset_axis_position(fmodf(ma, 360.0), A_AXIS);
                    		}
                    	} else if(gcode->has_letter('R')){
                    		// first shrink A value
                    		float ma = actuators[A_AXIS]->get_current_position();
                    		ma = fmodf(ma, 360.0);
                    		THEROBOT.reset_axis_position(ma, A_AXIS);
                    		// second 
                    		float mb = gcode->get_value('A');
                    		mb = fmodf(mb, 360.0);
                    		
                    		float delta[A_AXIS+1];
                    		for (size_t j = 0; j <= A_AXIS; ++j) delta[j]= 0;
                    		delta[A_AXIS]= mb - ma; // we go the max
                    		THEROBOT.delta_move(delta, actuators[A_AXIS]->get_max_rate(), A_AXIS+1);
                    		// wait for A moving
        					THECONVEYOR.wait_for_idle();
                    		// third
                    		THEROBOT.reset_axis_position(gcode->get_value('A'), A_AXIS);                    		
                    		
                    	} else {
                        	THEROBOT.reset_axis_position(gcode->get_value('A'), A_AXIS);
                    	}
                    }

                } else if (gcode->subcode() == 3) {
                    // initialize G92 to the specified values, only used for saving it with M500
                    float x= 0, y= 0, z= 0;
                    if(gcode->has_letter('X')) x= gcode->get_value('X');
                    if(gcode->has_letter('Y')) y= gcode->get_value('Y');
                    if(gcode->has_letter('Z')) z= gcode->get_value('Z');
                    persist.set_g92_offset(x, y, z);

                } else if (gcode->subcode() == 5) {
                    // legacy laser offset command; laser head offset is now applied automatically in laser mode
                } else {
                    for (int i = 0; i <= Z_AXIS; ++i) {
                        char axis= 'X' + i;
                        if(gcode->has_letter(axis)) set_wcs_position(i, to_millimeters(gcode->get_value(axis)));
                    }
                }

                #if MAX_ROBOT_ACTUATORS > 3
                if(gcode->subcode() == 0 && gcode->get_num_args() > 0) {
                    for (int i = A_AXIS; i < n_motors; i++) {
                        // ABC just need to set machine_position and compensated_machine_position if specified
                        char axis= 'A'+i-3;
                        float ap= gcode->get_value(axis);
                        if(gcode->has_letter(axis)) {
                            machine_position[i]= compensated_machine_position[i]= ap;
                            actuators[i]->change_last_milestone(ap); // this updates the last_milestone in the actuator
                        }
                    }
                }
                #endif

                return;
            }
        }

    }

    if( motion_mode != NONE) {
        process_move(gcode, motion_mode);
        // printk("GCode: [%s], mode:[%d]\n", gcode->get_command(), motion_mode);
    }
}

// process a G0/G1/G2/G3

// M2, M30: end of program, reset modal state and outputs while keeping active WCS
void Robot::end_of_program(Gcode *gcode)
{
    gcode_dispatch.program_end();
    reset_modal_state();
    restore_keepout();
    THECONVEYOR.set_feed_factor(1.0F);
    tool_head.stop_all();
}

void Robot::motors_on(Gcode *gcode)
{
    THEROBOT.enable_motors(true);
}

// M18 with axis letters disables those motors, M18 alone and M84 disable all of them
void Robot::motors_off(Gcode *gcode)
{
    if(gcode->m() == 18 && gcode->get_num_args() > 0) {
        uint32_t bm= 0;
        for (int i = 0; i < n_motors; ++i) {
            char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-3));
            if(gcode->has_letter(axis)) bm |= (1<<i);
        }
        THEROBOT.disable_motors(bm);
        return;
    }

    THEROBOT.enable_motors(false);
}

void Robot::steps_per_mm(Gcode *gcode)
{
    for (int i = 0; i < n_motors; ++i) {
        char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
        if(gcode->has_letter(axis)) {
            // steps per inch -> steps per mm on linear axes; rotary axes are degrees either way
            float steps = gcode->get_value(axis);
            if (i <= Z_AXIS) steps = this->from_millimeters(steps);
            actuators[i]->change_steps_per_mm(steps);
        }
        printk("%c:%f ", axis, actuators[i]->get_steps_per_mm());
    }
    printk("\n");
    check_max_actuator_speeds();
}

// M114 and its subcodes, one per position view
void Robot::report_position(Gcode *gcode)
{
    static const char *tags[]{"C", "WCS", "MCS", "APOS", "MP", "CMP"};
    if(gcode->subcode() > COMPENSATED) return;
    char buf[80];
    format_position((position_source)gcode->subcode(), tags[gcode->subcode()], buf, sizeof(buf));
    printk("%s\n", buf);
}

// M203 the cartesian feedrates, M203.1 the actuator ones
void Robot::max_feedrates(Gcode *gcode)
{
    if(gcode->get_num_args() == 0) {
        for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
            printk(" %c: %g ", 'X' + i, gcode->subcode() == 0 ? this->max_speeds[i] : actuators[i]->get_max_rate());
        }
        if(gcode->subcode() == 1) {
            for (size_t i = A_AXIS; i < n_motors; i++) {
                printk(" %c: %g ", 'A' + i - A_AXIS, actuators[i]->get_max_rate());
            }
        }else{
            printk(" S: %g ", this->max_speed);
        }

        printk("\n");
        return;
    }

    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        if (gcode->has_letter('X' + i)) {
            float v= gcode->get_value('X'+i);
            if(gcode->subcode() == 0) this->max_speeds[i]= v;
            else if(gcode->subcode() == 1) actuators[i]->set_max_rate(v);
        }
    }

    if(gcode->subcode() == 1) {
        // ABC axis only handle actuator max speeds
        for (size_t i = A_AXIS; i < n_motors; i++) {
            int c= 'A' + i - A_AXIS;
            if(gcode->has_letter(c)) {
                float v= gcode->get_value(c);
                actuators[i]->set_max_rate(v);
            }
        }

    }else{
        if(gcode->has_letter('S')) max_speed= gcode->get_value('S');
    }

    // this format is deprecated
    if(gcode->subcode() == 0 && (gcode->has_letter('A') || gcode->has_letter('B') || gcode->has_letter('C'))) {
        printk("NOTE this format is deprecated, Use M203.1 instead\n");
        for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
            if (gcode->has_letter('A' + i)) {
                float v= gcode->get_value('A'+i);
                actuators[i]->set_max_rate(v);
            }
        }
    }

    if(gcode->subcode() == 1) check_max_actuator_speeds();
}

// M204 Snnn the default acceleration, axis letters set one axis each
void Robot::set_acceleration(Gcode *gcode)
{
    if (gcode->has_letter('S')) {
        float acc = gcode->get_value('S'); // mm/s^2
        // enforce minimum
        if (acc < 1.0F) acc = 1.0F;
        this->default_acceleration = acc;
    }
    for (int i = 0; i < n_motors; ++i) {
        char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
        if(gcode->has_letter(axis)) {
            float acc = gcode->get_value(axis); // mm/s^2
            // enforce positive
            if (acc <= 0.0F) acc = NAN;
            actuators[i]->set_acceleration(acc);
        }
    }
    accel_stamp++;
}

// M205 X junction deviation, Z its Z-only variant, S the minimum planner speed
void Robot::set_planner_limits(Gcode *gcode)
{
    if (gcode->has_letter('X')) {
        float jd = gcode->get_value('X');
        // enforce minimum
        if (jd < 0.0F)
            jd = 0.0F;
        planner.junction_deviation = jd;
    }
    if (gcode->has_letter('Z')) {
        float jd = gcode->get_value('Z');
        // enforce minimum, -1 disables it and uses regular junction deviation
        if (jd <= -1.0F)
            jd = NAN;
        planner.z_junction_deviation = jd;
    }
    if (gcode->has_letter('S')) {
        float mps = gcode->get_value('S');
        // enforce minimum
        if (mps < 0.0F)
            mps = 0.0F;
        planner.minimum_planner_speed = mps;
    }
}

// M211 S1 or S0, or a report of where the limits are
void Robot::soft_endstops_gcode(Gcode *gcode)
{
    if(gcode->has_letter('S')) {
        soft_endstop_enabled= gcode->get_uint('S') == 1;
        return;
    }

    printk("Soft endstops are %s", soft_endstop_enabled ? "Enabled" : "Disabled");
    for (int i = X_AXIS; i <= Z_AXIS; ++i) {
        if(isnan(soft_endstop_min[i])) {
            printk(",%c min is disabled", 'X'+i);
        } else {
            printk(",%c min = %1.3f", 'X'+i, soft_endstop_min[i]);
        }
        if(isnan(soft_endstop_max[i])) {
            printk(",%c max is disabled", 'X'+i);
        } else {
            printk(",%c max = %1.3f", 'X'+i, soft_endstop_max[i]);
        }
        if(!is_homed(i)) {
            printk(",%c axis is not homed", 'X'+i);
        }
    }
    printk("\n");
}

// M220 S<percent>: scale every feedrate the program asks for
void Robot::speed_override(Gcode *gcode)
{
    if (!gcode->has_letter('S')) {
        printk("Speed factor at %6.2f %%\n", THECONVEYOR.feed_factor() * 100.0F);
        return;
    }

    float factor = gcode->get_value('S');
    // enforce minimum 10% speed
    if (factor < 10.0F) factor = 10.0F;
    // enforce maximum 10x speed
    if (factor > 1000.0F) factor = 1000.0F;
    THECONVEYOR.set_feed_factor(factor / 100.0F);
}

// M331, M332: the vacuum follows the spindle, or it does not
void Robot::vacuum_mode(Gcode *gcode)
{
    if (gcode->subcode() != 0) return;
    bool on= gcode->m() == 331;
    vacuum_mode_on.store(on, std::memory_order_relaxed);

    struct spindle_status ss;
    if (spindle_control != nullptr) {
        spindle_control->get_status(&ss);
        if (ss.state) SwitchPool::set_state(vacuum_checksum, on);
    }

    printk("turning vacuum mode %s\r\n", on ? "on" : "off");
}

// M400: nothing to do, the barrier already drained the queue
void Robot::wait_for_moves(Gcode *gcode)
{
}

// M665: whatever the arm solution takes, plus the segmentation settings
void Robot::arm_solution_gcode(Gcode *gcode)
{
    // the parameter args could be any letter each arm solution only accepts certain ones
    BaseSolution::arm_options_t options = gcode->get_args();
    options.erase('S'); // don't include the S
    options.erase('U'); // don't include the U
    if(options.size() > 0) {
        // set the specified options
        arm_solution->set_optional(options);
    }
    options.clear();
    if(arm_solution->get_optional(options)) {
        // foreach optional value
        for(auto &i : options) {
            // print all current values of supported options
            printk("%c: %8.4f ", i.first, i.second);
            printk("\n");
        }
    }

    if(gcode->has_letter('S')) { // set delta segments per second, not saved by M500
        this->delta_segments_per_second = gcode->get_value('S');
        printk("Delta segments set to %8.4f segs/sec\n", this->delta_segments_per_second);

    } else if(gcode->has_letter('U')) { // or set mm_per_line_segment, not saved by M500
        this->mm_per_line_segment = gcode->get_value('U');
        this->delta_segments_per_second = 0;
        printk("mm per line segment set to %8.4f\n", this->mm_per_line_segment);
    }
}

void Robot::process_move(Gcode *gcode, enum MOTION_MODE_T motion_mode)
{
    // we have a G0/G1/G2/G3 so extract parameters and apply offsets to get machine coordinate target
    // get XYZ and one E (which goes to the selected extruder)
    float param[4]{NAN, NAN, NAN, NAN};

    // process primary axis
    for(int i= X_AXIS; i <= Z_AXIS; ++i) {
        char letter= 'X'+i;
        if( gcode->has_letter(letter) ) {
            param[i] = this->to_millimeters(gcode->get_value(letter));
        }
    }

    float offset[3]{0,0,0};
    const bool rotated = !gcode->mcs && get_current_wcs_rotation() != 0.0F;
    const bool tilted_arc = rotated && this->plane_axis_2 != Z_AXIS;
    if(absolute_arc_centre) {
        wcs_t arc_w= mcs2wcs(arc_milestone);
        const float base[3]{
            gcode->mcs ? arc_milestone[X_AXIS] : std::get<X_AXIS>(arc_w),
            gcode->mcs ? arc_milestone[Y_AXIS] : std::get<Y_AXIS>(arc_w),
            gcode->mcs ? arc_milestone[Z_AXIS] : std::get<Z_AXIS>(arc_w),
        };
        for(int i= 0; i < 3; ++i)
            if(gcode->has_letter('I' + i)) offset[i]= this->to_millimeters(gcode->get_value('I' + i)) - base[i];
    } else {
        for(int i= 0; i < 3; ++i)
            if(gcode->has_letter('I' + i)) offset[i]= this->to_millimeters(gcode->get_value('I' + i));
    }
    if(rotated && !tilted_arc) rotate_wcs_delta(offset[X_AXIS], offset[Y_AXIS]);

    // calculate target in machine coordinates (less compensation transform which needs to be done after segmentation)
    float target[k_max_actuators];
    memcpy(target, machine_position, n_motors*sizeof(float));

    if(!gcode->mcs) {
        if (this->absolute_mode) {
            // refuse absolute WCS moves on an unhomed axis (both X and Y needed when rotated)
            const bool need_xy = rotated && (!isnan(param[X_AXIS]) || !isnan(param[Y_AXIS]));
            for(int i= X_AXIS; i <= Z_AXIS; ++i) {
                bool req = !isnan(param[i]) || (need_xy && i <= Y_AXIS);
                if(!req || is_homed(i) || !gcode_dispatch.homed_check_enabled()) continue;
                gcode->error_text= "not homed: $H first, or move with G53 or G91";
                return;
            }

            wcs_t cur_w = mcs2wcs(machine_position);
            wcs_t mc = wcs2mcs(wcs_t(
                !isnan(param[X_AXIS]) ? param[X_AXIS] : std::get<X_AXIS>(cur_w),
                !isnan(param[Y_AXIS]) ? param[Y_AXIS] : std::get<Y_AXIS>(cur_w),
                !isnan(param[Z_AXIS]) ? param[Z_AXIS] : std::get<Z_AXIS>(cur_w)));
            if(!isnan(param[X_AXIS]) || need_xy) target[X_AXIS] = std::get<X_AXIS>(mc);
            if(!isnan(param[Y_AXIS]) || need_xy) target[Y_AXIS] = std::get<Y_AXIS>(mc);
            if(!isnan(param[Z_AXIS])) target[Z_AXIS] = std::get<Z_AXIS>(mc);

        } else {
            float d[3]{
                isnan(param[X_AXIS]) ? 0.0F : param[X_AXIS],
                isnan(param[Y_AXIS]) ? 0.0F : param[Y_AXIS],
                isnan(param[Z_AXIS]) ? 0.0F : param[Z_AXIS],
            };
            if(rotated) rotate_wcs_delta(d[X_AXIS], d[Y_AXIS]);
            for(int i= X_AXIS; i <= Z_AXIS; ++i)
                if(d[i] != 0.0F) target[i] = machine_position[i] + d[i];
        }

    }else{
        // already in machine coordinates, we do not add wcs or tool offset for that
        for(int i= X_AXIS; i <= Z_AXIS; ++i) {
            if(!isnan(param[i])) target[i] = param[i];
        }
    }


    #if MAX_ROBOT_ACTUATORS > 3
    for (int i = A_AXIS; i < n_motors; ++i) {
        char letter = 'A' + i - A_AXIS;
        if (letter != 'B' && gcode->has_letter(letter)) {
            float p = gcode->get_value(letter);
            if(this->absolute_mode) {
                target[i]= p;
            }else{
                target[i]= p + machine_position[i];
            }
        }
    }
    #endif

    if (motion_mode != SEEK && this->inverse_time_mode) {
        if (!gcode->has_letter('F')) {
            flush_smoothing();
            gcode->error_text = "G93 requires F on every feed move";
            return;
        }
        float inv_feed = gcode->get_value('F');
        if (inv_feed <= 0.0F) {
            flush_smoothing();
            gcode->error_text = (inv_feed == 0.0F ? "Undefined feed rate" : "feed rate < 0");
            return;
        }
        this->inverse_feed_rate = inv_feed;
    } else if (gcode->has_letter('F')) {
        if (motion_mode == SEEK)
            this->seek_rate = this->to_millimeters(gcode->get_value('F'));
        else
            this->feed_rate = this->to_millimeters(gcode->get_value('F'));
    }

    if(gcode->has_letter('S')) {
        float next_s = gcode->get_value('S');
        if(next_s != s_value) flush_smoothing();
        s_value = next_s;
    }

    /*
	s_count = 1;
	int index = gcode->index_of_letter('S');
    if (index >= 0) {
		s_value = gcode->get_value_at_index(index);
		s_values[0] = s_value;

		index = gcode->index_of_letter(':', index + 1);
		if(index >= 0) {
			s_values[1] = gcode->get_value_at_index(index);
			s_count = 2;

			index = gcode->index_of_letter(':', index+1);
			if(index >= 0) {
				s_values[2] = gcode->get_value_at_index(index);
				s_count = 3;

				index = gcode->index_of_letter(':', index+1);
				if(index >= 0) {
					s_values[3] = gcode->get_value_at_index(index);
					s_count = 4;

					index = gcode->index_of_letter(':', index+1);
					if(index >= 0) {
						s_values[4] = gcode->get_value_at_index(index);
						s_count = 5;

						index = gcode->index_of_letter(':', index+1);
						if(index >= 0) {
							s_values[5] = gcode->get_value_at_index(index);
							s_count = 6;

							index = gcode->index_of_letter(':', index+1);
							if(index >= 0) {
								s_values[6] = gcode->get_value_at_index(index);
								s_count = 7;

								index = gcode->index_of_letter(':', index+1);
								if(index >= 0) {
									s_values[7] = gcode->get_value_at_index(index);
									s_count = 8;
								}
							}
						}
					}
				}
			}
		}
	}*/


    // S is modal When specified on a G0/1/2/3 command
    // if(gcode->has_letter('S')) {
    //	s_value = gcode->get_value('S');
    //}

    bool moved= false;

    // Perform any physical actions
    switch(motion_mode) {
        case NONE: break;

        case SEEK:
            moved = this->append_line(gcode, target, this->seek_rate / 60.0F, false);
            break;

        case LINEAR:
            moved = this->append_line(gcode, target,
                (this->inverse_time_mode ? this->inverse_feed_rate : this->feed_rate) / 60.0F, true);
            break;

        case CW_ARC:
        case CCW_ARC:
            // Note arcs are not currently supported by extruder based machines, as 3D slicers do not use arcs (G2/G3)
            if(gcode->has_letter('R') && !arc_radius_to_offset(gcode, target, motion_mode, offset)) {
                flush_smoothing();
                gcode->error_text= "arc radius too small for the endpoints";
                return;
            }
            moved = this->compute_arc(gcode, offset, target, motion_mode);
            break;
    }

    if(!gcode->error_text.empty()) {
        // segments queued before the refusal still run; take the position from where they end
        if(moved) {
            THECONVEYOR.wait_for_idle();
            reset_position_from_current_actuator_position();
            memcpy(arc_milestone, machine_position, sizeof(arc_milestone));
        }
        return;
    }

    if(moved) {
        // needed to act as start of next arc command
        memcpy(arc_milestone, target, sizeof(arc_milestone));
        // set machine_position to the calculated target
        memcpy(machine_position, target, n_motors * sizeof(float));
    }
}

// R > 0 takes the short arc, R < 0 the long one
bool Robot::arc_radius_to_offset(Gcode *gcode, const float target[], MOTION_MODE_T mode, float offset[3])
{
    float r= this->to_millimeters(gcode->get_value('R'));
    float dx, dy;
    if(!gcode->mcs && this->plane_axis_2 != Z_AXIS && get_current_wcs_rotation() != 0.0F) {
        wcs_t s= mcs2wcs(arc_milestone);
        wcs_t t= mcs2wcs(target);
        float sa[3]{std::get<X_AXIS>(s), std::get<Y_AXIS>(s), std::get<Z_AXIS>(s)};
        float ta[3]{std::get<X_AXIS>(t), std::get<Y_AXIS>(t), std::get<Z_AXIS>(t)};
        dx= ta[plane_axis_0] - sa[plane_axis_0];
        dy= ta[plane_axis_1] - sa[plane_axis_1];
    } else {
        dx= target[plane_axis_0] - arc_milestone[plane_axis_0];
        dy= target[plane_axis_1] - arc_milestone[plane_axis_1];
    }
    float chord2= dx * dx + dy * dy;
    if(chord2 == 0.0F) return false; // a full circle needs I/J, R cannot say which one

    float h2= r * r - chord2 / 4.0F;
    if(h2 < 0.0F) return false;
    float h= sqrtf(h2) / sqrtf(chord2);
    // the perpendicular points left of the chord; CW with R > 0 and CCW with R < 0 take the other side
    bool cw= (mode == CW_ARC) ^ (plane_axis_2 == Y_AXIS);
    if(cw == (r > 0.0F)) h= -h;
    offset[plane_axis_0]= dx / 2.0F - dy * h;
    offset[plane_axis_1]= dy / 2.0F + dx * h;
    offset[plane_axis_2]= 0.0F;
    return true;
}

// reset the machine position for all axis. Used for homing.
// after homing we supply the cartesian coordinates that the head is at when homed,
// however for Z this is the compensated machine position (if enabled)
// So we need to apply the inverse compensation transform to the supplied coordinates to get the correct machine position
// this will make the results from M114 and ? consistent after homing.
// This works for cases where the Z endstop is fixed on the Z actuator and is the same regardless of where XY are.
void Robot::reset_axis_position(float x, float y, float z)
{
    drop_smoothing();
    // set both the same initially
    compensated_machine_position[X_AXIS]= machine_position[X_AXIS] = x;
    compensated_machine_position[Y_AXIS]= machine_position[Y_AXIS] = y;
    compensated_machine_position[Z_AXIS]= machine_position[Z_AXIS] = z;

    if(compensation_fn fn= compensationTransform.load(std::memory_order_acquire)) {
        // apply inverse transform to get machine_position
        fn(machine_position, true, false);
    }
    memcpy(arc_milestone, machine_position, sizeof(arc_milestone));

    // now set the actuator positions based on the supplied compensated position
    ActuatorCoordinates actuator_pos;
    arm_solution->cartesian_to_actuator(this->compensated_machine_position, actuator_pos);
    for (size_t i = X_AXIS; i <= Z_AXIS; i++)
        actuators[i]->change_last_milestone(actuator_pos[i]);
}

// Reset the position for an axis (used in homing, and to reset extruder after suspend)
void Robot::reset_axis_position(float position, int axis)
{
    compensated_machine_position[axis] = position;
    if(axis <= Z_AXIS) {
        reset_axis_position(compensated_machine_position[X_AXIS], compensated_machine_position[Y_AXIS], compensated_machine_position[Z_AXIS]);

#if MAX_ROBOT_ACTUATORS > 3
    }else if(axis < n_motors) {
        // ABC and/or extruders need to be set as there is no arm solution for them
        machine_position[axis]= compensated_machine_position[axis]= position;
        actuators[axis]->change_last_milestone(machine_position[axis]);
#endif
    }
}

// similar to reset_axis_position but directly sets the actuator positions in actuators units (eg mm for cartesian, degrees for rotary delta)
// then sets the axis positions to match. currently only called from Endstops.cpp
void Robot::reset_actuator_position(const ActuatorCoordinates &ac)
{
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        if(!isnan(ac[i])) actuators[i]->change_last_milestone(ac[i]);
    }

    // now correct axis positions then recorrect actuator to account for rounding
    reset_position_from_current_actuator_position();
}

// Use FK to find out where actuator is and reset to match
// TODO maybe we should only reset axis that are being homed unless this is due to a ON_HALT
void Robot::set_wcs_position(uint8_t axis, float to)
{
    if(axis > Z_AXIS) return;

    float o[3];
    std::tie(o[X_AXIS], o[Y_AXIS], o[Z_AXIS]) = get_g92_offset();

    wcs_t pos= mcs2wcs(machine_position);
    const float at[3]{std::get<X_AXIS>(pos), std::get<Y_AXIS>(pos), std::get<Z_AXIS>(pos)};

    o[axis] += to - at[axis];
    persist.set_g92_offset(o[X_AXIS], o[Y_AXIS], o[Z_AXIS]);
}

void Robot::reset_position_from_current_actuator_position()
{
    drop_smoothing();
    ActuatorCoordinates actuator_pos;
    for (size_t i = X_AXIS; i < n_motors; i++) {
        // NOTE actuator::current_position is curently NOT the same as actuator::machine_position after an abrupt abort
        actuator_pos[i] = actuators[i]->get_current_position();
//		if (fabsf(actuator_pos[i] - machine_position[i]) > 0.01F)  {
//			printk("Reset %c position from %1.3f to %1.3f\n", 'X' + i, machine_position[i], actuator_pos[i]);
//		}

    }

    // discover machine position from where actuators actually are
    arm_solution->actuator_to_cartesian(actuator_pos, compensated_machine_position);
    memcpy(machine_position, compensated_machine_position, sizeof machine_position);
//    printk("[%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f]\n",
//    		actuator_pos[0], actuator_pos[1], actuator_pos[2], machine_position[0], machine_position[1], machine_position[2], compensated_machine_position[0], compensated_machine_position[1], compensated_machine_position[2]);


    // compensated_machine_position includes the compensation transform so we need to get the inverse to get actual machine_position
    if(compensation_fn fn= compensationTransform.load(std::memory_order_acquire)) fn(machine_position, true, false); // get inverse compensation transform
    memcpy(arc_milestone, machine_position, sizeof(arc_milestone));

    // now reset actuator::machine_position, NOTE this may lose a little precision as FK is not always entirely accurate.
    // NOTE This is required to sync the machine position with the actuator position, we do a somewhat redundant cartesian_to_actuator() call
    // to get everything in perfect sync.
    arm_solution->cartesian_to_actuator(compensated_machine_position, actuator_pos);
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        actuators[i]->change_last_milestone(actuator_pos[i]);
    }


//    printk("[%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f]\n",
//    		actuator_pos[0], actuator_pos[1], actuator_pos[2], machine_position[0], machine_position[1], machine_position[2], compensated_machine_position[0], compensated_machine_position[1], compensated_machine_position[2]);

    // Handle extruders and/or ABC axis
    #if MAX_ROBOT_ACTUATORS > 3
    for (int i = A_AXIS; i < n_motors; i++) {
        // ABC and/or extruders just need to set machine_position and compensated_machine_position
        float ap= actuator_pos[i];
        machine_position[i]= compensated_machine_position[i]= ap;
        actuators[i]->change_last_milestone(actuator_pos[i]); // this updates the last_milestone in the actuator
    }
    #endif
}

float Robot::full_accel(size_t axis) const
{
    float ma = actuators[axis]->get_acceleration();
    return isnan(ma) ? default_acceleration : ma;
}

// axis i's limit on block b's acceleration along its path at speed v; 3 is the block's own
float Robot::accel_term(const Block &b, uint8_t i, float v) const
{
    if (i == 3)
        return b.acceleration;

    float s = b.share[i];
    if (s <= 0.0F)
        return INFINITY;

    return torque[i].of(full_accel(i), v * s) / (s * StepCompress::k_peak_over_mean);
}

float Robot::path_accel(const Block &b, float v) const
{
    float a = accel_term(b, 3, v);
    for (uint8_t i = 0; i < 3; i++)
        a = std::min(a, accel_term(b, i, v));
    return a;
}

uint8_t Robot::accel_knots(const Block &b, float w[], float a[]) const
{
    // the axes' limits at speed v, the block's own in t[3]
    auto terms = [&](float v, float t[4]) {
        for (uint8_t i = 0; i < 3; i++)
            t[i] = accel_term(b, i, v);
        t[3] = b.acceleration;
    };
    auto lowest = [](const float t[4]) {
        uint8_t low = 3;
        for (uint8_t i = 0; i < 3; i++) {
            if (t[i] < t[low])
                low = i;
        }
        return low;
    };

    float at[7];
    uint8_t n = 0;
    at[n++] = 0.0F;
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        float s = b.share[i];
        if (s <= 0.0F || !torque[i].on())
            continue;

        at[n++] = torque[i].knee / s;
        at[n++] = torque[i].end / s;
    }
    for (uint8_t i = 1; i < n; i++) {
        float key = at[i];
        uint8_t j = i;
        while (j > 0 && at[j - 1] > key) {
            at[j] = at[j - 1];
            j--;
        }
        at[j] = key;
    }

    // between two of these each term is linear in speed^2: where the lowest changes, the two
    // cross
    float tl[4], tr[4];
    terms(at[0], tl);
    uint8_t m = 0;
    w[m] = at[0] * at[0];
    a[m] = tl[lowest(tl)];
    m++;
    for (uint8_t k = 1; k < n; k++) {
        if (at[k] <= at[k - 1])
            continue;

        float l = at[k - 1], r = at[k];
        terms(r, tr);
        uint8_t i = lowest(tl), j = lowest(tr);
        if (i != j) {
            float dl = tl[i] - tl[j];
            float dr = tr[i] - tr[j];
            float x = l * l + (r * r - l * l) * dl / (dl - dr);
            if (x > l * l && x < r * r) {
                float tx[4];
                terms(sqrtf(x), tx);
                w[m] = x;
                a[m] = tx[lowest(tx)];
                m++;
            }
        }
        w[m] = r * r;
        a[m] = tr[lowest(tr)];
        m++;
        memcpy(tl, tr, sizeof(tl));
    }
    return m;
}

// what each of X, Y and Z travels of a curve, at most: the larger of its shares at the two ends
void Robot::curve_travel(const Curve &c, float travel[]) const
{
    // a cubic can turn further between its ends
    uint8_t n = c.cubic() ? Curve::k_samples : 2;
    for (size_t i = X_AXIS; i <= Z_AXIS; i++)
        travel[i] = 0.0F;
    for (uint8_t j = 0; j < n; j++) {
        float t[3];
        c.direction((float)j / (n - 1), t);
        for (size_t i = X_AXIS; i <= Z_AXIS; i++)
            travel[i] = std::max(travel[i], fabsf(t[i]) * c.length);
    }
}

// the speed the axes' and the path's maximum speeds allow a move of these travels
float Robot::axis_cap(const float travel[], float distance) const
{
    float cap = INFINITY;
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        if (max_speeds[i] > 0 && travel[i] > 0.0F)
            cap = std::min(cap, max_speeds[i] * distance / travel[i]);
    }
    if (this->max_speed > 0)
        cap = std::min(cap, this->max_speed);

    return cap;
}

// The axes' accelerations at the speed a move can reach, and that speed: up to `speed`, or on
// a curve less, where its bend holds it down at the derated accelerations. Slower gives more
// acceleration and so a higher bend limit: the speed where the two meet, by bisection.
float Robot::reachable(const Curve *curve, const float travel[], float distance, float speed,
                       float axis_accel[3]) const
{
    auto derate_at = [&](float v) {
        for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
            float speed = distance > 0.0F ? v * travel[i] / distance : 0.0F;
            axis_accel[i] = torque[i].of(full_accel(i), speed);
        }
    };
    derate_at(speed);
    if (curve == nullptr || curve->bend_limit(axis_accel, reversal_accel) >= speed)
        return speed;

    float lo = 0.0F, hi = speed;
    for (int i = 0; i < 12; i++) {
        float mid = 0.5F * (lo + hi);
        derate_at(mid);
        if (curve->bend_limit(axis_accel, reversal_accel) >= mid)
            lo = mid;
        else
            hi = mid;
    }
    derate_at(lo);
    return lo;
}

// Convert target (in machine coordinates) to machine_position, then convert to actuator position and append this to the planner
// target is in machine coordinates without the compensation transform, however we save a compensated_machine_position that includes
// all transforms and is what we actually convert to actuator positions
bool Robot::append_milestone(const float target[], float rate_mm_s, Gcode *gcode, bool cutting,
                             const Curve *curve, const ArcLimit *arc, uint32_t mark_override, bool mcs)
{
    PROFILE("append_milestone");
    float deltas[k_max_actuators];
    float transformed_target[k_max_actuators]; // adjust target for bed compensation
    float unit_vec[Planner::k_metric_axes];

    // unity transform by default
    memcpy(transformed_target, target, n_motors*sizeof(float));

    // check function pointer and call if set to transform the target to compensate for bed
    // G53 machine-coordinate moves (ATC, clearance, parking) and delta_move bypass workpiece compensation
    if(compensation_fn fn= compensationTransform.load(std::memory_order_acquire)) {
        if(!mcs && (gcode == nullptr || !gcode->mcs)) {
            // some compensation strategies can transform XYZ, some just change Z
            fn(transformed_target, false, false);
        }
    }

    if(!within_soft_limits(transformed_target, gcode)) return false;
    if(!clear_of_keepout(compensated_machine_position, transformed_target, gcode)) return false;

    bool move= false;
    float sos= 0; // sum of squares for just primary axis (XYZ usually)

    // find distance moved by each axis, use transformed target from the current compensated machine position
    for (size_t i = 0; i < n_motors; i++) {
        deltas[i] = transformed_target[i] - compensated_machine_position[i];
        if(fabsf(deltas[i]) < 0.00001F) continue;
        // at least one non zero delta
        move = true;
        if(i < Planner::k_metric_axes) {
            sos += deltas[i] * deltas[i];
        }
    }

    // nothing moved
    if(!move) return false;

    // Unified 4D metric covers X, Y, Z, A; only B-only moves are auxiliary_move
    bool auxilliary_move= true;
    for (size_t i = 0; i < Planner::k_metric_axes && i < n_motors; ++i) {
        if(fabsf(deltas[i]) >= 0.00001F) {
            auxilliary_move= false;
            break;
        }
    }

    float distance= auxilliary_move ? 0 : sqrtf(sos);

    // a curve's axes travel at most as far as their share at either end of it says
    float travel[3];
    for (size_t i = X_AXIS; i <= Z_AXIS; i++)
        travel[i]= fabsf(deltas[i]);
    if (curve != nullptr && !auxilliary_move) {
        distance= curve->length;
        curve_travel(*curve, travel);
        float t0[3];
        curve->direction(0.0F, t0);
        for (size_t i = X_AXIS; i <= Z_AXIS; i++)
            deltas[i]= t0[i] * distance;
    }

    // it is unlikely but we need to protect against divide by zero, so ignore insanely small moves here
    // as the last milestone won't be updated we do not actually lose any moves as they will be accounted for in the next move
    if (!auxilliary_move && distance < 0.00001F) return false;

    // F and what the axes allow are kept apart: the feed override scales F, never the limit
    float feed = rate_mm_s;
    float cap = INFINITY;
    if (!auxilliary_move) {
        for (size_t i = X_AXIS; i < Planner::k_metric_axes; i++) {
            unit_vec[i] = (i >= n_motors || (curve != nullptr && i > Z_AXIS)) ? 0.0F : (deltas[i] / distance);

            // Do not move faster than the configured cartesian limits for XYZ
            if (i <= Z_AXIS && max_speeds[i] > 0 && travel[i] > 0.0F)
                cap = std::min(cap, max_speeds[i] * distance / travel[i]);
        }

        if (this->max_speed > 0)
            cap = std::min(cap, this->max_speed);
        if (arc != nullptr)
            cap = std::min(cap, arc->speed);
        else if (curve != nullptr) {
            float bend_cap[3];
            cap = std::min(cap, reachable(curve, travel, distance, cap, bend_cap));
        }

        // In G94 cutting moves involving A, scale feed from workpiece surface length to 4D metric length
#if MAX_ROBOT_ACTUATORS > 3
        if (cutting && !this->inverse_time_mode && n_motors > A_AXIS && fabsf(deltas[A_AXIS]) >= 0.00001F) {
            wcs_t curr_wpos = this->mcs2wcs(wcs_t(target[X_AXIS], target[Y_AXIS], target[Z_AXIS]));
            float r = hypotf(std::get<Y_AXIS>(curr_wpos), std::get<Z_AXIS>(curr_wpos));
            float a_mm_per_deg = r > 1e-4F ? (2.0F * PI * r / 360.0F) : 1.0F;
            float a_surf = a_mm_per_deg * deltas[A_AXIS];
            float l_surf = sqrtf(deltas[X_AXIS]*deltas[X_AXIS] + deltas[Y_AXIS]*deltas[Y_AXIS]
                                 + deltas[Z_AXIS]*deltas[Z_AXIS] + a_surf * a_surf);
            if (l_surf > 1e-6F) {
                feed *= distance / l_surf;
            }
        }
#endif
    }
    rate_mm_s = std::min(feed, cap);

    // find actuator position given the machine position, use actual adjusted target
    ActuatorCoordinates actuator_pos;
    if(!disable_arm_solution) {
        arm_solution->cartesian_to_actuator( transformed_target, actuator_pos );
        // some arm solutions can indicate a halt if the calcs go bad
    }else{
        // basically the same as cartesian, would be used for special homing situations like for scara
        for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
            actuator_pos[i] = transformed_target[i];
        }
    }

#if MAX_ROBOT_ACTUATORS > 3
    for (size_t i = A_AXIS; i < n_motors; i++) {
        actuator_pos[i]= transformed_target[i];
    }
    if (auxilliary_move) {
        sos = 0;
        for (size_t i = Planner::k_metric_axes; i < n_motors; i++) {
            float d= actuator_pos[i] - actuators[i]->get_last_milestone();
            sos += d * d;
        }
        distance = sqrtf(sos);
        if (distance < 0.00001F) return false;
    }
#endif

    DEBUG_PRINTF("distance: %f, aux_move: %d\n", distance, auxilliary_move);

    float axis_accel[3];
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        float ma = actuators[i]->get_acceleration();
        axis_accel[i] = isnan(ma) ? default_acceleration : ma;
    }
    float acceleration = INFINITY;

    float isecs = distance / rate_mm_s;

	// check per-actuator speed limits
	for (size_t actuator = 0; actuator < n_motors; actuator++) {
		if (auxilliary_move && actuator < Planner::k_metric_axes) continue;

		float d = fabsf(actuator_pos[actuator] - actuators[actuator]->get_last_milestone());
		if (curve != nullptr && actuator <= Z_AXIS)
			d = travel[actuator];
		if (d < 0.00001F || !actuators[actuator]->is_selected()) continue; // no realistic movement for this actuator

		float actuator_rate = d / isecs;

		float allowed = rate_mm_s * actuators[actuator]->get_max_rate() / actuator_rate;
		cap = std::min(cap, allowed);
		if (actuator_rate > actuators[actuator]->get_max_rate()) {
			rate_mm_s = allowed;
			isecs = distance / rate_mm_s;
			DEBUG_PRINTF("new rate: %f - %d\n", rate_mm_s, actuator);
		}

		DEBUG_PRINTF("act: %d, d: %f, distance: %f, actrate: %f, rate: %f, secs: %f, acc: %f\n", actuator, d, distance, actuator_rate, rate_mm_s, 1/isecs, acceleration);

		// adjust acceleration to lowest found, for all actuators as this also corrects
		// the math for a tiny X move and large A move
		float ma = actuator <= Z_AXIS ? axis_accel[actuator] : actuators[actuator]->get_acceleration();
		if (isnan(ma))
			continue;

		acceleration = std::min(acceleration, ma * distance / d);
	}
	if (isinf(acceleration))
		acceleration = default_acceleration;

    // Append the block to the planner
    // NOTE that distance here should be either the distance travelled by the XYZ axis, or the E mm travel if a solo E move
    // NOTE this call blocks until there is room in the block queue
    float share[3] = {0.0F, 0.0F, 0.0F};
    float bend_accel[3];
    // at the fastest the block can run with any feed override
    reachable(nullptr, travel, distance, auxilliary_move ? 0.0F : cap, bend_accel);
    if (!auxilliary_move) {
        for (size_t i = X_AXIS; i <= Z_AXIS; i++)
            share[i] = arc != nullptr ? arc->share[i] : travel[i] / distance;
    }
    if(planner.append_block( actuator_pos, n_motors, feed, cap, distance,
                                        auxilliary_move ? nullptr : unit_vec, acceleration,
                                        share, bend_accel, s_value, cutting,
                                        gcode != nullptr ? gcode->mark : mark_override, curve)) {
        // this is the new compensated machine position
        memcpy(this->compensated_machine_position, transformed_target, n_motors * sizeof(float));
        return true;
    }

    // no actual move, should never happen
    return false;
}

// Used to plan a single move used by things like endstops when homing, zprobe, extruder firmware retracts etc.
bool Robot::delta_move(const float *delta, float rate_mm_s, uint8_t naxis)
{
    if(machine_task.interrupted()) return false;
    flush_smoothing();

    // catch negative or zero feed rates
    if(rate_mm_s <= 0.0F) {
        return false;
    }

    // get the absolute target position in actuator/compensated space so a residual
    // compensation offset on XYZ never turns a pure auxiliary move (e.g. ATC clamp)
    // into a sub-micron primary move
    float target[k_max_actuators];
    memcpy(target, compensated_machine_position, n_motors*sizeof(float));

    // add in the deltas to get new target
    for (int i= 0; i < naxis; i++) {
        target[i] += delta[i];
    }

    if(append_milestone(target, rate_mm_s, nullptr, false, nullptr, nullptr, 0, true)) {
         bool xyz_moved= false;
         for (int i= 0; i < naxis; i++) {
             machine_position[i] += delta[i];
             if(i < 3) {
                 arc_milestone[i] += delta[i];
                 if(delta[i] != 0.0F) xyz_moved= true;
             }
         }
         if(xyz_moved) {
             if(compensation_fn fn= compensationTransform.load(std::memory_order_acquire)) {
                 memcpy(machine_position, compensated_machine_position, 3 * sizeof(float));
                 fn(machine_position, true, false);
                 memcpy(arc_milestone, machine_position, 3 * sizeof(float));
             }
         }
         return true;
    }

    return false;
}

// plan the move and return once the machine stands still, so the caller can read or switch hardware
bool Robot::delta_move_watch(const float *delta, float rate_mm_s, uint8_t naxis, Watch &w)
{
    if(!THECONVEYOR.wait_for_idle()) return false;   // the watch must not see a block queued before it
    w.arm();
    step_ticker.set_watch(&w);
    bool ok= delta_move(delta, rate_mm_s, naxis);
    if(ok) THECONVEYOR.wait_for_idle();
    step_ticker.set_watch(nullptr);
    return ok && !machine_task.interrupted();
}

bool Robot::delta_move_sync(const float *delta, float rate_mm_s, uint8_t naxis)
{
    if(!delta_move(delta, rate_mm_s, naxis)) return false;
    THECONVEYOR.wait_for_idle();
    return !machine_task.interrupted();
}

// refuse a target outside the soft limits of a homed axis
bool Robot::within_soft_limits(const float transformed_target[], Gcode *gcode)
{
    if(!soft_endstop_enabled || step_ticker.watching()) return true;
    for (int i = 0; i <= Z_AXIS; ++i) {
        if(!is_homed(i)) continue;
        if(!(!isnan(soft_endstop_min[i]) && transformed_target[i] < soft_endstop_min[i]) &&
           !(!isnan(soft_endstop_max[i]) && transformed_target[i] > soft_endstop_max[i])) continue;
        if(!cfg.soft_endstop_halt) {
            printk("error:soft limit %c exceeded, move ignored\n", i+'X');
        } else if(gcode == nullptr) {
            printk("error:soft limit %c exceeded\n", i+'X');
        } else {
            gcode->error_text= std::string("soft limit ") + char('X' + i) + " exceeded";
        }
        return false;
    }
    return true;
}

float Robot::get_keepout_reach() const
{
    float tz= persist.tool_z();
    return isnan(cfg.keepout_tool_z) || tz == 0 ? 0 : tz - cfg.keepout_tool_z;
}

// Returns the 0-based index of the first keepout zone hit (inflated by pad), or -1 if clear.
int Robot::keepout_hit(const float from[], const float to[], float pad) const
{
    if(!keepout_on || !is_homed_all_axes() || step_ticker.watching()) return -1;

    // the position is the spindle nose, so the zones shift with how far the tool reaches past it
    float reach= get_keepout_reach();
    float tip_from[3]{from[X_AXIS], from[Y_AXIS], from[Z_AXIS] - reach};
    float tip_to[3]{to[X_AXIS], to[Y_AXIS], to[Z_AXIS] - reach};
    bool not_lower= pad == 0.0F && tip_to[X_AXIS] == tip_from[X_AXIS] &&
                    tip_to[Y_AXIS] == tip_from[Y_AXIS] && tip_to[Z_AXIS] >= tip_from[Z_AXIS];

    for (uint8_t n = 0; n < k_keepout_zones; n++) {
        if(!keepout_zone_enabled(n)) continue;
        KeepOut z= keepout[n].unpack();
        if(z.unbounded()) continue;
        if(pad > 0.0F) {
            for (int i = 0; i < 3; i++) {
                if(!std::isnan(z.min[i])) z.min[i]-= pad;
                if(!std::isnan(z.max[i])) z.max[i]+= pad;
            }
        }
        if(z.contains(tip_from) ? not_lower : !z.crossed(tip_from, tip_to)) continue;
        return n;
    }
    return -1;
}

// the zones are for the tool tip, the lowest point of the spindle; a probe stops on contact, so it may enter
bool Robot::clear_of_keepout(const float from[], const float to[], Gcode *gcode)
{
    int hit= keepout_hit(from, to, 0.0F);
    if(hit < 0) return true;

    char msg[96];
    snprintf(msg, sizeof(msg), "G22 zone %u in the way (%.1f,%.1f,%.1f -> %.1f,%.1f,%.1f)",
             (unsigned)hit + 1,
             from[X_AXIS], from[Y_AXIS], from[Z_AXIS],
             to[X_AXIS], to[Y_AXIS], to[Z_AXIS]);
    if(gcode == nullptr) {
        printk("error:%s\n", msg);
    } else {
        gcode->error_text= msg;
    }
    return false;
}

bool Robot::smoothable(const float target[], bool cutting, const Gcode *gcode) const
{
    if(!cutting || this->inverse_time_mode || compensationTransform != nullptr || planner.tolerance <= 0.0F)
        return false;
    if(gcode != nullptr && (gcode->mcs || gcode->no_smooth))
        return false;
    for (uint8_t i = A_AXIS; i < n_motors; i++) {
        if(fabsf(target[i] - machine_position[i]) >= 1e-5F)
            return false;
    }
    if(keepout_hit(machine_position, target, planner.tolerance) >= 0)
        return false;
    return true;
}

void Robot::emit_smoothed(const float to[3], const Curve *c, float rate, uint32_t mark)
{
    float full[k_max_actuators];
    memcpy(full, compensated_machine_position, n_motors * sizeof(float));
    if(c != nullptr && c->cubic()) {
        float sb[3], sc[3], sd[3];
        for (uint8_t i = X_AXIS; i <= Z_AXIS; i++) {
            float spm= actuators[i]->get_steps_per_mm();
            sb[i]= c->b[i] * spm;
            sc[i]= c->c[i] * spm;
            sd[i]= c->d[i] * spm;
        }
        uint32_t pieces= (uint32_t)(Block::peak_rate(sb, sc, sd, 3) / (Block::k_cubic_steps - 16)) + 1;
        if(pieces > 1) {
            float origin[3]{full[X_AXIS], full[Y_AXIS], full[Z_AXIS]};
            for (uint32_t k = 0; k < pieces; k++) {
                float u0= (float)k / pieces;
                float u1= (float)(k + 1) / pieces;
                Curve sub= c->piece(u0, u1);
                float pt[3];
                if(k + 1 < pieces) c->at(origin, u1, pt);
                else { pt[0]= to[0]; pt[1]= to[1]; pt[2]= to[2]; }
                full[X_AXIS]= pt[0]; full[Y_AXIS]= pt[1]; full[Z_AXIS]= pt[2];
                append_milestone(full, rate, nullptr, true, &sub, nullptr, mark);
            }
            return;
        }
    }
    full[X_AXIS]= to[0]; full[Y_AXIS]= to[1]; full[Z_AXIS]= to[2];
    append_milestone(full, rate, nullptr, true, c, nullptr, mark);
}

void Robot::flush_smoothing()
{
    if(!smoother.pending())
        return;

    SmoothSink sink{this};
    smoother.flush(sink);
}

// Append a move to the queue ( cutting it into segments if needed )
bool Robot::append_line(Gcode *gcode, const float target[], float rate_mm_s, bool cutting)
{
    // checked before segmenting, otherwise the segments inside the limit run before the refusal
    float transformed_target[k_max_actuators];
    memcpy(transformed_target, target, n_motors*sizeof(float));
    if(compensation_fn fn= compensationTransform.load(std::memory_order_acquire)) fn(transformed_target, false, false);
    if(!within_soft_limits(transformed_target, gcode)) { flush_smoothing(); return false; }
    const float *keepout_from= smoother.pending() ? machine_position : compensated_machine_position;
    if(!clear_of_keepout(keepout_from, transformed_target, gcode)) { flush_smoothing(); return false; }

    // catch negative or zero feed rates and return the same error as GRBL does
    if(rate_mm_s <= 0.0F) {
        flush_smoothing();
        gcode->error_text= (rate_mm_s == 0 ? "Undefined feed rate" : "feed rate < 0");
        return false;
    }

    // Find out the distance for this move in XYZ in MCS
    float dx= target[X_AXIS] - machine_position[X_AXIS];
    float dy= target[Y_AXIS] - machine_position[Y_AXIS];
    float dz= target[Z_AXIS] - machine_position[Z_AXIS];
    float millimeters_of_travel = sqrtf(dx * dx + dy * dy + dz * dz);

#if MAX_ROBOT_ACTUATORS > 3
    float da = n_motors > A_AXIS ? (target[A_AXIS] - machine_position[A_AXIS]) : 0.0F;
#else
    float da = 0.0F;
#endif
    float metric_travel = sqrtf(dx * dx + dy * dy + dz * dz + da * da);

    if(millimeters_of_travel < 0.00001F) {
        flush_smoothing();
        if (cutting && this->inverse_time_mode) {
            float aux_dist = metric_travel;
            if (aux_dist < 0.00001F) {
                float aux_sos = 0.0F;
                for (size_t i = Planner::k_metric_axes; i < n_motors; i++) {
                    float d = target[i] - machine_position[i];
                    aux_sos += d * d;
                }
                aux_dist = sqrtf(aux_sos);
            }
            if (aux_dist < 0.00001F) return false;
            rate_mm_s *= aux_dist;
        } else if(!cutting && (gcode == nullptr || !gcode->has_letter('F')) &&
           n_motors > A_AXIS && fabsf(da) >= 0.00001F) {
            rate_mm_s = actuators[A_AXIS]->get_max_rate();
        }
        return this->append_milestone(target, rate_mm_s, gcode, cutting);
    }

    if (cutting && this->inverse_time_mode) {
        rate_mm_s *= metric_travel;
    } else if (!cutting && (gcode == nullptr || !gcode->has_letter('F')) && fabsf(da) >= 0.00001F) {
        // Rapid XYZ+A: scale seek_rate from XYZ to 4D metric so A isn't throttled below its max_rate
        rate_mm_s *= metric_travel / millimeters_of_travel;
    }

    if(smoothable(target, cutting, gcode)) {
        SmoothSink sink{this};
        smoother.offer(machine_position, target, rate_mm_s, planner.tolerance,
                       gcode != nullptr ? gcode->mark : 0, us_ticker_read(), sink);
        return true;
    }

    flush_smoothing();

    /*
        For extruders, we need to do some extra work to limit the volumetric rate if specified...
        If using volumetric limts we need to be using volumetric extrusion for this to work as Ennn needs to be in mm³ not mm
        We ask Extruder to do all the work but we need to pass in the relevant data.
        NOTE we need to do this before we segment the line (for deltas)
    */

    // a straight line needs segments only when a compensation transform is active
    // In delta robots either mm_per_line_segment can be used OR delta_segments_per_second
    // The latter is more efficient and avoids splitting fast long lines into very small segments, like initial z move to 0, it is what Johanns Marlin delta port does
    uint16_t segments;

    if(!compensationTransform || this->disable_segmentation ||
       (!cfg.segment_z_moves && !gcode->has_letter('X') && !gcode->has_letter('Y'))) {
        segments= 1;

    } else if(this->delta_segments_per_second > 1.0F) {
        // enabled if set to something > 1, it is set to 0.0 by default
        // segment based on current speed and requested segments per second
        // the faster the travel speed the fewer segments needed
        // NOTE rate is mm/sec and we take into account any speed override
        float seconds = millimeters_of_travel / rate_mm_s;
        segments = max(1.0F, ceilf(this->delta_segments_per_second * seconds));
        // TODO if we are only moving in Z on a delta we don't really need to segment at all

    } else {
        if(this->mm_per_line_segment == 0.0F) {
            segments = 1; // don't split it up
        } else {
            segments = ceilf( millimeters_of_travel / this->mm_per_line_segment);
        }
    }

    bool moved= false;
    if (segments > 1) {
        // A vector to keep track of the endpoint of each segment
        float segment_delta[k_max_actuators];
        float segment_end[k_max_actuators];
        memcpy(segment_end, machine_position, n_motors*sizeof(float));

        // How far do we move each segment?
        for (int i = 0; i < n_motors; i++)
            segment_delta[i] = (target[i] - machine_position[i]) / segments;

        // segment 0 is already done - it's the end point of the previous move so we start at segment 1
        // We always add another point after this loop so we stop at segments-1, ie i < segments
        for (int i = 1; i < segments; i++) {
            if(machine_task.interrupted()) return false; // don't queue any more segments
            for (int j = 0; j < n_motors; j++)
                segment_end[j] += segment_delta[j];

            // Append the end of this segment to the queue
            // this can block waiting for free block queue or if in feed hold
            bool b= this->append_milestone(segment_end, rate_mm_s, gcode, cutting);
            if(!gcode->error_text.empty()) return moved;
            moved= moved || b;
        }
    }

    // Append the end of this full move to the queue
    if(this->append_milestone(target, rate_mm_s, gcode, cutting)) moved= true;

    return moved;
}


// Append an arc to the queue ( cutting it into segments as needed )
// TODO does not support any E parameters so cannot be used for 3D printing.
bool Robot::append_arc(Gcode * gcode, const float target[], const float offset[], float radius, bool is_clockwise, bool cutting )
{
    float rate_mm_s = (cutting && this->inverse_time_mode ? this->inverse_feed_rate : this->feed_rate) / 60.0F;
    // catch negative or zero feed rates and return the same error as GRBL does
    if(rate_mm_s <= 0.0F) {
        gcode->error_text= (rate_mm_s == 0 ? "Undefined feed rate" : "feed rate < 0");
        return false;
    }

    // Scary math.
    // We need to use arc_milestone here to get accurate arcs as previous machine_position may have been skipped due to small movements
    const bool tilted = !gcode->mcs && this->plane_axis_2 != Z_AXIS && get_current_wcs_rotation() != 0.0F;
    float start_p[3]{this->arc_milestone[0], this->arc_milestone[1], this->arc_milestone[2]};
    float end_p[3]{target[0], target[1], target[2]};
    if(tilted) {
        wcs_t s= mcs2wcs(this->arc_milestone);
        wcs_t t= mcs2wcs(target);
        start_p[0]= std::get<X_AXIS>(s); start_p[1]= std::get<Y_AXIS>(s); start_p[2]= std::get<Z_AXIS>(s);
        end_p[0]= std::get<X_AXIS>(t); end_p[1]= std::get<Y_AXIS>(t); end_p[2]= std::get<Z_AXIS>(t);
    }
    float center_axis0 = start_p[this->plane_axis_0] + offset[this->plane_axis_0];
    float center_axis1 = start_p[this->plane_axis_1] + offset[this->plane_axis_1];
    float linear_travel = end_p[this->plane_axis_2] - start_p[this->plane_axis_2];
    float r_axis0 = -offset[this->plane_axis_0]; // Radius vector from center to start position
    float r_axis1 = -offset[this->plane_axis_1];
    float rt_axis0 = end_p[this->plane_axis_0] - start_p[this->plane_axis_0] - offset[this->plane_axis_0]; // Radius vector from center to target position
    float rt_axis1 = end_p[this->plane_axis_1] - start_p[this->plane_axis_1] - offset[this->plane_axis_1];
    float angular_travel = 0;
    if (plane_axis_2 == Y_AXIS) { is_clockwise = !is_clockwise; }  //Math for XZ plane is reverse of other 2 planes
    //check for condition where atan2 formula will fail due to everything canceling out exactly
    if((start_p[this->plane_axis_0]==end_p[this->plane_axis_0]) && (start_p[this->plane_axis_1]==end_p[this->plane_axis_1])) {
        if (is_clockwise) { // set angular_travel to -2pi for a clockwise full circle
           angular_travel = (-2 * PI);
        } else { // set angular_travel to 2pi for a counterclockwise full circle
           angular_travel = (2 * PI);
        }
    } else {
        // Patch from GRBL Firmware - Christoph Baumann 04072015
        // CCW angle between position and target from circle center. Only one atan2() trig computation required.
        // Only run if not a full circle or angular travel will incorrectly result in 0.0f
        angular_travel = atan2f(r_axis0 * rt_axis1 - r_axis1 * rt_axis0, r_axis0 * rt_axis0 + r_axis1 * rt_axis1);
        if (is_clockwise) { // adjust angular_travel to be in the range of -2pi to 0 for clockwise arcs
           if (angular_travel > 0) { angular_travel -= (2 * PI); }
        } else {  // adjust angular_travel to be in the range of 0 to 2pi for counterclockwise arcs
           if (angular_travel < 0) { angular_travel += (2 * PI); }
        }
    }

    // Find the distance for this gcode
    float millimeters_of_travel = hypotf(angular_travel * radius, fabsf(linear_travel));

    // We don't care about non-XYZ moves ( for example the extruder produces some of those )
    if( millimeters_of_travel < 0.000001F ) {
        return false;
    }

    if (cutting && this->inverse_time_mode) {
#if MAX_ROBOT_ACTUATORS > 3
        float da = (compensationTransform != nullptr && n_motors > A_AXIS)
            ? (target[A_AXIS] - machine_position[A_AXIS]) : 0.0F;
        rate_mm_s *= hypotf(millimeters_of_travel, da);
#else
        rate_mm_s *= millimeters_of_travel;
#endif
    }

    bool moved= false;

    if(compensationTransform == nullptr && !tilted) {
        float centre[2]= {center_axis0, center_axis1};
        float error= cfg.mm_max_arc_error > 0.0F ? cfg.mm_max_arc_error : 0.002F;
        float phi= Curve::span_angle(error, radius);
        float theta0= atan2f(r_axis1, r_axis0);
        // The next span of the arc from `from`: its end on the circle (exact at an axis crossing),
        // Z along the helix, the other axes in proportion.
        auto span_of = [&](float a, float b, int axis, bool final, const float from[3],
                           float to[3], float end[], Curve &span) {
            if(final) {
                memcpy(to, target, 3 * sizeof(float));
            } else {
                float c, sn;
                if(axis >= 0) {
                    c= axis == 0 ? 1.0F : axis == 2 ? -1.0F : 0.0F;
                    sn= axis == 1 ? 1.0F : axis == 3 ? -1.0F : 0.0F;
                } else {
                    c= cosf(b);
                    sn= sinf(b);
                }
                to[plane_axis_0]= centre[0] + radius * c;
                to[plane_axis_1]= centre[1] + radius * sn;
                to[plane_axis_2]= machine_position[plane_axis_2]
                                  + linear_travel * ((b - theta0) / angular_travel);
            }
            span= Curve::arc_span(from, to, centre, a, b, plane_axis_0, plane_axis_1,
                                  plane_axis_2);
            float part= final ? 1.0F : (b - theta0) / angular_travel;
            for (size_t i = 0; i < n_motors; i++) {
                float along= machine_position[i] + (target[i] - machine_position[i]) * part;
                end[i]= i <= Z_AXIS ? to[i] : along;
            }
        };

        // the whole arc at the speed and acceleration of its slowest span: each span at its own
        // would speed up and slow down at every axis crossing
        ArcLimit limit= {INFINITY, {0.0F, 0.0F, 0.0F}};
        float from[3], to[3], end[k_max_actuators];
        float a, b;
        int axis;
        bool final;
        Curve span;
        ArcCut cut;
        float reach= rate_mm_s;
        float eps= fminf(0.01F, fmaxf(2e-6F, error / (radius * phi)));
        memcpy(from, machine_position, sizeof(from));
        cut.start(theta0, angular_travel, phi, eps);
        while(cut.next(a, b, axis, final)) {
            span_of(a, b, axis, final, from, to, end, span);
            float travel[3], accel[3];
            curve_travel(span, travel);
            float hi= std::min(reach, axis_cap(travel, span.length));
            limit.speed= std::min(limit.speed, reachable(&span, travel, span.length, hi, accel));
            if(span.length > 0.0F) {
                for (size_t i = X_AXIS; i <= Z_AXIS; i++)
                    limit.share[i]= std::max(limit.share[i], travel[i] / span.length);
            }
            memcpy(from, to, sizeof(from));
        }

        memcpy(from, machine_position, sizeof(from));
        cut.start(theta0, angular_travel, phi, eps);
        while(cut.next(a, b, axis, final)) {
            if(machine_task.interrupted())
                return false;

            span_of(a, b, axis, final, from, to, end, span);
            moved= append_milestone(end, rate_mm_s, gcode, cutting, &span, &limit) || moved;
            if(!gcode->error_text.empty())
                return moved;
            memcpy(from, to, sizeof(from));
        }
        return moved;
    }

    // limit segments by maximum arc error
    float arc_segment = cfg.mm_per_arc_segment;
    if ((cfg.mm_max_arc_error > 0) && (2 * radius > cfg.mm_max_arc_error)) {
        float min_err_segment = 2 * sqrtf((cfg.mm_max_arc_error * (2 * radius - cfg.mm_max_arc_error)));
        if (cfg.mm_per_arc_segment < min_err_segment) {
            arc_segment = min_err_segment;
        }
    }

    // catch fall through on above
    if(arc_segment < 0.0001F) {
        arc_segment= 0.5F; /// the old default, so we avoid the divide by zero
    }

    // Figure out how many segments for this gcode
    // TODO for deltas we need to make sure we are at least as many segments as requested, also if mm_per_line_segment is set we need to use the
    uint16_t segments = floorf(millimeters_of_travel / arc_segment);

    if(segments > 1) {
        float theta_per_segment = angular_travel / segments;
        float linear_per_segment = linear_travel / segments;

        /* Vector rotation by transformation matrix: r is the original vector, r_T is the rotated vector,
        and phi is the angle of rotation. Based on the solution approach by Jens Geisler.
        r_T = [cos(phi) -sin(phi);
        sin(phi) cos(phi] * r ;
        For arc generation, the center of the circle is the axis of rotation and the radius vector is
        defined from the circle center to the initial position. Each line segment is formed by successive
        vector rotations. This requires only two cos() and sin() computations to form the rotation
        matrix for the duration of the entire arc. Error may accumulate from numerical round-off, since
        all float numbers are single precision on the Arduino. (True float precision will not have
        round off issues for CNC applications.) Single precision error can accumulate to be greater than
        tool precision in some cases. Therefore, arc path correction is implemented.

        Small angle approximation may be used to reduce computation overhead further. This approximation
        holds for everything, but very small circles and large mm_per_arc_segment values. In other words,
        theta_per_segment would need to be greater than 0.1 rad and N_ARC_CORRECTION would need to be large
        to cause an appreciable drift error. N_ARC_CORRECTION~=25 is more than small enough to correct for
        numerical drift error. N_ARC_CORRECTION may be on the order a hundred(s) before error becomes an
        issue for CNC machines with the single precision Arduino calculations.
        This approximation also allows mc_arc to immediately insert a line segment into the planner
        without the initial overhead of computing cos() or sin(). By the time the arc needs to be applied
        a correction, the planner should have caught up to the lag caused by the initial mc_arc overhead.
        This is important when there are successive arc motions.
        */
        // Vector rotation matrix values
        float cos_T = 1 - 0.5F * theta_per_segment * theta_per_segment; // Small angle approximation
        float sin_T = theta_per_segment;

        // TODO we need to handle the ABC axis here by segmenting them
        float arc_target[k_max_actuators];
        float sin_Ti;
        float cos_Ti;
        float r_axisi;
        uint16_t i;
        int8_t count = 0;

        // init array for all axis
        memcpy(arc_target, machine_position, n_motors*sizeof(float));
        if(tilted) memcpy(arc_target, start_p, sizeof(start_p));

        // Initialize the linear axis
        arc_target[this->plane_axis_2] = tilted ? start_p[this->plane_axis_2] : this->machine_position[this->plane_axis_2];

        for (i = 1; i < segments; i++) { // Increment (segments-1)
            if(machine_task.interrupted()) return false; // don't queue any more segments

            if (count < cfg.arc_correction ) {
                // Apply vector rotation matrix
                r_axisi = r_axis0 * sin_T + r_axis1 * cos_T;
                r_axis0 = r_axis0 * cos_T - r_axis1 * sin_T;
                r_axis1 = r_axisi;
                count++;
            } else {
                // Arc correction to radius vector. Computed only every N_ARC_CORRECTION increments.
                // Compute exact location by applying transformation matrix from initial radius vector(=-offset).
                cos_Ti = cosf(i * theta_per_segment);
                sin_Ti = sinf(i * theta_per_segment);
                r_axis0 = -offset[this->plane_axis_0] * cos_Ti + offset[this->plane_axis_1] * sin_Ti;
                r_axis1 = -offset[this->plane_axis_0] * sin_Ti - offset[this->plane_axis_1] * cos_Ti;
                count = 0;
            }

            // Update arc_target location
            arc_target[this->plane_axis_0] = center_axis0 + r_axis0;
            arc_target[this->plane_axis_1] = center_axis1 + r_axis1;
            arc_target[this->plane_axis_2] += linear_per_segment;
            for (size_t j = A_AXIS; j < n_motors; j++) {
                arc_target[j] = this->machine_position[j] + (target[j] - this->machine_position[j]) * ((float)i / segments);
            }

            // Append this segment to the queue
            bool b;
            if(tilted) {
                float mcs_target[k_max_actuators];
                memcpy(mcs_target, arc_target, n_motors * sizeof(float));
                wcs_t mc= wcs2mcs(wcs_t(arc_target[X_AXIS], arc_target[Y_AXIS], arc_target[Z_AXIS]));
                mcs_target[X_AXIS]= std::get<X_AXIS>(mc);
                mcs_target[Y_AXIS]= std::get<Y_AXIS>(mc);
                mcs_target[Z_AXIS]= std::get<Z_AXIS>(mc);
                b= this->append_milestone(mcs_target, rate_mm_s, gcode, cutting);
            } else {
                b= this->append_milestone(arc_target, rate_mm_s, gcode, cutting);
            }
            if(!gcode->error_text.empty()) return moved;
            moved= moved || b;
        }
    }

    // Ensure last segment arrives at target location.
    if(this->append_milestone(target, rate_mm_s, gcode, cutting)) moved= true;

    return moved;
}

// Do the math for an arc and add it to the queue
bool Robot::compute_arc(Gcode * gcode, const float offset[], const float target[], enum MOTION_MODE_T motion_mode)
{
    flush_smoothing();

    // Find the radius
    float radius = hypotf(offset[this->plane_axis_0], offset[this->plane_axis_1]);

    // Set clockwise/counter-clockwise sign for mc_arc computations
    bool is_clockwise = false;
    if( motion_mode == CW_ARC ) {
        is_clockwise = true;
    }

    // Append arc
    return this->append_arc(gcode, target, offset,  radius, is_clockwise, true );
}


float Robot::theta(float x, float y)
{
    float t = atanf(x / fabs(y));
    if (y > 0) {
        return(t);
    } else {
        if (t > 0) {
            return(PI - t);
        } else {
            return(-PI - t);
        }
    }
}

void Robot::select_plane(uint8_t axis_0, uint8_t axis_1, uint8_t axis_2)
{
    this->plane_axis_0 = axis_0;
    this->plane_axis_1 = axis_1;
    this->plane_axis_2 = axis_2;
}

void Robot::clearToolOffset()
{
    this->tool_offset= wcs_t(0,0,0);

    persist.set_tool_length(0);

}

void Robot::loadToolOffset(const float offset[N_PRIMARY_AXIS]) {
	this->tool_offset = wcs_t(offset[0], offset[1], offset[2]);
}

void Robot::saveToolOffset(const float offset[N_PRIMARY_AXIS], const float cur_tool_mz) {
	this->loadToolOffset(offset);
    // save data to eeprom
    persist.set_tool_length(offset[2]);
    persist.set_tool_z(cur_tool_mz);
    keepout_gen++;
}

bool Robot::is_homed(uint8_t i) const
{
    if(i >= 3) return false; // safety

    // if we are homing we ignore soft endstops so return false
    if(endstops.is_homing()) return false;

    return endstops.is_homed(i);
}
