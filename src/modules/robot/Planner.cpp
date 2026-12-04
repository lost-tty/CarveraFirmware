/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl) with additions from Sungeun K. Jeon (https://github.com/chamnit/grbl)
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

using namespace std;

#include "mri.h"
#include "nuts_bolts.h"
#include "RingBuffer.h"
#include "Gcode.h"
#include "Module.h"
#include "Kernel.h"
#include "Block.h"
#include "Planner.h"
#include "libs/Profile.h"
#include "Conveyor.h"
#include "libs/StepCompress.h"
#include "StepperMotor.h"
#include "checksumm.h"
#include "Robot.h"
#include "ConfigTable.h"
#include "Curve.h"

#include <math.h>
#include <algorithm>

#define PLANNER_CONFIG(X) \
    X(float, junction_deviation,   "junction_deviation",   0.01f) \
    X(float, z_junction_deviation, "z_junction_deviation", NAN) \
    X(float, minimum_planner_speed,"minimum_planner_speed",0.0f) \
    X(float, minimum_cruise_ratio, "minimum_cruise_ratio", 0.5f) \
    X(float, path_tolerance,       "path_tolerance",       0.02f)
CONFIG_STRUCT(PlannerConfig, PLANNER_CONFIG);
CONFIG_KEYS(planner_config_keys, PlannerConfig, PLANNER_CONFIG);
static void planner_config_changed(const ConfigTable::Group *, const void *c)
{
    THEKERNEL->planner.config_load(c);
}
CONFIG_GROUPS(planner_config_groups,
    CFG_GROUP("", planner_config_keys, PlannerConfig, planner_config_changed));



void Planner::init()
{
    memset(this->previous_unit_vec, 0, sizeof this->previous_unit_vec);
    memset(this->previous_curvature, 0, sizeof this->previous_curvature);
    config_load(ConfigTable::block(planner_config_groups));
}

void Planner::config_load(const void *cfg)
{
    const PlannerConfig &c = *(const PlannerConfig *)cfg;
    this->junction_deviation = c.junction_deviation;
    this->z_junction_deviation = c.z_junction_deviation; // NAN disables it.
    this->minimum_planner_speed = c.minimum_planner_speed;
    this->minimum_cruise_ratio = c.minimum_cruise_ratio;
    THEROBOT.accel_stamp++;   // the plan memo keys on it
    this->default_tolerance = c.path_tolerance;
    this->tolerance = this->default_tolerance;
}

static float aux_slope(const Block &b, size_t i, float spm)
{
    float s = (b.direction_bits & (1U << i)) ? -(float)b.steps[i] : (float)b.steps[i];
    return s / (spm * b.millimeters);
}

// Append a block to the queue, compute it's speed factors
// 2024
bool Planner::append_block( ActuatorCoordinates &actuator_pos, uint8_t n_motors, float feed,
                            float cap, float distance, float *unit_vec, float acceleration,
                            const float share[3], const float axis_accel[3], float s_value,
                            bool cutting, uint32_t mark, const Curve *curve)
// bool Planner::append_block( ActuatorCoordinates &actuator_pos, uint8_t n_motors, float rate_mm_s, float distance, float *unit_vec, float acceleration, float *s_values, int s_count, bool cutting, unsigned int _line)
{
    PROFILE("append_block");
    acceleration/= StepCompress::k_peak_over_mean;

    // Create ( recycle ) a new block
    Block* block = THECONVEYOR.queue.head_ref();
    block->mark = mark;

    // Direction bits
    bool has_steps = false;

    // 2024
    /*
    int bigaxis = 0;
    int32_t bigsteps = 0;
    */

    block->direction_bits = 0;
    for (size_t i = 0; i < n_motors; i++) {
        int32_t steps = THEROBOT.actuators[i]->steps_to_target(actuator_pos[i]);
        // Keep last_milestone_mm synced even on sub-step moves
        THEROBOT.actuators[i]->update_last_milestones(actuator_pos[i], steps);
        if (steps != 0) {
            has_steps = true;
        }

        // find direction
        if(steps < 0) block->direction_bits |= 1 << i;
        // save actual steps in block
        block->steps[i] = labs(steps);

        // 2024
        /*
        if( labs(steps) > bigsteps ) {
			bigaxis = i;
			bigsteps = labs(steps);
		}*/
    }

    // sometimes even though there is a detectable movement it turns out there are no steps to be had from such a small move
    if (!has_steps) {
        block->clear();
        // we still return true so the tiny move will still be accumulated and eventually create steps
        return true;
    }

    if (curve != nullptr) {
        float c[k_max_actuators], d[k_max_actuators];
        int32_t signed_steps[k_max_actuators];
        for (size_t i = 0; i < n_motors; i++) {
            int32_t s = (int32_t)block->steps[i];
            signed_steps[i] = (block->direction_bits >> i) & 1 ? -s : s;
            float spm = THEROBOT.actuators[i]->get_steps_per_mm();
            c[i] = i <= Z_AXIS ? curve->c[i] * spm : 0.0F;
            d[i] = i <= Z_AXIS ? curve->d[i] * spm : 0.0F;
        }
        block->fit(c, d, signed_steps, n_motors);
    } else {
        uint32_t longest = 0;
        for (size_t i = 0; i < n_motors; i++)
            longest = std::max(longest, block->steps[i]);
        block->path_steps = longest;
        for (size_t i = 0; i < n_motors; i++) {
            block->vel[i] = Block::share_of(block->steps[i], longest);
            block->acc[i] = 0;
            block->jrk[i] = 0;
        }
    }

    // info needed by laser
    // 2024
    float power = s_value / THEROBOT.get_max_s_value();
    block->s_value = roundf((power < 0.0F ? 0.0F : power > 1.0F ? 1.0F : power) * (1 << 11));
    block->cutting = cutting;

    /*
	block->move_axis = bigaxis;
	block->s_count = s_count;
	for( int i = 0; i < s_count; i++ ) {
		block->s_values[i] = roundf(s_values[i] * (1<<11)); // 1.11 fixed point
	}
	block->s_value = block->s_values[0];

	block->cutting = cutting;
	*/

    // use default JD
    float junction_deviation = this->junction_deviation;

    // Tracks whether millimeters/speeds are in primary (mm) or auxiliary (deg) units
    block->primary_axis = (unit_vec != nullptr);
    if (block->steps[ALPHA_STEPPER] == 0 && block->steps[BETA_STEPPER] == 0 &&
        block->steps[GAMMA_STEPPER] != 0) {
        if (!isnan(this->z_junction_deviation)) junction_deviation = this->z_junction_deviation;
    }

    block->acceleration = acceleration; // save in block
    memcpy(block->share, share, sizeof(block->share));

    block->millimeters = distance;
    block->nominal_speed = distance > 0.0F ? feed : 0.0F;
    block->speed_cap = distance > 0.0F ? cap : 0.0F;

    // Compute the acceleration rate for the trapezoid generator. Depending on the slope of the line
    // average travel per step event changes. For a line along one axis the travel per step event
    // is equal to the travel/step in the particular axis. For a 45 degree line the steppers of both
    // axes might step for every step event. Travel per step event is then sqrt(travel_x^2+travel_y^2).

    // Compute maximum allowable entry speed at junction by centripetal acceleration approximation.
    // Let a circle be tangent to both previous and current path line segments, where the junction
    // deviation is defined as the distance from the junction to the closest edge of the circle,
    // colinear with the circle center. The circular segment joining the two paths represents the
    // path of centripetal acceleration. Solve for max velocity based on max acceleration about the
    // radius of the circle, defined indirectly by junction deviation. This may be also viewed as
    // path width or max_jerk in the previous grbl version. This approach does not actually deviate
    // from path, but used as a robust way to compute cornering speeds, as it takes into account the
    // nonlinearities of both the junction angle and junction velocity.

    // NOTE however it does not take into account independent axis, in most cartesian X and Y and Z are totally independent
    // and this allows one to stop with little to no decleration in many cases. This is particualrly bad on leadscrew based systems that will skip steps.
    float vmax_junction = minimum_planner_speed; // Set default max junction speed

    if (!THECONVEYOR.is_queue_empty()) {
        Block *prev_block = THECONVEYOR.queue.item_ref(THECONVEYOR.queue.prev(THECONVEYOR.queue.head_i));
        if (prev_block->primary_axis != block->primary_axis) {
            vmax_junction = 0.0F; // never blend mm/s and deg/s blocks
        } else if (!block->primary_axis) {
            uint32_t p_mask = 0, c_mask = 0;
            for (size_t i = N_PRIMARY_AXIS; i < n_motors; ++i) {
                if (prev_block->steps[i] != 0) p_mask |= 1U << i;
                if (block->steps[i] != 0)      c_mask |= 1U << i;
            }
            if (p_mask != c_mask) {
                vmax_junction = 0.0F;
            } else if (prev_block->nominal_speed > 0.0F && p_mask != 0 &&
                       (p_mask & (p_mask - 1)) == 0 &&
                       ((prev_block->direction_bits ^ block->direction_bits) & p_mask) == 0) {
                vmax_junction = INFINITY;
            }
        } else if (junction_deviation > 0.0F && prev_block->nominal_speed > 0.0F) {
            // Compute cosine of angle between previous and current path. (prev_unit_vec is negative)
            // NOTE: Max junction velocity is computed without sin() or acos() by trig half angle identity.
            float cos_theta = - this->previous_unit_vec[X_AXIS] * unit_vec[X_AXIS]
                              - this->previous_unit_vec[Y_AXIS] * unit_vec[Y_AXIS]
                              - this->previous_unit_vec[Z_AXIS] * unit_vec[Z_AXIS];
            #if N_PRIMARY_AXIS > 3
                for (int i = 3; i < N_PRIMARY_AXIS; ++i) {
                    cos_theta -= this->previous_unit_vec[i] * unit_vec[i];
                }
            #endif

            // Only the turn's angle limits the junction here. The conveyor's reverse pass adds
            // both blocks' top speeds, which change with the feed override.
            if (cos_theta < -0.9999F) {
                vmax_junction = INFINITY;
            } else if (cos_theta <= 0.9999F) {
                // Trig half angle identity. Always positive.
                float sin_theta_d2 = sqrtf(0.5F * (1.0F - cos_theta));
                float a_in = THEROBOT.path_accel(*prev_block, prev_block->top_speed(1.0F));
                float a_out = THEROBOT.path_accel(*block, std::min(feed, cap));
                float a = std::min(a_in, a_out);
                vmax_junction = sqrtf(a * junction_deviation * sin_theta_d2
                                      / (1.0F - sin_theta_d2));
            }
            // Bound auxiliary-axis velocity jumps (and stop on reversal)
            for (size_t i = N_PRIMARY_AXIS; i < n_motors; ++i) {
                if (prev_block->steps[i] == 0 && block->steps[i] == 0)
                    continue;
                if (prev_block->steps[i] != 0 && block->steps[i] != 0 &&
                    ((prev_block->direction_bits ^ block->direction_bits) & (1U << i)) != 0) {
                    vmax_junction = std::min(vmax_junction, minimum_planner_speed);
                    break;
                }
                float spm = THEROBOT.actuators[i]->get_steps_per_mm();
                if (spm <= 0.0F || prev_block->millimeters <= 0.0F || block->millimeters <= 0.0F)
                    continue;
                float dr = fabsf(aux_slope(*block, i, spm) - aux_slope(*prev_block, i, spm));
                if (dr > 1e-6F) {
                    float ma = THEROBOT.actuators[i]->get_acceleration();
                    float a_i = (isnan(ma) ? THEROBOT.get_default_acceleration() : ma) / StepCompress::k_peak_over_mean;
                    float dv_max = sqrtf(2.0F * a_i * junction_deviation);
                    vmax_junction = std::min(vmax_junction, dv_max / dr);
                }
            }

            // where the curvature jumps, the axes take the jump at once
            float k0[3] = {0.0F, 0.0F, 0.0F}, k[3];
            if (curve != nullptr)
                curve->curvature(0.0F, k0);
            for (int i = 0; i < 3; i++)
                k[i] = k0[i] - previous_curvature[i];
            vmax_junction = std::min(vmax_junction, sqrtf(Curve::speed2(k, axis_accel)));
        }
    }
    block->max_entry_speed = vmax_junction;

    memset(previous_unit_vec, 0, sizeof(previous_unit_vec));
    memset(previous_curvature, 0, sizeof(previous_curvature));
    if (curve != nullptr) {
        curve->direction(1.0F, previous_unit_vec);
        curve->curvature(1.0F, previous_curvature);
    } else if (unit_vec != nullptr) {
        memcpy(previous_unit_vec, unit_vec, sizeof(previous_unit_vec));
    }

    // The block can now be used
    block->ready();

    THECONVEYOR.queue_head_block();

    return true;
}
