/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef PLANNER_H
#define PLANNER_H

#include "ActuatorCoordinates.h"
class Block;

struct Curve;

class Planner
{
public:
    void init();

    float rest_speed() const { return minimum_planner_speed; }
    // the share of a block a speed hump has to cruise
    float cruise_ratio() const { return minimum_cruise_ratio; }
    float path_tolerance() const { return tolerance; }
    void config_load(const void *cfg);

    friend class Robot; // for acceleration, junction deviation, minimum_planner_speed

private:
    bool append_block(ActuatorCoordinates &target, uint8_t n_motors, float feed, float cap,
                      float distance, float unit_vec[], float accleration, const float share[3],
                      const float axis_accel[3], float s_value, bool cutting, uint32_t mark,
                      const Curve *curve);
    // 2024
    // bool append_block(ActuatorCoordinates &target, uint8_t n_motors, float rate_mm_s, float distance, float unit_vec[], float accleration, float *s_values, int s_count, bool cutting, uint32_t mark);
    static constexpr size_t k_metric_axes = MAX_ROBOT_ACTUATORS > 3 ? 4 : N_PRIMARY_AXIS;
    float previous_unit_vec[k_metric_axes];
    float previous_curvature[3];
    float tolerance;             // mm, 0: exact path
    float default_tolerance;     // Setting
    float junction_deviation;    // Setting
    float z_junction_deviation;  // Setting
    float minimum_planner_speed; // Setting
    float minimum_cruise_ratio;  // Setting
};

extern Planner planner;

#endif
