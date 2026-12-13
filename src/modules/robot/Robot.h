/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef ROBOT_H
#define ROBOT_H

#include <string>
using std::string;
#include <string.h>
#include <atomic>
#include <math.h>
#include <stack>
#include <tuple>
#include <vector>

#include "libs/Module.h"
#include "ActuatorCoordinates.h"
#include "libs/Watch.h"
#include "libs/KeepOut.h"
#include "libs/Settings.h"
#include "libs/McodeRegistry.h"
#include "nuts_bolts.h"
#include "Curve.h"
#include "PathSmoother.h"

class Gcode;
class Block;
class BaseSolution;
class StepperMotor;
class StreamOutput;

// 9 WCS offsets
#define MAX_WCS 9UL

class Robot : public Module {

    public:
        using wcs_t= std::tuple<float, float, float>;
        void init();
        void on_module_loaded();
        void on_gcode_received(Gcode *argument);
        static void report_settings(void *self);
        void end_of_program(Gcode *);
        void motors_on(Gcode *);
        void motors_off(Gcode *);
        void steps_per_mm(Gcode *);
        void report_position(Gcode *);
        void max_feedrates(Gcode *);
        void set_acceleration(Gcode *);
        void set_planner_limits(Gcode *);
        void soft_endstops_gcode(Gcode *);
        void speed_override(Gcode *);
        void vacuum_mode(Gcode *);
        bool is_vacuum_mode() const { return vacuum_mode_on.load(std::memory_order_relaxed); }
        void wait_for_moves(Gcode *);
        void arm_solution_gcode(Gcode *);
        void report_settings();

        void reset_axis_position(float position, int axis);
        void reset_axis_position(float x, float y, float z);
        void reset_actuator_position(const ActuatorCoordinates &ac);
        void reset_position_from_current_actuator_position();
        void set_wcs_position(uint8_t axis, float to);
        float get_z_maxfeedrate() const { return this->max_speeds[Z_AXIS]; }
        float get_seek_rate() const { return this->seek_rate / 60.0F; }
        float get_default_acceleration() const { return default_acceleration; }
        void loadToolOffset(const float offset[N_PRIMARY_AXIS]);
        void saveToolOffset(const float offset[N_PRIMARY_AXIS], const float cur_tool_mz);
        float get_feed_rate(uint8_t motion_mode) const { return motion_mode == 0 ? seek_rate : feed_rate; }
        float get_s_value() const { return s_value; }
        void set_s_value(float s);
        bool smoothing_pending() const { return smoother.pending(); }
        bool smoothing_busy() const { return smoother.busy(); }
        uint32_t smoothing_since() const { return smoother.since(); }
        void flush_smoothing();
        void drop_smoothing() { smoother.drop(); }
        float get_max_s_value() const { return max_s_value; }
        float get_max_delta() const { return max_delta; }
        void set_max_delta(float delta) {max_delta = delta; }
        void check_max_actuator_speeds();
        float to_millimeters( float value ) const { return this->inch_mode ? value * 25.4F : value; }
        float from_millimeters( float value) const { return this->inch_mode ? value/25.4F : value;  }
        float get_axis_position(int axis) const { return(this->machine_position[axis]); }
        void get_axis_position(float position[], size_t n= 3) const { memcpy(position, this->machine_position, n*sizeof(float)); }
        wcs_t get_axis_position() const { return wcs_t(machine_position[X_AXIS], machine_position[Y_AXIS], machine_position[Z_AXIS]); }
        void get_current_machine_position(float *pos) const;
        // the same position with the levelling compensation undone
        void get_real_machine_position(float *pos, bool debug= false) const;

        using compensation_fn = void (*)(float*, bool, bool);
        void set_compensation(compensation_fn fn);
        void clear_compensation();
        bool is_compensating() const;
        compensation_fn take_compensation();          // suspends it, put it back when done
        void put_compensation(compensation_fn fn);
        bool is_homed_all_axes() const { return is_homed(X_AXIS) && is_homed(Y_AXIS) && is_homed(Z_AXIS); }
        // 0 and 1 come back in the active units, the rest always in mm
        enum position_source { WCS_POS= 0, REALTIME_WCS= 1, REALTIME_MCS= 2, ACTUATOR= 3, LAST_MILESTONE= 4, COMPENSATED= 5 };
        uint8_t get_position(position_source src, float *pos) const;   // fills n_motors values
        void format_position(position_source src, const char *tag, char *buf, size_t len) const;
        uint8_t get_current_wcs() const { return current_wcs; }
        uint8_t get_plane_code() const;                                  // G17, G18 or G19
        uint8_t get_units_code() const { return inch_mode ? 20 : 21; }
        uint8_t get_feed_mode_code() const { return inverse_time_mode ? 93 : 94; }
        bool is_inverse_time_mode() const { return inverse_time_mode; }
        float get_inverse_feed_rate() const { return inverse_feed_rate; }
        void reset_feed_mode() { inverse_time_mode = false; inverse_feed_rate = 0.0F; }
        uint8_t get_distance_code() const { return absolute_mode ? 90 : 91; }
        uint8_t  get_stroke_code() const { return keepout_on ? 22 : 23; }
        uint16_t get_keepout_gen() const { return keepout_gen; }
        void     set_keepout(bool on) { if (keepout_on != on) { keepout_on= on; keepout_gen++; } }
        void     restore_keepout()
        {
            if (!keepout_on || keepout_mask != config_keepout_mask) {
                keepout_on= true;
                keepout_mask= config_keepout_mask;
                keepout_gen++;
            }
        }
        uint16_t get_keepout_mask() const { return keepout_mask; }
        bool     keepout_zone_enabled(uint8_t n) const { return (keepout_mask & (1U << n)) != 0; }
        void     set_keepout_zone(uint8_t n, bool on)
        {
            uint16_t next= on ? (uint16_t)(keepout_mask | (1U << n))
                              : (uint16_t)(keepout_mask & ~(1U << n));
            if (next != keepout_mask) { keepout_mask= next; keepout_gen++; }
        }
        KeepOut  get_keepout(uint8_t n) const { return keepout[n].unpack(); }
        float get_keepout_reach() const;
        wcs_t get_wcs_offset(uint8_t wcs) const { return wcs_offsets[wcs < MAX_WCS ? wcs : 0]; }
        float get_wcs_rotation(uint8_t wcs) const;
        float get_current_wcs_rotation() const { return get_wcs_rotation(current_wcs); }
        void set_wcs_rotation(uint8_t wcs, float deg);
        void rotate_wcs_delta(float &dx, float &dy) const;
        wcs_t get_g92_offset() const;
        wcs_t get_tool_offset() const { return tool_offset; }
        std::tuple<float, float, float, uint8_t> get_last_probe_position() const { return last_probe_position; }
        uint16_t get_probe_seq() const { return probe_seq; }
        void set_last_probe_position(std::tuple<float, float, float, uint8_t> p) { last_probe_position = p; probe_seq++; }
        bool delta_move(const float delta[], float rate_mm_s, uint8_t naxis);
        bool delta_move_watch(const float delta[], float rate_mm_s, uint8_t naxis, Watch &w);
        bool delta_move_sync(const float delta[], float rate_mm_s, uint8_t naxis);
        bool jog_move(const float delta[], uint8_t naxis, float scale);
        bool jog_travel(const float dir[], uint8_t naxis, float out[]) const;
        bool step_motor(uint8_t axis, bool dir, unsigned steps, unsigned steps_per_sec, const char *&err);
        uint8_t register_motor(StepperMotor*);
        bool homes_on_boot() const { return cfg.home_on_boot; }
        void configure(int group, const void *cfg);   // Only while the config is built.
        float configured_acceleration(size_t actuator) const;   // Only while the config is built.
        void enable_motors(bool on);
        void disable_motors(uint32_t axis_mask); // bit per axis, X is bit 0
        uint8_t get_number_registered_motors() const {return n_motors; }

        bool     motor_is_moving(uint8_t i) const;
        bool     any_motor_moving() const;
        bool     motor_direction(uint8_t i) const;
        float    motor_position(uint8_t i) const;
        int32_t  motor_step(uint8_t i) const;
        float    motor_steps_per_mm(uint8_t i) const;
        float    motor_max_rate(uint8_t i) const;
        // block b's acceleration along its path at speed v, the mean a ramp plans with
        float    path_accel(const Block &b, float v) const;
        // path_accel's knots in speed^2, ascending from 0: linear in speed^2 between them,
        // constant past the last
        static const uint8_t k_max_knots= 13;   // 7 knots and up to 6 crossings
        uint8_t  accel_knots(const Block &b, float w[], float a[]) const;
        // bumped by every acceleration or torque change
        uint32_t accel_stamp{0};
        void     stop_motor(uint8_t i);
        void     stop_motors();

        BaseSolution* arm_solution;                           // Selected Arm solution ( millimeters to step calculation )

        // Workspace coordinate systems
        wcs_t mcs2wcs(const wcs_t &pos, uint8_t wcs) const;
        wcs_t mcs2wcs(const wcs_t &pos) const { return mcs2wcs(pos, current_wcs); }
        wcs_t mcs2wcs(const float *pos) const { return mcs2wcs(wcs_t(pos[X_AXIS], pos[Y_AXIS], pos[Z_AXIS]), current_wcs); }
        wcs_t wcs2mcs(const wcs_t &pos, uint8_t wcs) const;
        wcs_t wcs2mcs(const wcs_t &pos) const { return wcs2mcs(pos, current_wcs); }
        wcs_t wcs2mcs(const float *pos) const { return wcs2mcs(wcs_t(pos[X_AXIS], pos[Y_AXIS], pos[Z_AXIS]), current_wcs); }

        void reset_modal_state();

        // homing and probing drive the actuators directly
        class NoSegmentation {
        public:
            NoSegmentation();
            ~NoSegmentation();
        private:
            bool saved;
        };

        struct {
            bool absolute_arc_centre:1;                       // G90.1: I/J/K are centre coordinates, not offsets
            bool disable_arm_solution:1;                      // set to disable the arm solution
            bool soft_endstop_enabled:1;                      // Set from config, changed by M211.
        };

    private:
        friend class NoSegmentation;

        float jog_rate(const float delta[], uint8_t naxis, float scale) const;
        static constexpr float k_jog_open_s = 30.0f;
        static constexpr float k_jog_limit_gap_mm = 0.001f;
        static constexpr float k_jog_min_mm = 0.05f;
        static constexpr float k_jog_keepout_gap_mm = 0.1f;

        struct {
            bool disable_segmentation:1;
            bool inch_mode:1;                                 // true for inch mode, false for millimeter mode ( default )
            bool absolute_mode:1;                             // true for absolute mode ( default ), false for relative mode
            bool inverse_time_mode:1;                         // true for G93 (1/min), false for G94 (mm/min)
            uint8_t plane_axis_0:2;                           // Current plane ( XY, XZ, YZ )
            uint8_t plane_axis_1:2;
            uint8_t plane_axis_2:2;
        };

        std::vector<StepperMotor*> actuators;
        std::atomic<compensation_fn> compensationTransform{nullptr};   // set by a levelling strategy

        enum MOTION_MODE_T {
            NONE,
            SEEK, // G0
            LINEAR, // G1
            CW_ARC, // G2
            CCW_ARC // G3
        };

        void load_config();
        bool within_soft_limits(const float transformed_target[], Gcode *gcode);
        bool clear_of_keepout(const float from[], const float to[], Gcode *gcode);
        // what every span of an arc keeps to: the arc's worst over its spans
        struct ArcLimit {
            float speed;
            float share[3];
        };
        bool append_milestone(const float target[], float rate_mm_s, Gcode *gcode, bool cutting,
                              const Curve *curve= nullptr, const ArcLimit *arc= nullptr,
                              uint32_t mark_override= 0, bool mcs= false);
        bool smoothable(const float target[], bool cutting, const Gcode *gcode) const;
        int keepout_hit(const float from[], const float to[], float pad= 0.0F) const;
        void emit_smoothed(const float to[3], const Curve *c, float rate, uint32_t mark);
        struct SmoothSink {
            Robot *r;
            void operator()(const float to[3], const Curve *c, float rate, uint32_t mark) const
            {
                r->emit_smoothed(to, c, rate, mark);
            }
        };
        void curve_travel(const Curve &c, float travel[]) const;
        float axis_cap(const float travel[], float distance) const;
        float reachable(const Curve *curve, const float travel[], float distance, float speed,
                        float axis_accel[3]) const;
        bool append_line( Gcode* gcode, const float target[], float rate_mm_s, bool cutting);
        bool append_arc( Gcode* gcode, const float target[], const float offset[], float radius, bool is_clockwise, bool cutting );
        bool arc_radius_to_offset(Gcode *gcode, const float target[], MOTION_MODE_T mode, float offset[3]);
        bool compute_arc(Gcode* gcode, const float offset[], const float target[], enum MOTION_MODE_T motion_mode);
        void process_move(Gcode *gcode, enum MOTION_MODE_T);
        bool is_homed(uint8_t i) const;

        float theta(float x, float y);
        void select_plane(uint8_t axis_0, uint8_t axis_1, uint8_t axis_2);
        void clearToolOffset();
        float head_offset(uint8_t axis) const;

        std::array<wcs_t, MAX_WCS> wcs_offsets; // these are persistent once saved with M500
        float wcs_cos{1.0F}, wcs_sin{0.0F};     // cached cos/sin of current_wcs rotation
        void wcs_trig(uint8_t wcs, float &c, float &s) const;
        void update_wcs_trig();
        uint8_t current_wcs{0}; // 0 means G54 is enabled this is persistent once saved with M500
        wcs_t tool_offset; // used for multiple extruders, sets the tool offset for the current extruder applied first
        std::tuple<float, float, float, uint8_t> last_probe_position{0,0,0,0};
        uint16_t probe_seq{0};

        float machine_position[k_max_actuators]; // Last requested position, in millimeters, which is what we were requested to move to in the gcode after offsets applied but before compensation transform
        float compensated_machine_position[k_max_actuators]; // Last machine position, which is the position before converting to actuator coordinates (includes compensation transform)

        float seek_rate;                                     // Current rate for seeking moves ( mm/min )
        float feed_rate;                                     // Current rate for feeding moves ( mm/min )
        float inverse_feed_rate{0.0F};                       // Current F word in G93 mode ( 1/min )
        float mm_per_line_segment;                           // Set from config, changed by M665 U.
        float delta_segments_per_second;                     // Set from config, changed by M665 S.
        float default_acceleration;                          // Set from config, changed by M204 S.
        float s_value;                                       // modal S value
        float max_s_value;                                   // S that means full power, laser_module_maximum_s_value
        // 2024
        /*
        float s_values[8];                                   // block S values
		int   s_count;
		*/
        float arc_milestone[3];                              // used as start of an arc command
        float max_delta;

        float max_speeds[3];                                 // Set from config, changed by M203.
        float max_speed;                                     // Set from config, changed by M203 S.
        // the drives' torque falls with speed: above the knee an axis' acceleration falls
        // linearly in speed^2 to the floor at end, and stays there; mm/s and mm/s^2, NAN: no
        // curve
        struct Torque {
            float knee, end, floor;

            bool on() const { return !isnan(knee) && !isnan(end) && !isnan(floor); }
            float of(float a, float speed) const
            {
                if(!on() || speed <= knee)
                    return a;

                float f= speed >= end || end <= knee ? floor
                    : a + (floor - a) * (speed * speed - knee * knee) / (end * end - knee * knee);
                return f < a ? f : a;
            }
        };
        Torque torque[3];
        float reversal_accel;   // an axis turning around on a curve
        void set_torque(size_t axis, float knee, float end, float floor);   // mm/min, mm/s^2
        float full_accel(size_t axis) const;
        float accel_term(const Block &b, uint8_t i, float v) const;

        float soft_endstop_min[3], soft_endstop_max[3];
        Settings::Sink settings_slot;
        McodeRegistry::Mcode m2, m30, m17, m18, m84, m92, m114, m120, m121;
        McodeRegistry::Mcode m203, m204, m205, m211, m220, m331, m332, m400, m665;
        // Packed 0.1 mm keepout storage (12 B/zone, INT16_MIN = open, range +/-3276.7 mm)
        struct PackedKeepOut {
            static constexpr int16_t k_open = -32768;
            int16_t min[3]{k_open, k_open, k_open};
            int16_t max[3]{k_open, k_open, k_open};

            static int16_t enc(float v)
            {
                if (std::isnan(v)) return k_open;
                float q = v * 10.0F;
                if (q < -32767.0F) q = -32767.0F;
                if (q >  32767.0F) q =  32767.0F;
                return (int16_t)(q < 0.0F ? q - 0.5F : q + 0.5F);
            }
            static float dec(int16_t q) { return q == k_open ? NAN : (float)q * 0.1F; }

            void pack(const KeepOut &k)
            {
                for (int i = 0; i < 3; i++) { min[i] = enc(k.min[i]); max[i] = enc(k.max[i]); }
            }
            KeepOut unpack() const
            {
                KeepOut k;
                for (int i = 0; i < 3; i++) { k.min[i] = dec(min[i]); k.max[i] = dec(max[i]); }
                return k;
            }
        };

        static const uint8_t k_keepout_zones= 16;
        PackedKeepOut keepout[k_keepout_zones];
        uint16_t keepout_mask= 0xFFFF;
        uint16_t config_keepout_mask= 0xFFFF;
        uint16_t keepout_gen= 0;
        bool keepout_on= true;
        std::atomic<bool> vacuum_mode_on{false};

        struct {
            float mm_per_arc_segment, mm_max_arc_error;
            float laser_offset[3];
            float keepout_tool_z;
            int arc_correction;
            bool segment_z_moves:1;
            bool save_g92:1;
            bool save_g54:1;
            bool home_on_boot:1;
            bool soft_endstop_halt:1;
        } cfg;

        uint8_t n_motors;                                    //count of the motors/axis registered
        PathSmoother smoother;

        // Used by Planner
        friend class Planner;
};

extern Robot THEROBOT;

#endif
