/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#ifndef KERNEL_H
#define KERNEL_H

#include "Module.h"
#include "StreamOutputPool.h"
#include "StepTicker.h"
#include "Planner.h"
#include "Adc.h"
#include "JobFlags.h"
#include "I2C.h" // mbed.h lib
#include <array>
#include <vector>
#include <string>

#include "FreeRTOS.h"
#include "timers.h"

// 9 WCS offsets
#define MAX_WCS 9UL
//Module manager
class Module;
class Conveyor;
class SerialConsole;
class GcodeDispatch;
class Robot;
class SimpleShell;

enum STATE {
	IDLE    = 0,
	RUN     = 1,
	HOLD    = 2,
	HOME    = 3,
	ALARM   = 4,
	SLEEP   = 5,
	SUSPEND = 6,
	WAIT    = 7,
	JOG     = 8
};

inline const char *state_name(uint8_t state)
{
    static const char *const names[] = {"Idle", "Run", "Hold", "Home", "Alarm", "Sleep", "Pause",
                                        "Wait", "Jog"};
    return state < sizeof(names) / sizeof(names[0]) ? names[state] : "";
}


class Kernel {
    public:
        Kernel() : i2c(P0_27, P0_28) {};

        void init();

        void add_module(Module* module);

        struct Service {
            void (*fn)(void *);
            void *ctx;
            Service *next;
        };
        static void add_io_service(Service &slot, void (*fn)(void *), void *ctx);
        static void add_main_service(Service &slot, void (*fn)(void *), void *ctx);

        bool is_using_leds() const { return use_leds; }
        void configure(const void *cfg);
        // safe from an interrupt
        void serve_main();
        void serve_io();

        void set_feed_hold(bool f) { feed_hold= f; }
        bool get_feed_hold() const { return feed_hold; }
        // Volatile: MachineTask and the pendant read it.
        bool is_feed_hold_enabled() const { return enable_feed_hold; }
        void set_bad_mcu(bool b) { bad_mcu= b; }
        bool is_bad_mcu() const { return bad_mcu; }

        void set_laser_mode(bool f) { laser_mode = f; }
        bool get_laser_mode() const { return laser_mode; }

        void set_vacuum_mode(bool f) { vacuum_mode = f; }
        bool get_vacuum_mode() const { return vacuum_mode; }
        void set_sleeping(bool f) { sleeping = f; }
        bool is_sleeping() const { return sleeping; }

        // Authoritative execution-side view of job playback state, published by the
        // player (today in-process via Program, later over UART from a host MCU).
        void set_job_flags(uint8_t flags) { job_flags = flags; }
        bool job_playing() const { return (job_flags & JOB_PLAYING) != 0; }
        bool job_running() const { return (job_flags & JOB_RUNNING) != 0; }
        bool job_takes_console() const { return job_flags_takes_console(job_flags); }
        bool job_waits_for_blocks() const { return (job_flags & JOB_WAIT) != 0; }

        const char *get_query_string(size_t &len);
        const char *get_diagnose_string(size_t &len);
        void send_query(StreamOutput *to, uint8_t type);
        void send_diagnose(StreamOutput *to, uint8_t type);
        static const size_t k_report_size= 384;

        // These modules are available to all other modules
        SerialConsole*    serial;
        StreamOutputPool  streams;
        Planner           planner;
        StepTicker        step_ticker;
        Adc               adc;
        uint32_t          base_stepping_frequency;

        uint8_t get_state();

    private:
        mbed::I2C i2c;
        static Service *io_services;
        static Service *main_services;

        volatile uint8_t job_flags{JOB_CONSOLE};

        struct {
            bool feed_hold:1;
            volatile bool enable_feed_hold:1;
            bool use_leds:1;
            bool bad_mcu:1;
            bool laser_mode:1;
            bool vacuum_mode:1;
            bool sleeping:1;
        };

};

extern Kernel* THEKERNEL;
extern Conveyor THECONVEYOR;
extern Robot THEROBOT;
extern SimpleShell simpleshell;
extern GcodeDispatch gcode_dispatch;    

#endif
