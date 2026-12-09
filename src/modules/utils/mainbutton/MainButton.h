#ifndef MAINBUTTON_H
#define MAINBUTTON_H

#include "libs/Pin.h"
#include "libs/Killable.h"
#include "libs/Module.h"
#include "mbed.h"
#include "SoftTimer.h"
#include "SimpleShell.h"
#include <atomic>

class MainButton : public Module, public Killable {
    public:
        bool e_stop_state() const { return e_stop.get(); }
        void kill() override
        {
            PS24.set(0);
            PS12.set(0);
        }
        void restore() override
        {
            sleep_idle_s = 0;
            power_fan_idle_s = 0;
            PS24.set(1);
            PS12.set(1);
        }
        void sleep() { go_to_sleep(); }
        bool wake();
        bool is_sleeping() const { return sleeping.load(std::memory_order_acquire); }
        void set_sleeping(bool on) { sleeping.store(on, std::memory_order_release); }
        void set_power_12(bool on) { switch_power_12(on); }
        void set_power_24(bool on) { switch_power_24(on); }
        MainButton()
        : timer("MainButtonTimer", 1000, true, this, &MainButton::button_tick)
        {}

        void on_module_loaded();
        void configure(int group, const void *cfg);

    private:
        struct {
            uint16_t turn_off_min;
            uint32_t long_press_time_ms;
            uint16_t poll_frequency;
            uint16_t power_fan_delay_s;
            uint16_t auto_sleep_min;
            uint8_t long_press_enable;
            bool stop_on_cover_open:1;
            bool auto_sleep:1;
            bool light_startup:1;
        } cfg;

        void button_tick();     // the polling timer, everything below runs from it
        void check_12v();
        void handle_button();
        void update_power(uint8_t state, bool tick_1s);
        void update_timeouts(uint8_t state, bool tick_1s);
        void go_to_sleep();
        void short_press(uint8_t state);
        void long_press(uint8_t state);
        void update_led(uint8_t state);
        void e_stop_irq();
        void switch_power_12(int state);
        void switch_power_24(int state);

        SoftTimer timer;
        SimpleShell::RegisteredTable shell_table;

        Pin main_button;
        Pin main_button_LED_R;
        Pin main_button_LED_G;
        Pin main_button_LED_B;
        enum BUTTON_STATE {
            NONE,
            BUTTON_LONG_PRESSED,
            BUTTON_SHORT_PRESSED,
            BUTTON_LED_UPDATE
        };

        Pin e_stop;
        Pin PS12;
        Pin PS24;

        uint32_t power_fan_idle_s;

        uint8_t hold_toggle;
        uint8_t led_update_timer;
        uint32_t second_counter;
        uint32_t button_press_time;

        uint32_t sleep_idle_s;
        uint32_t light_idle_s;

        bool button_pressed;
        volatile BUTTON_STATE button_state;

        bool using_12v;
        bool light_auto_off;
        std::atomic<bool> sleeping{false};
};

extern MainButton mainbutton;

#endif
