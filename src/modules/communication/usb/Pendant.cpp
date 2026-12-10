#include "Pendant.h"
#include "UsbHost.h"
#include "libs/Logging.h"
#include "libs/StreamOutputPool.h"
#include "libs/MachineExec.h"
#include "libs/MachineTelemetry.h"
#include "libs/MainWake.h"
#include "libs/SerialMessage.h"
#include "libs/StatusSummary.h"
#include "modules/utils/player/Player.h"
#include "modules/utils/player/PlayerTask.h"
#include "us_ticker_api.h"
#include "tusb.h"
#include <cstdio>

static const float step_sizes[]  = { 0.01f, 0.1f, 1.0f, 10.0f };
static const float cont_speeds[] = { 0.02f, 0.05f, 0.1f, 0.25f, 0.5f };   // of max rate

// numpad and full keyboard entries side by side; "shifted" = NumLock held or Shift
const Pendant::Key Pendant::keys[] = {
    { HID_KEY_KEYPAD_4,        false, JOG,     'X', -1 }, { HID_KEY_ARROW_LEFT,  false, JOG, 'X', -1 },
    { HID_KEY_KEYPAD_6,        false, JOG,     'X', +1 }, { HID_KEY_ARROW_RIGHT, false, JOG, 'X', +1 },
    { HID_KEY_KEYPAD_2,        false, JOG,     'Y', -1 }, { HID_KEY_ARROW_DOWN,  false, JOG, 'Y', -1 },
    { HID_KEY_KEYPAD_8,        false, JOG,     'Y', +1 }, { HID_KEY_ARROW_UP,    false, JOG, 'Y', +1 },
    { HID_KEY_KEYPAD_3,        false, JOG,     'Z', -1 }, { HID_KEY_PAGE_DOWN,   false, JOG, 'Z', -1 },
    { HID_KEY_KEYPAD_9,        false, JOG,     'Z', +1 }, { HID_KEY_PAGE_UP,     false, JOG, 'Z', +1 },
    { HID_KEY_KEYPAD_1,        false, JOG,     'A', -1 },
    { HID_KEY_KEYPAD_7,        false, JOG,     'A', +1 },
    // shifted, the same keys jog continuously for as long as they are held
    { HID_KEY_KEYPAD_4,        true,  JOG,     'X', -1 }, { HID_KEY_ARROW_LEFT,  true,  JOG, 'X', -1 },
    { HID_KEY_KEYPAD_6,        true,  JOG,     'X', +1 }, { HID_KEY_ARROW_RIGHT, true,  JOG, 'X', +1 },
    { HID_KEY_KEYPAD_2,        true,  JOG,     'Y', -1 }, { HID_KEY_ARROW_DOWN,  true,  JOG, 'Y', -1 },
    { HID_KEY_KEYPAD_8,        true,  JOG,     'Y', +1 }, { HID_KEY_ARROW_UP,    true,  JOG, 'Y', +1 },
    { HID_KEY_KEYPAD_3,        true,  JOG,     'Z', -1 }, { HID_KEY_PAGE_DOWN,   true,  JOG, 'Z', -1 },
    { HID_KEY_KEYPAD_9,        true,  JOG,     'Z', +1 }, { HID_KEY_PAGE_UP,     true,  JOG, 'Z', +1 },
    { HID_KEY_KEYPAD_1,        true,  JOG,     'A', -1 },
    { HID_KEY_KEYPAD_7,        true,  JOG,     'A', +1 },
    { HID_KEY_CAPS_LOCK,       false, CONT,     0,   0 },
    { HID_KEY_KEYPAD_ADD,      false, MODE,     0,  +1 }, { HID_KEY_EQUAL,       false, MODE,  0, +1 },
    { HID_KEY_KEYPAD_SUBTRACT, false, MODE,     0,  -1 }, { HID_KEY_MINUS,       false, MODE,  0, -1 },
    { HID_KEY_KEYPAD_ADD,      true,  FEED,     0,  +1 }, { HID_KEY_EQUAL,       true,  FEED,  0, +1 },
    { HID_KEY_KEYPAD_SUBTRACT, true,  FEED,     0,  -1 }, { HID_KEY_MINUS,       true,  FEED,  0, -1 },
    { HID_KEY_KEYPAD_5,        false, HOLD,     0,   0 }, { HID_KEY_SPACE,       false, HOLD,  0,  0 },
    { HID_KEY_KEYPAD_0,        false, PARK,     0,   0 },
    { HID_KEY_KEYPAD_0,        true,  HOME,     0,   0 },
    { HID_KEY_KEYPAD_MULTIPLY, true,  SPINDLE,  0,   0 },
    { HID_KEY_KEYPAD_DIVIDE,   false, VACUUM,   0,   0 },
    { HID_KEY_KEYPAD_DIVIDE,   true,  LIGHT,    0,   0 },
    { HID_KEY_KEYPAD_ENTER,    false, RESUME,   0,   0 },
    { HID_KEY_BACKSPACE,       false, ABORT,    0,   0 }, { HID_KEY_ESCAPE,      false, ABORT, 0,  0 },
    { HID_KEY_BACKSPACE,       true,  UNLOCK,   0,   0 }, { HID_KEY_ESCAPE,      true,  UNLOCK, 0, 0 },
};

static bool in_report(const hid_keyboard_report_t& r, uint8_t key)
{
    for (uint8_t k : r.keycode) if (k == key) return true;
    return false;
}

static bool tool_of(uint8_t key, int8_t &tool)
{
    if (key == HID_KEY_GRAVE || key == HID_KEY_EUROPE_2)
        tool = -1;
    else if (key == HID_KEY_0)
        tool = 0;
    else if (key >= HID_KEY_1 && key <= HID_KEY_9)
        tool = key - HID_KEY_1 + 1;
    else
        return false;

    return true;
}

void Pendant::set_device(uint8_t addr, uint8_t idx, bool is_present)
{
    dev_addr = addr;
    dev_idx = idx;
    present = is_present;
    boot_protocol = false;
    protocol_tries = 0;
    next_protocol_try = us_ticker_read();
    leds = 0xFF;

    // Unplugged mid jog: the machine is moving on a key the operator can no longer release,
    // so this is a fault rather than a tidy stop.
    bool was_jogging = jogging != nullptr;
    jogging = nullptr;
    if (was_jogging && !is_present) machine_exec.halt(MachineExec::HALT_MANUAL, "pendant unplugged while jogging");
}

// TinyUSB assumes boot protocol after its own request even if the keyboard stalled it (still
// starting up at machine power-on), so ask again until the keyboard confirms
void Pendant::on_protocol(uint8_t idx, uint8_t protocol)
{
    if (!present || idx != dev_idx) return;
    boot_protocol = (protocol == HID_PROTOCOL_BOOT);
    if (boot_protocol) printk("USB keyboard ready\n");
}

void Pendant::on_report(const hid_keyboard_report_t& report)
{
    if (!boot_protocol) return;   // report protocol layout differs

    bool shifted = (report.modifier & (KEYBOARD_MODIFIER_LEFTSHIFT | KEYBOARD_MODIFIER_RIGHTSHIFT))
                   || in_report(report, HID_KEY_NUM_LOCK);

    const Key *held = nullptr;
    for (uint8_t k : report.keycode) {
        if (k == 0) continue;
        for (auto& e : keys) if (e.key == k && e.action == JOG) { held = &e; break; }
        if (held != nullptr) break;
    }
    if (held == nullptr) set_jog(nullptr);
    else if (held != jogging) set_jog(cont != shifted ? held : nullptr);

    bool t_held = in_report(report, HID_KEY_T);
    for (uint8_t k : report.keycode) {
        if (k == 0 || in_report(prev, k))
            continue;

        if (!t_held || !t_chord(k))
            key_down(k, shifted);
    }
    prev = report;
}

bool Pendant::t_chord(uint8_t key)
{
    int8_t tool = 0;
    if (key != HID_KEY_O && key != HID_KEY_C && !tool_of(key, tool))
        return false;

    if (machine_exec.progress().halted)
        return true;

    if (key == HID_KEY_O)
        post(Request::LOOSEN);
    else if (key == HID_KEY_C)
        post(Request::CLAMP);
    else
        post(Request::TOOL, tool);
    return true;
}

void Pendant::set_jog(const Key *k)
{
    if (k == jogging) return;
    jogging = k;

    if (k == nullptr) {
        machine_exec.abort_jog();
        return;
    }

    if (!jog_axis(k->axis, k->dir, cont_speeds[speed], true))
        jogging = nullptr;
}

bool Pendant::jog_axis(char axis, float delta, float scale, bool held)
{
    uint8_t n = machine_exec.progress().axes;
    int i = axis >= 'X' ? axis - 'X' : axis - 'A' + 3;
    if (i < 0 || i >= n || n > 5)
        return false;

    float deltas[5] = {0};
    deltas[i] = delta;
    return machine_exec.submit_jog(deltas, n, scale, held);
}

void Pendant::step(char axis, int8_t dir)
{
    if (!jog_axis(axis, dir * step_sizes[mode], 1.0f, false))
        printk("error:jog refused\n");
}

Pendant::Pendant()
{
    requests = xQueueCreateStatic(k_requests, sizeof(Request), request_store, &request_q);
}

void Pendant::post(Request::What what, int32_t value)
{
    Request r{what, value};
    if (xQueueSend(requests, &r, 0) != pdTRUE)
        printk("error:pendant busy, key dropped\n");
    else
        wake_main();
}

static void mdi(const char *fmt, int32_t value = 0)
{
    char text[16];
    snprintf(text, sizeof(text), fmt, (int)value);
    player_task.run_line(SerialMessage{&console_bus, text});
}

void Pendant::serve()
{
    Request r;
    if (xQueueReceive(requests, &r, 0) != pdTRUE)
        return;

    StreamOutput *all = &console_bus;
    switch (r.what) {
        case Request::UNLOCK:
            player_task.run_command("$X", all);
            break;
        case Request::HOME:
            player_task.run_command("$H", all);
            break;
        case Request::PARK:
            mdi("G28");
            break;
        case Request::HOLD_TOGGLE:
            player_task.run_command("toggle_pause", all);
            break;
        case Request::RESUME:
            player_task.run_command("resume", all);
            break;
        case Request::SPINDLE_ON:
            mdi("M3");
            break;
        case Request::SPINDLE_OFF:
            mdi("M5");
            break;
        case Request::FEED:
            mdi("M220 S%d", r.value);
            break;
        case Request::CLAMP:
            mdi("M490.1");
            break;
        case Request::LOOSEN:
            mdi("M490.2");
            break;
        case Request::TOOL:
            mdi("M6 T%d", r.value);
            break;
        case Request::VACUUM_ON:
            mdi("M801");
            break;
        case Request::VACUUM_OFF:
            mdi("M802");
            break;
        case Request::LIGHT_ON:
            mdi("M821");
            break;
        case Request::LIGHT_OFF:
            mdi("M822");
            break;
    }
}

void Pendant::key_down(uint8_t key, bool shifted)
{
    for (auto& k : keys) {
        if (k.key != key || k.shifted != shifted) continue;
        if (machine_exec.progress().halted && k.action != UNLOCK && k.action != HOME) return;
        switch (k.action) {
            case JOG:
                if (cont == shifted) step(k.axis, k.dir);
                break;
            case CONT:
                cont = !cont;
                printk("Jog %s\n", cont ? "continuous" : "step");
                break;
            // + and - pick how far a tap moves, or how fast a held key runs
            case MODE: {
                if (cont) {
                    const int n = sizeof(cont_speeds) / sizeof(cont_speeds[0]);
                    int i = speed + k.dir;
                    speed = i < 0 ? 0 : (i >= n ? n - 1 : i);
                    printk("Jog speed %d%%\n", (int)(cont_speeds[speed] * 100));
                } else {
                    const int n = sizeof(step_sizes) / sizeof(step_sizes[0]);
                    int i = mode + k.dir;
                    mode = i < 0 ? 0 : (i >= n ? n - 1 : i);
                    printk("Jog step %.2f mm\n", step_sizes[mode]);
                }
                break;
            }
            case FEED:
                feed_pct = feed_pct + 10 * k.dir;
                if (feed_pct < 10) feed_pct = 10;
                if (feed_pct > 200) feed_pct = 200;
                post(Request::FEED, feed_pct);
                break;
            case HOLD: {
                ExecProgress p = machine_exec.progress();
                if (p.feed_hold_enabled) machine_exec.hold(!p.feed_hold);
                else post(Request::HOLD_TOGGLE);
                break;
            }
            case ABORT:
                machine_exec.halt(MachineExec::HALT_MANUAL, "stopped from pendant");
                break;
            case UNLOCK:  post(Request::UNLOCK); break;
            case HOME:    post(Request::HOME); break;
            case PARK:    post(Request::PARK); break;
            case RESUME:  post(Request::RESUME); break;
            case VACUUM: {
                MachineTelemetry::LiveStatus s;
                MachineTelemetry::get_live_status(s);
                post((s.flags & MachineTelemetry::LiveStatus::F_VACUUM_ON) ? Request::VACUUM_OFF : Request::VACUUM_ON);
                break;
            }
            case LIGHT: {
                MachineTelemetry::LiveStatus s;
                MachineTelemetry::get_live_status(s);
                post((s.flags & MachineTelemetry::LiveStatus::F_LIGHT_ON) ? Request::LIGHT_OFF : Request::LIGHT_ON);
                break;
            }
            case SPINDLE: {
                MachineTelemetry::LiveStatus s;
                MachineTelemetry::get_live_status(s);
                if (s.flags & MachineTelemetry::LiveStatus::F_SPINDLE_ON) post(Request::SPINDLE_OFF);
                else if (s.spindle_target > 0.0F) post(Request::SPINDLE_ON);
                break;
            }
        }
        return;
    }
}

void Pendant::tick()
{
    uint32_t now = us_ticker_read();
    if (present && !boot_protocol && protocol_tries < 20 && (int32_t)(now - next_protocol_try) >= 0) {
        protocol_tries++;
        next_protocol_try = now + 500000;
        tuh_hid_set_protocol(dev_addr, dev_idx, HID_PROTOCOL_BOOT);
        if (protocol_tries == 20) printk("USB keyboard did not accept boot protocol\n");
    }
    if (now - last_led_check >= 100000) {
        last_led_check = now;
        update_leds(now);
    }
}

// NumLock LED (the only one on a numpad): off idle, on running, slow blink hold, fast blink alarm,
// short blink not homed. CapsLock: continuous jog mode. ScrollLock: alarm.
void Pendant::update_leds(uint32_t now)
{
    if (!present) return;
    bool fast = (now / 250000) & 1, slow = (now / 1000000) & 1, pulse = (now % 1000000) < 200000;
    ExecProgress p = machine_exec.progress();
    uint8_t state = status_merge_state(p.state, player.host_state());
    uint8_t v = 0;
    if (state == ALARM)                           v |= fast ? KEYBOARD_LED_NUMLOCK : 0;
    else if (state == HOLD || state == SUSPEND)   v |= slow ? KEYBOARD_LED_NUMLOCK : 0;
    else if (state == RUN || state == HOME || state == JOG) v |= KEYBOARD_LED_NUMLOCK;
    else if (!p.homed)                            v |= pulse ? KEYBOARD_LED_NUMLOCK : 0;
    if (cont) v |= KEYBOARD_LED_CAPSLOCK;
    if (state == ALARM && fast) v |= KEYBOARD_LED_SCROLLLOCK;
    if (v == leds) return;
    static uint8_t out;
    out = v;
    if (tuh_hid_set_report(dev_addr, dev_idx, 0, HID_REPORT_TYPE_OUTPUT, &out, 1)) leds = v;   // else retry next tick
}
