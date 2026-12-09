#ifndef _WATCHDOG_H
#define _WATCHDOG_H

#include <atomic>
#include <stdint.h>

#include "Module.h"
#include "SoftTimer.h"
#include "task.h"

typedef enum
{
    WDT_MRI,
    WDT_RESET,
} WDT_ACTION;

class Watchdog : public Module {
public:
    Watchdog(uint32_t timeout, WDT_ACTION action)
        : feed_timer("Watchdog", FEED_MS, true, this, &Watchdog::tick),
          timeout(timeout), action(action) {}

    void arm();
    void feed();

    void on_module_loaded();

    // a watched task reports in, from its loop or from inside a blocking wait; the dog is fed
    // only once every watched task has since the last tick
    void alive();
    void watch(TaskHandle_t task);

    void configure(uint32_t new_timeout, WDT_ACTION new_action) {
        timeout = new_timeout;
        action = new_action;
    }

private:
    static const uint32_t FEED_MS = 1000;   // well under the 10 s timeout

    void tick();

    SoftTimer feed_timer;
    static const int WATCHED = 3;
    TaskHandle_t watched[WATCHED] = {};
    uint8_t n_watched = 0;
    std::atomic<uint8_t> alive_bits{0};
    uint32_t timeout;
    WDT_ACTION action;
};

extern Watchdog watchdog;

#endif /* _WATCHDOG_H */
