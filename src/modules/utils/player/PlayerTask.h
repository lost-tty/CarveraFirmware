#pragma once

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "libs/SerialMessage.h"

#include <stdint.h>
#include <string>

class StreamOutput;

// The task that runs the program: the job's lines, console G-code and the job commands, in
// order. Other tasks hand it lines; it alone touches the dispatcher and the program.
class PlayerTask {
public:
    void start();
    void wake();
    bool on_task() const { return xTaskGetCurrentTaskHandle() == handle; }
    bool stack_low(size_t reserve = 512) const
    {
        volatile uintptr_t sp = reinterpret_cast<uintptr_t>(&sp);
        uintptr_t base = reinterpret_cast<uintptr_t>(stack);
        uintptr_t top = base + sizeof(stack);
        return on_task() && sp >= base && sp < top && (sp - base) < reserve;
    }
    bool pending() const { return lines != nullptr && uxQueueMessagesWaiting(lines) != 0; }

    // a G-code line from a console, run in turn with the job's
    void run_line(const SerialMessage &msg);
    // a shell command of the player's or the program's, see on_player()
    void run_command(const std::string &line, StreamOutput *stream);
    static bool on_player(const char *cmd);
    // a file on the card changed: the program's macro index follows
    void file_changed(const char *path);

    static const uint16_t k_stack_words = 768;
    static const UBaseType_t k_priority = 2;

private:
    static void run(void *self);
    void loop();
    void serve_lines();
    void command(char *text, StreamOutput *stream);

    enum Kind : uint8_t { LINE, COMMAND, FILE };
    struct Line {
        char text[256];
        StreamOutput *stream;
        Kind kind;
    };
    void post(Kind kind, const std::string &text, StreamOutput *stream);

    static const uint8_t k_lines = 2;
    static const uint32_t k_poll_ms = 1000;
    static StackType_t stack[k_stack_words];
    static uint8_t lines_store[k_lines * sizeof(Line)];
    StaticTask_t task;
    TaskHandle_t handle{nullptr};
    QueueHandle_t lines{nullptr};
    StaticQueue_t lines_q;
};

extern PlayerTask player_task;
