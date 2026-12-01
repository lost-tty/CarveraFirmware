#include "PlayerTask.h"

#include "GcodeDispatch.h"
#include "Player.h"
#include "Program.h"
#include "SimpleShell.h"
#include "libs/Kernel.h"
#include "libs/Logging.h"
#include "libs/Watchdog.h"
#include "Robot.h"

#include <cstring>

PlayerTask player_task;
StackType_t PlayerTask::stack[PlayerTask::k_stack_words];
uint8_t PlayerTask::lines_store[PlayerTask::k_lines * sizeof(PlayerTask::Line)];

bool PlayerTask::on_player(const char *cmd)
{
    if(strcasecmp(cmd, "$H") == 0)
        return true;

    void *owner= SimpleShell::context_of(cmd);
    return owner == &player || owner == &program;
}

void PlayerTask::start()
{
    msg.message.reserve(sizeof(Line::text));
    lines= xQueueCreateStatic(k_lines, sizeof(Line), lines_store, &lines_q);
    handle= xTaskCreateStatic(run, "Player", k_stack_words, this, k_priority, stack, &task);
    watchdog.watch(handle);
}

void PlayerTask::wake()
{
    if(handle != nullptr)
        xTaskNotifyGive(handle);
}

void PlayerTask::run(void *self)
{
    ((PlayerTask *)self)->loop();
}

// Homing at boot and the boot sub start here, so every motion request begins on this task.
// The sub's lines queue behind the homing, and reading a position waits for it to end.
void PlayerTask::loop()
{
    if(THEROBOT.homes_on_boot())
        gcode_dispatch.home(&THEKERNEL->streams);

    program.run_sub("boot");
    while(true) {
        watchdog.alive();
        serve_lines();
        gcode_dispatch.service();
        player.service();
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(k_poll_ms));
    }
}

void PlayerTask::run_line(const SerialMessage &line)
{
    if(on_task()) {
        gcode_dispatch.run_mdi(line);
        return;
    }
    post(LINE, line.message, line.stream);
}

void PlayerTask::run_command(const std::string &line, StreamOutput *stream)
{
    if(on_task()) {
        simpleshell.run_command(line, stream);
        return;
    }
    post(COMMAND, line, stream);
}

void PlayerTask::file_changed(const char *path)
{
    if(on_task()) {
        program.file_changed(path);
        return;
    }
    post(FILE, path, nullptr);
}

void PlayerTask::post(Kind kind, const std::string &text, StreamOutput *stream)
{
    Line l;
    if(text.size() >= sizeof(l.text)) {
        if(stream != nullptr)
            stream->printf("error:line too long\r\n");

        return;
    }
    memcpy(l.text, text.c_str(), text.size() + 1);
    l.stream= stream;
    l.kind= kind;
    while(xQueueSend(lines, &l, pdMS_TO_TICKS(k_poll_ms)) != pdTRUE)
        watchdog.alive();

    wake();
}

void PlayerTask::serve_lines()
{
    Line l;
    while(xQueueReceive(lines, &l, 0) == pdTRUE) {
        if(l.kind == COMMAND) {
            command(l.text, l.stream);
            continue;
        }
        if(l.kind == FILE) {
            program.file_changed(l.text);
            continue;
        }
        msg.stream= l.stream;
        msg.message.assign(l.text);
        gcode_dispatch.run_mdi(msg);
    }
}

// without the shell's Gather, which is one for all tasks
void PlayerTask::command(char *text, StreamOutput *stream)
{
    char *p= text;
    while(*p == ' ' || *p == '\t')
        p++;

    char *cmd= p;
    while(*p != '\0' && *p != ' ' && *p != '\t')
        p++;

    if(*p != '\0')
        *p++= '\0';

    if(strcasecmp(cmd, "$H") == 0) {
        gcode_dispatch.home(stream);
        return;
    }
    simpleshell.parse_command(cmd, p, stream);
}
