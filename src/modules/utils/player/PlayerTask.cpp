#include "PlayerTask.h"

#include "libs/MachineExec.h"
#include "libs/HostHooks.h"

#include "Player.h"
#include "Program.h"
#include "SimpleShell.h"
#include "libs/StreamOutputPool.h"
#include "libs/Logging.h"
#include "libs/Watchdog.h"

#include <cstring>

PlayerTask player_task;
StackType_t PlayerTask::stack[PlayerTask::k_stack_words];
uint8_t PlayerTask::lines_store[PlayerTask::k_lines * sizeof(PlayerTask::Line)];

bool PlayerTask::on_player(const char *cmd)
{
    if(strcasecmp(cmd, "$H") == 0 || strcasecmp(cmd, "$X") == 0)
        return true;

    void *owner= SimpleShell::context_of(cmd);
    return owner == &player || owner == &program;
}

void PlayerTask::start()
{
    lines= xQueueCreateStatic(k_lines, sizeof(Line), lines_store, &lines_q);
    set_host_hooks(
        []() { player_task.wake(); },
        []() { return player_task.on_task() && player_task.pending(); });
    handle= xTaskCreateStatic(run, "Player", k_stack_words, this, tskIDLE_PRIORITY, stack, &task);
    watchdog.watch(handle);
    vTaskPrioritySet(handle, k_priority);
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
    if(machine_exec.homes_on_boot())
        program.home(&console_bus);

    program.run_sub("boot");
    while(true) {
        watchdog.alive();
        program.drain_halt_cleanup();
        serve_lines();
        program.service();
        player.service();
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(k_poll_ms));
    }
}

void PlayerTask::run_line(const SerialMessage &line)
{
    if(on_task()) {
        program.run_mdi(line.message.data(), line.message.size(), line.stream);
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
        program.run_mdi(l.text, strlen(l.text), l.stream);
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
        program.home(stream);
        return;
    }
    if(strcasecmp(cmd, "$X") == 0) {
        program.unlock();
        return;
    }
    if(strcasecmp(cmd, "toggle_pause") == 0) {
        simpleshell.parse_command(program.suspended() ? "resume" : "suspend", "", stream);
        return;
    }
    simpleshell.parse_command(cmd, p, stream);
}
