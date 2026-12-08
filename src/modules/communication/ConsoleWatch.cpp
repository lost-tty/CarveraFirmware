#include "ConsoleWatch.h"

#include "ConsoleServer.h"
#include "Player.h"
#include "ATCHandler.h"
#include "Robot.h"
#include "libs/Kernel.h"
#include "libs/Frame.h"
#include "task.h"

#include <algorithm>
#include <cstring>

namespace {
    struct FixedStream : StreamOutput {
        char buf[256];
        size_t len = 0;
        int puts(const char *s, int size = 0) override
        {
            size_t n = size == 0 ? strlen(s) : (size_t)size;
            size_t take = n < sizeof(buf) - len ? n : sizeof(buf) - len;
            memcpy(buf + len, s, take);
            len += take;
            return (int)n;
        }
        void send(uint8_t, const void *p, size_t n) override { puts((const char *)p, (int)n); }
    };
}

static_assert(ConsoleWatch::WATCHERS == MAX_SESSIONS + 2,
              "the USB console, every session and the web console");

void ConsoleWatch::on_module_loaded()
{
    static const SimpleShell::Command k_cmds[] = {
        { "watch", &ConsoleWatch::shell, "on|off - push the job, status and modal state as they change", SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_slot, k_cmds, this);

    static Kernel::Service main_svc;
    Kernel::add_main_service(main_svc, [](void *p) { static_cast<ConsoleWatch *>(p)->service(); }, this);
}

void ConsoleWatch::shell(void *self, const char *, std::string args, StreamOutput *stream)
{
    ConsoleWatch *w = static_cast<ConsoleWatch *>(self);
    std::string what = shift_parameter(args);
    if (what == "off") {
        w->remove(stream);
        stream->printf("watch off\r\n");
    } else if (what != "on") {
        stream->printf("error:watch on|off\r\n");
    } else if (w->add(stream)) {
        stream->printf("watch on\r\n");
    } else {
        stream->printf("error:%d consoles watch already\r\n", WATCHERS);
    }
}

bool ConsoleWatch::add(StreamOutput *stream)
{
    StreamOutput **slot = std::find(watchers, watchers + WATCHERS, stream);
    if (slot == watchers + WATCHERS)
        slot = std::find(watchers, watchers + WATCHERS, nullptr);

    if (slot == watchers + WATCHERS)
        return false;

    *slot = stream;
    TickType_t again = xTaskGetTickCount() - pdMS_TO_TICKS(AGAIN_MS);
    job.at = status.at = modal.at = atc.at = again;
    due = true;
    push_timer.start();
    return true;
}

void ConsoleWatch::remove(StreamOutput *stream)
{
    std::replace(watchers, watchers + WATCHERS, stream, (StreamOutput *)nullptr);
    if (std::count(watchers, watchers + WATCHERS, nullptr) == WATCHERS)
        push_timer.stop();
}

void ConsoleWatch::service()
{
    if (!due)
        return;

    due = false;
    TickType_t now = xTaskGetTickCount();
    FixedStream text;
    player.job_status("", &text);
    push(Frame::JOB, job, text.buf, text.len, now);

    size_t n;
    const char *s = THEKERNEL->get_query_string(n);
    push(Frame::STATUS, status, s, n, now);

    text.len = 0;
    THEROBOT.print_state(&text);
    push(Frame::MODAL, modal, text.buf, text.len, now);

    text.len = 0;
    atc_handler.print_state(&text);
    push(Frame::ATC, atc, text.buf, text.len, now);
}

void ConsoleWatch::push(uint8_t type, Pushed &last, const char *text, size_t len, TickType_t now)
{
    uint16_t crc = Frame::crc16(0, (const uint8_t *)text, len);
    if (crc == last.crc && now - last.at < pdMS_TO_TICKS(AGAIN_MS))
        return;

    last.crc = crc;
    last.at = now;
    for (StreamOutput *s : watchers) {
        if (s != nullptr)
            s->send(type, text, len);
    }
}
