#include "StreamOutput.h"
#include "Frame.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <new>

static StaticSemaphore_t output_lock_store;
static SemaphoreHandle_t output_lock = xSemaphoreCreateRecursiveMutexStatic(&output_lock_store);

static StaticSemaphore_t broadcast_lock_store;
static SemaphoreHandle_t broadcast_lock = xSemaphoreCreateMutexStatic(&broadcast_lock_store);

static std::string shared_cwd = "/";

const std::string &StreamOutput::cwd() const { return shared_cwd; }
void StreamOutput::set_cwd(const std::string &path) { shared_cwd = path; }

static void lock_output()
{
    xSemaphoreTakeRecursive(output_lock, portMAX_DELAY);
}

static void unlock_output()
{
    xSemaphoreGiveRecursive(output_lock);
}

void StreamOutput::console_lock() { lock_output(); }
void StreamOutput::console_unlock() { unlock_output(); }

void StreamOutput::lock_broadcast() { xSemaphoreTake(broadcast_lock, portMAX_DELAY); }
void StreamOutput::unlock_broadcast() { xSemaphoreGive(broadcast_lock); }

// longer payloads are split into several frames of the same type
static const size_t MAX_FRAME_PAYLOAD = 256;   // with its framing, fits the wifi ring twice
static uint8_t frame_buf[MAX_FRAME_PAYLOAD + Frame::OVERHEAD];

// the gathered text sits at the payload offset of frame_buf, so encode() needs no copy
static uint8_t *const gather_buf = frame_buf + Frame::PAYLOAD_AT;
static StreamOutput *gather_to = nullptr;
static size_t gathered = 0;

// caller holds output_lock
static void send_gathered()
{
    if (gathered == 0)
        return;

    size_t n = gathered;
    gathered = 0;
    if (gather_to->raw()) {
        gather_to->puts(reinterpret_cast<const char *>(gather_buf), n);
    } else {
        size_t total = Frame::encode(Frame::INFO, gather_buf, n, frame_buf);
        gather_to->puts(reinterpret_cast<const char *>(frame_buf), total);
    }
}

void StreamOutput::puts_source(TxSource *s)
{
    uint8_t piece[64];
    size_t len = s->size();
    lock_output();
    send_gathered();
    for (size_t at = 0; at < len; at += sizeof(piece)) {
        size_t n = len - at < sizeof(piece) ? len - at : sizeof(piece);
        s->read(at, piece, n);
        puts(reinterpret_cast<const char *>(piece), n);
    }
    unlock_output();
}

void StreamOutput::flush_gathered()
{
    lock_output();
    send_gathered();
    unlock_output();
}

StreamOutput::Gather::Gather(StreamOutput *s)
{
    lock_output();
    send_gathered();
    prev = gather_to;
    gather_to = s;
    unlock_output();
}

StreamOutput::Gather::~Gather()
{
    lock_output();
    send_gathered();
    gather_to = prev;
    unlock_output();
}

void StreamOutput::send(uint8_t type, const void *payload, size_t len)
{
    lock_output();

    bool is_raw = raw();
    if (is_raw && (len == 0 || type < Frame::STATUS || type > Frame::INFO || type == Frame::LOAD_FINISH)) {
        unlock_output();
        return;
    }

    const uint8_t *p = static_cast<const uint8_t *>(payload);
    if (type == Frame::INFO && gather_to == this && len <= MAX_FRAME_PAYLOAD) {
        if (gathered + len > MAX_FRAME_PAYLOAD)
            send_gathered();

        memcpy(gather_buf + gathered, p, len);
        gathered += len;
        unlock_output();
        return;
    }

    // send the gathered text before this output
    send_gathered();
    do {
        size_t n = len > MAX_FRAME_PAYLOAD ? MAX_FRAME_PAYLOAD : len;
        if (is_raw) {
            puts(reinterpret_cast<const char *>(p), n);
        } else {
            size_t total = Frame::encode(type, p, n, frame_buf);
            puts(reinterpret_cast<const char *>(frame_buf), total);
        }
        p += n;
        len -= n;
    } while (len > 0);

    unlock_output();
}

// A message that fits a frame costs no heap: one static buffer, held under the output lock
// through send(). A longer one takes a heap buffer, truncated only when there is none.
static int format_and_send(StreamOutput *self, const char *prefix, const char *suffix,
                           const char *format, va_list args)
{
    static char text[MAX_FRAME_PAYLOAD + 1];
    size_t plen = prefix ? strlen(prefix) : 0;
    size_t slen = suffix ? strlen(suffix) : 0;
    va_list again;
    va_copy(again, args);
    lock_output();
    if (plen) memcpy(text, prefix, plen);
    size_t room = sizeof(text) > plen + slen ? sizeof(text) - plen - slen : 1;
    int body = vsnprintf(text + plen, room, format, args);
    if (body < 0) body = 0;
    size_t total = plen + (size_t)body + slen;
    char *buffer = text;
    if (total >= sizeof(text)) {
        buffer = new (std::nothrow) char[total + 1];
        if (buffer == nullptr) {
            buffer = text;
            size_t cap = sizeof(text) - 1 - slen;
            if (slen) memcpy(buffer + cap, suffix, slen);
            total = sizeof(text) - 1;
        } else {
            if (plen) memcpy(buffer, prefix, plen);
            vsnprintf(buffer + plen, (size_t)body + 1, format, again);
            if (slen) memcpy(buffer + plen + body, suffix, slen);
        }
    } else if (slen) {
        memcpy(text + plen + body, suffix, slen);
    }
    self->send(Frame::INFO, buffer, total);
    unlock_output();
    va_end(again);
    if (buffer != text)
        delete[] buffer;

    return (int)total;
}

int StreamOutput::printf(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    int result = vprintf(format, args);
    va_end(args);
    return result;
}

int StreamOutput::vprintf(const char *format, va_list args)
{
    return format_and_send(this, nullptr, nullptr, format, args);
}

int StreamOutput::errorf(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    int result = format_and_send(this, "error:", "\r\n", format, args);
    va_end(args);
    return result;
}
