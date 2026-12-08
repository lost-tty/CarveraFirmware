#include "FrameConsole.h"

#include "libs/Kernel.h"
#include "libs/Logging.h"
#include "libs/MainWake.h"
#include "SimpleShell.h"
#include "FileTransfer.h"

#include <cstring>
#include <string>

uint16_t FrameConsole::feed(const uint8_t *p, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uint8_t c = p[i];
        if (mode == FRAMED) {
            if (decoder.feed(c)) {
                on_frame();
                if (decoder.type() == Frame::FILE_START) return i + 1;
            }
            continue;
        }
        if (skip == 0 && raw_len == 0 && (decoder.in_frame() || c == (Frame::HEADER >> 8))) {
            if (decoder.feed(c)) {
                mode = FRAMED;
                on_frame();
                if (decoder.type() == Frame::FILE_START) return i + 1;
                continue;
            }
            if (decoder.in_frame() || c == (Frame::HEADER >> 8))
                continue;
        }
        if (skip != 0 || c == 0xFF || c < 0x80)
            feed_raw(c);
    }
    return len;
}

void FrameConsole::feed_raw(uint8_t c)
{
    if (skip != 0) { skip--; return; }
    switch (c) {
        case 0xFF: skip = 2; break;
        case '\0': break;
        case '\r':
        case '\n':
            if (raw_len > 0 && raw_len <= RX_LINE_BUF - 2) {
                // CarveraController probes for raw Smoothie with "echo echo\n" before trying
                // Makera frames; drop that probe while AUTO so it falls through to MakeraProtocol.
                if (mode == AUTO && raw_len == 9 && memcmp(rx_frame, "echo echo", 9) == 0) {
                    raw_len = 0;
                    break;
                }
                mode = RAW;
                queue_frame(Frame::CTRL_MULTI, rx_frame, raw_len);
            }
            raw_len = 0;
            break;
        case '\b':
        case 0x7F:
            if (raw_len > 0 && raw_len <= RX_LINE_BUF - 2) raw_len--;
            break;
        case '?':
        case '!':
        case '~':
            if (raw_len == 0) { mode = RAW; handle_key(c); break; }
            if (raw_len < RX_LINE_BUF - 2) rx_frame[raw_len++] = c;
            else raw_len = RX_LINE_BUF;
            break;
        default:
            if (c < 0x20 && c != '\t') { mode = RAW; handle_key(c); }
            else if (raw_len < RX_LINE_BUF - 2) rx_frame[raw_len++] = c;
            else raw_len = RX_LINE_BUF;
            break;
    }
}

void FrameConsole::on_frame()
{
    console_frame(decoder.type(), decoder.payload(), decoder.length());
}

// A frame of this client's, from the decoder or found by an upload in its own buffer: a
// transfer's to the transfer, a key acted on, a line queued.
void FrameConsole::console_frame(uint8_t type, const uint8_t *p, uint16_t len)
{
    if (type >= Frame::FILE_MD5 && type <= Frame::FILE_RETRY) {
        file_transfer.take_frame(this, type, p, len);
        return;
    }
    if (type != Frame::CTRL_SINGLE) {
        queue_frame(type, p, len);
        return;
    }
    if (len < 1) return;
    handle_key(p[0]);
}

void FrameConsole::handle_key(uint8_t c)
{
    switch (c) {
        case '?':
            THEKERNEL->send_query(this, Frame::STATUS);
            break;
        case '*':
            THEKERNEL->send_diagnose(this, Frame::DIAG);
            break;
        default:
            SimpleShell::control_char(c, this);
            break;
    }
}

void FrameConsole::pump()
{
    std::string line;
    if (!next_line(line))
        return;

    SimpleShell::run(line, this);
    wake_main();
}

void FrameConsole::queue_frame(uint8_t type, const uint8_t *p, uint16_t len)
{
    switch (type) {
        case Frame::CTRL_MULTI:
        case Frame::FILE_START: {
            if ((int)len + 1 > buffer.capacity() - buffer.size()) {
                printk("console: line dropped, buffer full\n");
                return;
            }
            char last = '\n';
            for (uint16_t i = 0; i < len; i++) {
                char c = p[i] == '\r' ? '\n' : p[i];
                if (c == '\n' && last == '\n') continue;
                buffer.push_back(c);
                last = c;
            }
            if (last != '\n') buffer.push_back('\n');
            break;
        }

        default:
            break;
    }
}

bool FrameConsole::next_line(std::string &line)
{
    bool complete = false;
    int index = buffer.tail;
    while (index != buffer.head) {
        if (buffer.buffer[index] == '\n') { complete = true; break; }
        index = buffer.next_block_index(index);
    }
    if (!complete) return false;
    line.clear();
    for (;;) {
        char c;
        buffer.pop_front(c);
        if (c == '\n') return true;
        line += c;
    }
}
