#include "UploadSink.h"

#include "libs/Frame.h"
#include "libs/MainWake.h"

#include <algorithm>
#include <cstring>
#include <unistd.h>

namespace {
    // the ring's contents and its indices pass between the tasks: neither side's accesses to
    // the one may move past its write of the other
    inline void ordered()
    {
        __asm volatile("" ::: "memory");
    }

    // ticks a frame waits for the main loop to finish writing the half it needs
    const int WRITE_WAIT_TICKS = 50;
}

void UploadSink::start(int fd, SharedBuffer* gather)
{
    this->fd = fd;
    this->gather = gather;
    half = gather->size / 2;
    if (writer == nullptr)
        writer = xSemaphoreCreateMutexStatic(&writer_store);

    writing = busy = false;
    state = HDR0;
    data_max = 0;
    next_seq = good_seq = 0;
    ask_seq = 0;
    hstate[0] = hstate[1] = FREE;
    key_head = key_tail = 0;
    fill = wr = 0;
    fill_len = 0;
    frame_off = 0;
    md5 = MD5();
    md5_at = 0;
    md5_ok = true;
    file_at = 0;
    resync_due = write_failed = false;
    file_size = 0;
    ring_head = ring_tail = 0;
}

void UploadSink::expect_data(uint32_t count, uint16_t max)
{
    data_count = count;
    data_max = max;
    ordered();
    next_seq = 1;
}

void UploadSink::take(const uint8_t* p, size_t n)
{
    if (resync_due) {
        abandon();
        resync_due = false;
    }
    while (n > 0) {
        if (state == BODY) {
            size_t run = std::min<size_t>(n, len - pos);
            body(p, run);
            p += run;
            n -= run;
            continue;
        }
        step(*p++);
        n--;
    }
}

// The frame's head and tail, a byte at a time, as Frame::Decoder reads them.
void UploadSink::step(uint8_t c)
{
    switch (state) {
    case HDR0:
        if (c == (Frame::HEADER >> 8))
            state = HDR1;
        break;

    case HDR1:
        if (c == (Frame::HEADER & 0xFF))
            state = LEN0;
        else if (c != (Frame::HEADER >> 8))
            state = HDR0;
        break;

    case LEN0:
        len = (uint16_t)c << 8;
        crc = Frame::crc16(0, &c, 1);
        state = LEN1;
        break;

    case LEN1:
        len |= c;
        crc = Frame::crc16(crc, &c, 1);
        if (len < 3) {
            state = HDR0;
            break;
        }
        len -= 3;
        state = TYPE;
        break;

    case TYPE: {
        type = c;
        crc = Frame::crc16(crc, &c, 1);
        pos = 0;
        data = type == Frame::FILE_DATA;
        // a data frame longer than asked for is not written; another frame is kept only if
        // it fits whole into the ring
        writing = busy = false;
        keep = false;
        key = type == Frame::CTRL_SINGLE && len == 1;
        if (!data && !key && len <= SMALL_MAX) {
            uint16_t used = (ring_tail + RING - ring_head) % RING;
            keep = RING - 1 - used >= 3 + len;
            frame_at = ring_tail;
        }
        state = len ? BODY : CRC0;
        break;
    }

    case CRC0:
        rx_crc = (uint16_t)c << 8;
        state = CRC1;
        break;

    case CRC1:
        rx_crc |= c;
        state = FTR0;
        break;

    case FTR0:
        if (c == (Frame::FOOTER >> 8)) {
            state = FTR1;
        } else {
            end_frame(false);
        }
        break;

    case FTR1:
        end_frame(c == (Frame::FOOTER & 0xFF) && rx_crc == crc);
        break;

    case BODY:
        break;
    }
}

void UploadSink::body(const uint8_t* p, size_t n)
{
    crc = Frame::crc16(crc, p, n);
    uint16_t end = pos + n;
    if (data) {
        // the sequence number first: only the frame waited for is written
        while (pos < 4 && n > 0) {
            seq_bytes[pos++] = *p++;
            n--;
            if (pos == 4) {
                seq = Frame::be32(seq_bytes);
                bool wanted = next_seq != 0 && seq == next_seq && len - 4u <= data_max
                              && !write_failed;
                writing = wanted && gather->take(this) && make_free(fill);
                busy = wanted && !writing;
                fill_len = 0;
                frame_off = 0;
            }
        }
        while (writing && n > 0) {
            size_t run = std::min<size_t>(n, half - fill_len);
            memcpy(gather->data + fill * half + fill_len, p, run);
            fill_len += run;
            pos += run;
            p += run;
            n -= run;
            if (fill_len == half && pos < len) {
                hand(false);
                if (!make_free(fill)) {
                    writing = false;
                    busy = true;
                }
            }
        }
    } else if (keep) {
        for (size_t i = 0; i < n; i++)
            ring[(frame_at + 3 + pos + i) % RING] = p[i];
    } else if (key && n > 0) {
        key_byte = p[0];
    }
    pos = end;
    if (pos == len)
        state = CRC0;
}

void UploadSink::end_frame(bool ok)
{
    state = HDR0;
    if (writing) {
        writing = false;
        if (ok) {
            hand(true);
            file_size += len - 4;
            next_seq = seq + 1;
            ask_seq = seq < data_count ? seq + 1 : 0;
            return;
        }
        // the retry writes over what was handed; the half filling is dropped
        ask_seq = seq;
        return;
    }
    if (busy) {
        busy = false;
        ask_seq = seq;
        return;
    }
    if (key && ok) {
        uint8_t next = (key_tail + 1) % KEYS;
        if (next == key_head) {
            keys[(key_tail + KEYS - 1) % KEYS] = key_byte;
        } else {
            keys[key_tail] = key_byte;
            ordered();
            key_tail = next;
        }
        wake_main();
        return;
    }
    if (keep && ok) {
        ring[frame_at % RING] = type;
        ring[(frame_at + 1) % RING] = len >> 8;
        ring[(frame_at + 2) % RING] = len & 0xFF;
        ordered();
        ring_tail = (frame_at + 3 + len) % RING;
        wake_main();
    }
}

// A frame cut short: dropped as if its CRC had failed, but not asked for again.
void UploadSink::abandon()
{
    writing = false;
    busy = false;
    state = HDR0;
}

void UploadSink::hand(bool last)
{
    uint8_t h = fill;
    hoff[h] = file_size + frame_off;
    hlen[h] = fill_len;
    hseq[h] = seq;
    hlast[h] = last;
    frame_off += fill_len;
    ordered();
    hstate[h] = READY;
    fill = h ^ 1;
    fill_len = 0;
    wake_main();
}

// As the writer: the full halves to the card, in order. false: another write is under way
// past wait.
bool UploadSink::write_ready(TickType_t wait)
{
    if (xSemaphoreTake(writer, wait) != pdTRUE)
        return false;

    while (hstate[wr] == READY)
        write_half(wr);

    xSemaphoreGive(writer);
    return true;
}

// The half to fill next. One the main loop has not written yet is written from here; a write
// under way gets a moment to finish. false: the frame waits for the next ask.
bool UploadSink::make_free(uint8_t h)
{
    if (hstate[h] == FREE)
        return true;

    return write_ready(WRITE_WAIT_TICKS);
}

void UploadSink::write_half(uint8_t h)
{
    ordered();
    const uint8_t* p = gather->data + h * half;
    size_t n = hlen[h];
    long at = hoff[h];
    bool last = hlast[h];
    uint32_t frame = hseq[h];
    if (file_at != at)
        file_at = ::lseek(fd, at, SEEK_SET);

    if (file_at != at || ::write(fd, p, n) != (ssize_t)n)
        write_failed = true;
    else
        file_at += n;

    // the md5 rolls along the file; a half written again breaks it
    if (md5_ok && (uint32_t)at == md5_at) {
        md5.update(p, n);
        md5_at += n;
    } else {
        md5_ok = false;
    }

    wr = h ^ 1;
    ordered();
    hstate[h] = FREE;
    if (last) {
        good_seq = frame;
        wake_main();
    }
}

void UploadSink::service()
{
    write_ready(0);
}

bool UploadSink::next_key(uint8_t& c)
{
    uint8_t head = key_head;
    if (head == key_tail)
        return false;

    ordered();
    c = keys[head];
    ordered();
    key_head = (head + 1) % KEYS;
    return true;
}

bool UploadSink::next_frame(uint8_t& type, uint8_t* payload, uint16_t& len)
{
    uint16_t head = ring_head;
    if (head == ring_tail)
        return false;

    ordered();
    type = ring[head];
    len = (uint16_t)ring[(head + 1) % RING] << 8 | ring[(head + 2) % RING];
    for (uint16_t i = 0; i < len; i++)
        payload[i] = ring[(head + 3 + i) % RING];

    ordered();
    ring_head = (head + 3 + len) % RING;
    return true;
}

size_t UploadSink::reply(uint8_t* out, size_t room)
{
    if (ask_seq == 0 || room < Frame::OVERHEAD + 4)
        return 0;

    uint8_t p[4];
    Frame::put_be32(p, ask_seq);
    ask_seq = 0;
    return Frame::encode(Frame::FILE_DATA, p, sizeof(p), out);
}

std::string UploadSink::md5_hex()
{
    return md5.finalize().hexdigest();
}
