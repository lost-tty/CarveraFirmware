#ifndef UPLOADSINK_H
#define UPLOADSINK_H

#include "StreamOutput.h"
#include "libs/SharedBuffer.h"
#include "md5.h"
#include "FreeRTOS.h"
#include "semphr.h"

#include <cstdint>
#include <string>

// Takes an upload's frames as they arrive, in the wifi task or, on serial, in the main loop.
// A data frame fills the shared buffer half by half. A full half goes to the card from the
// main loop (service) while the next one fills, before the frame's CRC is known: a bad frame
// is written over by its retry, and the md5 rolled along the file is then off (md5_valid).
// The frame's last half goes once its CRC is good.
class UploadSink : public RxSink {
public:
    static const uint16_t SMALL_MAX = 128;   // largest other frame kept, payload bytes

    void start(int fd, SharedBuffer* gather);
    // before asking for the first data frame: count frames of up to max payload bytes
    void expect_data(uint32_t count, uint16_t max);
    // a frame cut short: the main loop is asking again
    void resync() { resync_due = true; }

    void take(const uint8_t* p, size_t n) override;
    size_t reply(uint8_t* out, size_t room) override;

    // the main loop's side
    void service();                      // writes the halves that are full
    bool next_frame(uint8_t& type, uint8_t* payload, uint16_t& len);
    bool next_key(uint8_t& c);           // a control byte, ahead of the frames
    uint32_t written() const { return good_seq; }   // the last data frame in the file
    bool failed() const { return write_failed; }
    uint32_t size() const { return file_size; }
    bool md5_valid() const { return md5_ok; }
    std::string md5_hex();

private:
    enum State : uint8_t { HDR0, HDR1, LEN0, LEN1, TYPE, BODY, CRC0, CRC1, FTR0, FTR1 };
    enum Half : uint8_t { FREE, READY };

    void step(uint8_t c);
    void body(const uint8_t* p, size_t n);
    void end_frame(bool ok);
    void abandon();
    void hand(bool last);
    bool make_free(uint8_t h);
    bool write_ready(TickType_t wait);
    void write_half(uint8_t h);

    int fd = -1;
    SharedBuffer* gather = nullptr;
    size_t half = 0;                     // bytes per half of it

    State state = HDR0;
    uint8_t type = 0;
    uint16_t len = 0, pos = 0, crc = 0, rx_crc = 0;
    uint8_t seq_bytes[4];
    uint32_t seq = 0;
    bool data = false, keep = false;
    bool key = false;                    // a CTRL_SINGLE frame: its byte goes to keys
    uint8_t key_byte = 0;
    bool writing = false;                // the frame waited for, filling the shared buffer
    bool busy = false;                   // the frame waited for, with no half free for it
    uint16_t data_max = 0;
    uint32_t data_count = 0;

    // the halves: filled by take(), written by service() or, when that is behind, by take();
    // the writer holds the mutex
    volatile Half hstate[2] = {FREE, FREE};
    SemaphoreHandle_t writer = nullptr;
    StaticSemaphore_t writer_store;
    uint32_t hoff[2];                    // where in the file
    uint16_t hlen[2];
    uint32_t hseq[2];
    bool hlast[2];                       // the frame's last: once written, the frame is in
    uint8_t fill = 0, wr = 0;            // the half filling, the half to write next
    uint16_t fill_len = 0;
    uint32_t frame_off = 0;              // the frame's bytes handed over so far

    // written by take(), read by the main loop
    volatile uint32_t next_seq = 0;      // the data frame taken next; 0: none yet
    volatile uint32_t good_seq = 0;
    volatile bool resync_due = false;
    volatile bool write_failed = false;
    uint32_t file_size = 0;              // the good frames' bytes

    // the writer's alone
    long file_at = 0;                    // where fd stands
    MD5 md5;
    uint32_t md5_at = 0;                 // the file is in md5 up to here
    bool md5_ok = true;

    // the feeding task's alone
    uint32_t ask_seq = 0;                // the data frame to ask for; 0: none

    // other frames, whole: type, length (2), payload; take() appends, the main loop takes.
    // Room for the largest kept (a command line) with its head, and a few small ones besides.
    static const uint16_t RING = 160;
    uint8_t ring[RING];
    volatile uint16_t ring_head = 0, ring_tail = 0;
    uint16_t frame_at = 0;               // where the frame being kept begins

    // control bytes, never refused: a full ring keeps the newest in place of the last
    static const uint8_t KEYS = 16;
    uint8_t keys[KEYS];
    volatile uint8_t key_head = 0, key_tail = 0;
};

#endif
