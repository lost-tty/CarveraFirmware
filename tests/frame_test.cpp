// Host unit test for Frame::Decoder resync/custom CRC and lock-free RingBuffer.
#include "Frame.h"
#include "RingBuffer.h"

#include <cstdio>
#include <cstring>

static int failures = 0;
#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        ++failures; \
    } \
} while (0)

static bool feed_buf(Frame::Decoder &dec, const uint8_t *p, size_t n)
{
    bool got = false;
    for (size_t i = 0; i < n; ++i) {
        if (dec.feed(p[i])) got = true;
    }
    return got;
}

static uint16_t xor_crc(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) crc = static_cast<uint16_t>((crc << 1) ^ data[i]);
    return crc;
}

int main()
{
    uint8_t buf[64];
    uint8_t wire[80];
    Frame::Decoder dec(buf, sizeof(buf));

    // 1. Happy path
    const char msg[] = "hello";
    size_t n = Frame::encode(Frame::INFO, msg, 5, wire);
    CHECK(feed_buf(dec, wire, n));
    CHECK(dec.type() == Frame::INFO && dec.length() == 5 && memcmp(dec.payload(), "hello", 5) == 0);

    // 2. Back-to-back header (86 68 86 68 <valid>) recovers immediately
    dec.reset();
    CHECK(!dec.feed(0x86));
    CHECK(!dec.feed(0x68));
    CHECK(feed_buf(dec, wire, n));
    CHECK(dec.type() == Frame::INFO && dec.length() == 5);

    // 3. Bad CRC whose second byte is 0x86 followed by rest of valid frame recovers
    dec.reset();
    uint8_t bad_crc[80];
    memcpy(bad_crc, wire, n);
    bad_crc[Frame::PAYLOAD_AT + 5] ^= 0xFF;
    bad_crc[Frame::PAYLOAD_AT + 6] = 0x86; // HDR0 of next frame lands on CRC1
    CHECK(!feed_buf(dec, bad_crc, Frame::PAYLOAD_AT + 7));
    CHECK(feed_buf(dec, wire + 1, n - 1));
    CHECK(dec.type() == Frame::INFO && dec.length() == 5);

    // 4. Bad FTR0 = 0x86 followed by rest of valid frame recovers
    dec.reset();
    uint8_t bad_ftr[80];
    memcpy(bad_ftr, wire, n);
    bad_ftr[Frame::PAYLOAD_AT + 7] = 0x86;
    CHECK(!feed_buf(dec, bad_ftr, Frame::PAYLOAD_AT + 8));
    CHECK(feed_buf(dec, wire + 1, n - 1));
    CHECK(dec.type() == Frame::INFO && dec.length() == 5);

    // 5. Custom CRC function
    Frame::Decoder cdec(buf, sizeof(buf), xor_crc);
    size_t cn = Frame::encode(0xC2, "ok", 2, wire, xor_crc);
    CHECK(feed_buf(cdec, wire, cn));
    CHECK(cdec.type() == 0xC2 && cdec.length() == 2 && memcmp(cdec.payload(), "ok", 2) == 0);

    // 6. RingBuffer SPSC wrap-around
    RingBuffer<uint8_t, 8> rb;
    CHECK(rb.size() == 0 && rb.capacity() == 7);
    for (int round = 0; round < 5; ++round) {
        for (uint8_t i = 0; i < 7; ++i) rb.push_back(static_cast<uint8_t>(round * 10 + i));
        CHECK(rb.size() == 7);
        for (uint8_t i = 0; i < 7; ++i) {
            uint8_t v = 0;
            rb.pop_front(v);
            CHECK(v == static_cast<uint8_t>(round * 10 + i));
        }
        CHECK(rb.size() == 0);
    }

    if (failures) return 1;
    printf("frame_test: all passed\n");
    return 0;
}
