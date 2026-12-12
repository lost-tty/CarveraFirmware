#ifndef WEBFILE_H
#define WEBFILE_H

#include "libs/StreamOutput.h"
#include "libs/SharedBuffer.h"

#include <cstddef>
#include <cstdint>
#include <cstring>

// A static asset in flash going out as an HTTP body.
class MemSource : public TxSource {
public:
    void start(const uint8_t* data, size_t size) { ptr = data; len = size; }
    size_t size() const override { return len; }
    void read(size_t at, uint8_t* p, size_t n) override
    {
        if (at >= len) {
            memset(p, 0, n);
            return;
        }
        size_t take = (len - at) < n ? (len - at) : n;
        memcpy(p, ptr + at, take);
        if (take < n)
            memset(p + take, 0, n - take);
    }

private:
    const uint8_t* ptr = nullptr;
    size_t len = 0;
};

// A file going out as an HTTP body: read below stdio into the driver's pieces as they go.
class FdSource : public TxSource {
public:
    void start(int fd, size_t size, size_t base = 0);
    bool failed() const { return read_failed; }

    size_t size() const override { return len; }
    void read(size_t at, uint8_t* p, size_t n) override;

private:
    int fd = -1;
    size_t len = 0;
    size_t base = 0;
    long file_at = -1;                   // where fd stands, -1: unknown
    volatile bool read_failed = false;
};

// An HTTP body coming in as a file, taken in the wifi task. A receive's bytes gather in the
// shared transfer buffer while it is free and go to the card after the receive; with the
// buffer held elsewhere each piece is written as it comes.
class WebUpload : public RxSink {
public:
    void start(int fd, uint32_t expect, SharedBuffer* gather);
    void take(const uint8_t* p, size_t n) override;
    void settle() override;

    // the main loop's side
    bool done() const { return received >= expect && !holding && !write_failed; }
    bool failed() const { return write_failed; }
    int error() const { return err; }    // the first failed write's errno
    uint32_t got() const { return received; }

private:
    void flush();
    void write(const uint8_t* p, size_t n);

    int fd = -1;
    uint32_t expect = 0;
    SharedBuffer* gather = nullptr;
    volatile bool holding = false;       // the shared buffer, for this receive
    size_t gathered = 0;
    volatile uint32_t received = 0;
    volatile bool write_failed = false;
    int err = 0;
};

#endif
