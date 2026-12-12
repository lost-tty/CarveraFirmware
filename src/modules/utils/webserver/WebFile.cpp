#include "WebFile.h"
#include "libs/MainWake.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <unistd.h>

void FdSource::start(int fd, size_t size, size_t base)
{
    this->fd = fd;
    len = size;
    this->base = base;
    file_at = -1;
    read_failed = false;
}

void FdSource::read(size_t at, uint8_t* p, size_t n)
{
    long want = (long)(base + at);
    if (file_at != want)
        file_at = ::lseek(fd, want, SEEK_SET) == want ? want : -1;

    int got = file_at < 0 ? 0 : ::read(fd, p, n);
    if (got < 0)
        got = 0;

    if ((size_t)got < n) {
        memset(p + got, 0, n - got);
        read_failed = true;
        file_at = -1;
        return;
    }
    file_at += got;
}

void WebUpload::start(int fd, uint32_t expect, SharedBuffer* gather)
{
    this->fd = fd;
    this->expect = expect;
    this->gather = gather;
    holding = false;
    gathered = 0;
    received = 0;
    write_failed = false;
    err = 0;
}

void WebUpload::take(const uint8_t* p, size_t n)
{
    n = std::min<size_t>(n, expect - received);
    if (n == 0)
        return;

    if (!holding && gathered == 0)
        holding = gather->take(this);

    if (holding && gathered + n <= gather->size) {
        memcpy(gather->data + gathered, p, n);
        gathered += n;
    } else {
        flush();
        write(p, n);
    }
    received = received + n;
}

void WebUpload::settle()
{
    flush();
    if (holding) {
        gather->give(this);
        holding = false;
    }
    wake_main();
}

void WebUpload::flush()
{
    if (gathered == 0)
        return;

    write(gather->data, gathered);
    gathered = 0;
}

void WebUpload::write(const uint8_t* p, size_t n)
{
    if (write_failed)
        return;

    errno = 0;
    if (::write(fd, p, n) != (ssize_t)n) {
        err = errno != 0 ? errno : EIO;
        write_failed = true;
    }
}
