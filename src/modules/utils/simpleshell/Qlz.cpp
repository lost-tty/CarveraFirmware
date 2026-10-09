// The level 3 decoder of QuickLZ 1.5.0 (GPL, Lasse Mikkel Reinhold), taking its packet from a
// file a token at a time: the token's first byte tells its length, the control word how many
// literals follow.
#include "Qlz.h"

#include <unistd.h>

namespace {

struct Source {
    int fd;
    uint32_t left;                       // of the packet, not read yet
    bool bad;

    void get(uint8_t* p, size_t n)
    {
        if (n > left) {
            bad = true;
            left = 0;
            return;
        }
        left -= n;
        while (n > 0) {
            int got = ::read(fd, p, n);
            if (got <= 0) {
                bad = true;
                return;
            }
            p += got;
            n -= got;
        }
    }

    uint8_t byte()
    {
        uint8_t c = 0;
        get(&c, 1);
        return c;
    }

    uint32_t le(size_t n)
    {
        uint8_t b[4] = {};
        get(b, n);
        return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24);
    }

    void skip(size_t n)
    {
        uint8_t b[4];
        get(b, n);
    }
};

// the last 10 bytes of a block are literals; a match keeps 4 bytes after it
const size_t TAIL = 10;
const size_t AFTER_MATCH = 4;

bool unpack(Source& in, uint8_t* out, size_t size)
{
    size_t pos = 0;
    uint32_t cword = 1;
    for (;;) {
        if (in.bad)
            return false;

        if (cword == 1)
            cword = in.le(4);

        if (cword & 1) {
            cword >>= 1;
            uint32_t fetch = in.byte(), offset, len;
            if ((fetch & 3) == 0) {
                offset = fetch >> 2;
                len = 3;
            } else if ((fetch & 2) == 0) {
                fetch |= in.byte() << 8;
                offset = fetch >> 2;
                len = 3;
            } else if ((fetch & 1) == 0) {
                fetch |= in.byte() << 8;
                offset = fetch >> 6;
                len = ((fetch >> 2) & 15) + 3;
            } else if ((fetch & 127) != 3) {
                fetch |= in.le(2) << 8;
                offset = (fetch >> 7) & 0x1ffff;
                len = ((fetch >> 2) & 0x1f) + 2;
            } else {
                fetch |= in.le(3) << 8;
                offset = fetch >> 15;
                len = ((fetch >> 7) & 255) + 3;
            }
            if (offset < 3 || offset > pos || pos + len + AFTER_MATCH > size)
                return false;

            uint8_t* d = out + pos;
            const uint8_t* s = d - offset;
            for (uint32_t i = 0; i < len; i++)
                d[i] = s[i];

            pos += len;
        } else if (pos + TAIL + 1 < size) {
            if (cword == 0)
                return false;

            size_t run = __builtin_ctz(cword);
            if (run > size - TAIL - 1 - pos)
                run = size - TAIL - 1 - pos;

            in.get(out + pos, run);
            cword >>= run;
            pos += run;
        } else {
            while (pos < size) {
                if (cword == 1) {
                    in.skip(4);
                    cword = 1u << 31;
                }
                out[pos++] = in.byte();
                cword >>= 1;
            }
            return !in.bad;
        }
    }
}

}

size_t qlz_unpack_block(int fd, uint32_t packed, uint8_t* out, size_t room)
{
    Source in{fd, packed, false};
    uint8_t flags = in.byte();
    size_t n = (flags & 2) ? 4 : 1;
    uint32_t claim = in.le(n);
    uint32_t size = in.le(n);
    size_t head = 1 + 2 * n;
    bool level3 = ((flags >> 2) & 3) == 3;
    if (in.bad || !level3 || claim < head || claim > packed || size == 0 || size > room)
        return 0;

    uint32_t spare = packed - claim;
    in.left = claim - head;
    if (flags & 1) {
        if (!unpack(in, out, size))
            return 0;
    } else {
        in.get(out, size);
        if (in.bad)
            return 0;
    }
    if (in.left + spare > 0)
        lseek(fd, in.left + spare, SEEK_CUR);

    return size;
}
