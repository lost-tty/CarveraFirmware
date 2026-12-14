#include "MacroFS.h"

#include <cerrno>

#include "DirHandle.h"
#include "FileHandle.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>
#include <fcntl.h>

namespace {

// an entry of the BPE-compressed archive build/macros.sh packs:
//   header: uint8 n_pairs, uint8 pairs[n_pairs][2]
//   entry:  uint8 name_len, uint16_le raw_size, uint16_le packed_size,
//           char name[name_len+1] (NUL), uint8 data[packed_size]
struct Entry {
    const char *name;
    const char *data;
    size_t raw_size;
    size_t packed_size;
};

// false at the end of the archive
bool next_entry(const char *&p, const char *end, Entry &e)
{
    if (end - p < 5)
        return false;

    const uint8_t *u = reinterpret_cast<const uint8_t *>(p);
    size_t nlen = u[0];
    size_t raw_size = size_t(u[1]) | (size_t(u[2]) << 8);
    size_t packed_size = size_t(u[3]) | (size_t(u[4]) << 8);
    if (nlen == 0 || end - p < ptrdiff_t(5 + nlen + 1 + packed_size))
        return false;

    e.name = p + 5;
    e.data = e.name + nlen + 1;
    e.raw_size = raw_size;
    e.packed_size = packed_size;
    p = e.data + packed_size;
    return true;
}

struct BpeReader {
    const uint8_t *pairs;
    const uint8_t *begin;
    const uint8_t *src;
    const uint8_t *end;
    uint8_t stack[32];
    uint8_t sp = 0;

    BpeReader(const uint8_t *pairs, const char *data, size_t packed_size)
        : pairs(pairs),
          begin(reinterpret_cast<const uint8_t *>(data)),
          src(begin),
          end(begin + packed_size)
    {}

    void reset()
    {
        src = begin;
        sp = 0;
    }

    int next()
    {
        while (sp > 0 || src < end) {
            uint8_t c = sp > 0 ? stack[--sp] : *src++;
            if (c < 0x80)
                return c;
            const uint8_t *p = pairs + (c - 0x80) * 2;
            stack[sp++] = p[1];
            stack[sp++] = p[0];
        }
        return -1;
    }

    size_t read(char *out, size_t n)
    {
        size_t got = 0;
        while (got < n) {
            int c = next();
            if (c < 0)
                break;
            out[got++] = char(c);
        }
        return got;
    }

    size_t skip(size_t n)
    {
        size_t skipped = 0;
        while (skipped < n && next() >= 0)
            skipped++;
        return skipped;
    }
};

class FlashFile : public mbed::FileHandle {
public:
    FlashFile(const uint8_t *pairs, const char *start, size_t raw_size, size_t packed_size)
        : reader(pairs, start, packed_size), size(raw_size) {}

    ssize_t write(const void *, size_t) override { return -1; }

    int close() override
    {
        delete this;
        return 0;
    }

    ssize_t read(void *buffer, size_t length) override
    {
        size_t n = reader.read(static_cast<char *>(buffer), std::min(length, size - at));
        at += n;
        return n;
    }

    int isatty() override { return 0; }

    off_t lseek(off_t offset, int whence) override
    {
        off_t to;
        switch (whence) {
            case SEEK_SET: to = offset; break;
            case SEEK_CUR: to = off_t(at) + offset; break;
            case SEEK_END: to = off_t(size) + offset; break;
            default: return -1;
        }
        if (to < 0 || to > off_t(size))
            return -1;

        size_t target = size_t(to);
        if (target < at) {
            reader.reset();
            at = reader.skip(target);
        } else {
            at += reader.skip(target - at);
        }
        return off_t(at);
    }

    int fsync() override { return 0; }

    off_t flen() override { return size; }

private:
    BpeReader reader;
    size_t size;
    size_t at = 0;
};

class FlashDir : public mbed::DirHandle {
public:
    FlashDir(const char *entries, const char *blob_end) : blob(entries), blob_end(blob_end), at(entries) {}

    int closedir() override
    {
        delete this;
        return 0;
    }

    struct dirent *readdir() override
    {
        Entry f;
        if (!next_entry(at, blob_end, f))
            return nullptr;

        strncpy(entry.d_name, f.name, sizeof(entry.d_name) - 1);
        entry.d_name[sizeof(entry.d_name) - 1] = 0;
        entry.d_fsize = f.raw_size;
        entry.d_isdir = false;
        entry.d_date = entry.d_time = 0;
        return &entry;
    }

    void rewinddir() override { at = blob; }

private:
    const char *blob, *blob_end, *at;
    struct dirent entry;
};

}

const MacroFS *MacroFS::instance = nullptr;

MacroFS::MacroFS(const char *blob, const char *blob_end)
    : FileSystemLike(MACROFS_MOUNT), blob(blob), blob_end(blob_end)
{
    instance = this;
}

const uint8_t *MacroFS::pairs() const
{
    return reinterpret_cast<const uint8_t *>(blob + 1);
}

const char *MacroFS::entries_begin() const
{
    if (blob_end - blob < 1)
        return blob_end;
    size_t n = static_cast<uint8_t>(blob[0]);
    const char *p = blob + 1 + n * 2;
    return p <= blob_end ? p : blob_end;
}

bool MacroFS::find(const char *name, const char *&data, size_t &size, size_t *packed)
{
    if (instance == nullptr)
        return false;

    Entry f;
    for (const char *p = instance->entries_begin(); next_entry(p, instance->blob_end, f);) {
        if (strcasecmp(name, f.name) == 0) {
            data = f.data;
            size = f.raw_size;
            if (packed != nullptr)
                *packed = f.packed_size;
            return true;
        }
    }
    return false;
}

size_t MacroFS::read(const char *packed, size_t packed_size, size_t offset, char *out, size_t length)
{
    if (instance == nullptr)
        return 0;

    BpeReader r(instance->pairs(), packed, packed_size);
    if (r.skip(offset) != offset)
        return 0;
    return r.read(out, length);
}

void MacroFS::each(void (*fn)(const char *name, void *ctx), void *ctx)
{
    if (instance == nullptr)
        return;

    Entry f;
    for (const char *p = instance->entries_begin(); next_entry(p, instance->blob_end, f);) {
        size_t n = strlen(f.name);
        if (n <= 4 || strcmp(f.name + n - 4, ".ngc") != 0)
            continue;

        char name[64];
        if (n - 4 >= sizeof(name))
            continue;

        memcpy(name, f.name, n - 4);
        name[n - 4] = '\0';
        fn(name, ctx);
    }
}

mbed::FileHandle *MacroFS::open(const char *filename, int flags)
{
    if (flags & (O_WRONLY | O_RDWR)) {
        errno = EROFS;
        return nullptr;
    }

    Entry f;
    for (const char *p = entries_begin(); next_entry(p, blob_end, f);) {
        if (strcasecmp(filename, f.name) == 0)
            return new FlashFile(pairs(), f.data, f.raw_size, f.packed_size);
    }
    errno = ENOENT;
    return nullptr;
}

mbed::DirHandle *MacroFS::opendir(const char *name)
{
    if (name != nullptr && name[0] != '\0' && strcmp(name, "/") != 0) {
        errno = ENOENT;
        return nullptr;
    }
    return new FlashDir(entries_begin(), blob_end);
}
