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

// an entry of the compact binary archive build/macros.sh packs:
//   uint8 name_len, uint16_le size, char name[name_len+1] (NUL), char data[size]
struct Entry {
    const char *name;
    const char *data;
    size_t size;
};

// false at the end of the archive
bool next_entry(const char *&p, const char *end, Entry &e)
{
    if (end - p < 3)
        return false;

    const uint8_t *u = reinterpret_cast<const uint8_t *>(p);
    size_t nlen = u[0];
    size_t size = size_t(u[1]) | (size_t(u[2]) << 8);
    if (nlen == 0 || end - p < ptrdiff_t(3 + nlen + 1 + size))
        return false;

    e.name = p + 3;
    e.data = e.name + nlen + 1;
    e.size = size;
    p = e.data + size;
    return true;
}

class FlashFile : public mbed::FileHandle {
public:
    FlashFile(const char *start, size_t size) : start(start), size(size) {}

    ssize_t write(const void *, size_t) override { return -1; }

    int close() override
    {
        delete this;
        return 0;
    }

    ssize_t read(void *buffer, size_t length) override
    {
        size_t n = std::min(length, size - at);
        memcpy(buffer, start + at, n);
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

        at = to;
        return to;
    }

    int fsync() override { return 0; }

    off_t flen() override { return size; }

private:
    const char *start;
    size_t size;
    size_t at = 0;
};

class FlashDir : public mbed::DirHandle {
public:
    FlashDir(const char *blob, const char *blob_end) : blob(blob), blob_end(blob_end), at(blob) {}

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
        entry.d_fsize = f.size;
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

bool MacroFS::find(const char *name, const char *&data, size_t &size)
{
    if (instance == nullptr)
        return false;

    Entry f;
    for (const char *p = instance->blob; next_entry(p, instance->blob_end, f);) {
        if (strcasecmp(name, f.name) == 0) {
            data = f.data;
            size = f.size;
            return true;
        }
    }
    return false;
}

void MacroFS::each(void (*fn)(const char *name, void *ctx), void *ctx)
{
    if (instance == nullptr)
        return;

    Entry f;
    for (const char *p = instance->blob; next_entry(p, instance->blob_end, f);) {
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
    for (const char *p = blob; next_entry(p, blob_end, f);) {
        if (strcasecmp(filename, f.name) == 0)
            return new FlashFile(f.data, f.size);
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
    return new FlashDir(blob, blob_end);
}
