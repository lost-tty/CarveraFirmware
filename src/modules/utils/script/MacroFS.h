#pragma once

#include "FileSystemLike.h"

#define MACROFS_MOUNT "macros"

// The embedded machine scripts as read-only files under /macros, from the cpio archive
// build/macros.sh packs.
class MacroFS : public mbed::FileSystemLike {
public:
    MacroFS(const char *blob, const char *blob_end);
    mbed::FileHandle *open(const char *filename, int flags) override;
    mbed::DirHandle *opendir(const char *name) override;
    // the file by name (raw_size in size; compressed bytes at data[0..packed))
    static bool find(const char *name, const char *&data, size_t &size, size_t *packed = nullptr);
    // decompress up to length bytes starting at uncompressed offset
    static size_t read(const char *packed, size_t packed_size, size_t offset, char *out, size_t length);
    // every .ngc file's name without the .ngc
    static void each(void (*fn)(const char *name, void *ctx), void *ctx);

private:
    static const MacroFS *instance;
    const uint8_t *pairs() const;
    const char *entries_begin() const;
    const char *blob, *blob_end;
};
