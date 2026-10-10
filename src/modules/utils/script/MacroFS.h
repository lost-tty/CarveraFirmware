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
    // the file by name, in place
    static bool find(const char *name, const char *&data, size_t &size);
    // every .ngc file's name without the .ngc
    static void each(void (*fn)(const char *name, void *ctx), void *ctx);

private:
    static const MacroFS *instance;
    const char *blob, *blob_end;
};
