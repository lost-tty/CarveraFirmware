#pragma once

#include "ConfigTable.h"
#include <cstddef>

// SD/FatFS backing store for config.txt (single-MCU and host side of a two-MCU split).
// Motion-only builds without an SD card link ConfigTable without ConfigStore.
class ConfigStore {
public:
    static constexpr const char *DEFAULT_PATH = "/sd/config.txt";

    // Returns a ConfigSource backed by `path` on SD/FatFS.
    static ConfigSource source(const char *path = DEFAULT_PATH);

    // Restores <path>.bak left by an interrupted edit if <path> is missing.
    static void recover(const char *path = DEFAULT_PATH);

    // Sets setting's line to "setting value", keeping a trailing comment and dropping later
    // duplicates. A missing key is appended. Returns false on I/O failure.
    static bool rewrite(const char *path, const char *setting, const char *value);

    // Removes every line of setting from path. Returns false on I/O failure.
    static bool remove_key(const char *path, const char *setting);

    // Reads the raw value of `setting` directly from `path` (including unregistered keys).
    static bool get_raw(const char *path, const char *setting, char *buf, size_t bufsize);

    using LineFn = void (*)(const char *key, const char *value, void *user);
    static bool for_each_line(const char *path, LineFn fn, void *user);

    // Edits `path` and notifies the owning ConfigTable group.
    static bool set(const char *path, const char *name, const char *value);
    static bool unset(const char *path, const char *name);
};
