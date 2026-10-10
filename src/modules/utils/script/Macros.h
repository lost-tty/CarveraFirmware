#pragma once

#include "Script.h"

#include <cstdint>

// The .ngc files a program can call: on the card under SCRIPTS_DIR, then embedded under /macros.
// The ones named after a code, m6 or g81.2, are indexed: the dispatcher asks about every G and M
// word. Any other is looked up when it is called.
class Macros : public script::Resolver {
public:
    static const unsigned MAX_CODES = 64;

    void load();
    void file_changed(const char *path);
    bool has(const char *sub) const;
    bool resolve(const char *sub, char *path, size_t room) const override;
    typedef void (*Visitor)(const char *name, void *ctx);
    void each(Visitor fn, void *ctx) const;   // every file's name, without .ngc
    unsigned count() const;

private:
    static const char *const DIRS[];
    static bool code_of(const char *sub, uint16_t &key);   // m6 -> a key; false for any other name
    static bool exists(const char *dir, const char *sub);
    static void scan(const char *dir, Visitor fn, void *ctx);
    static void index(const char *name, void *ctx);
    static void tally(const char *, void *ctx);
    int index_of(uint16_t key) const;
    void insert(uint16_t key);
    void erase(uint16_t key);

    uint16_t codes[MAX_CODES];   // sorted
    uint8_t n_codes = 0;
};
