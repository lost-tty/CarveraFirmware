#include "Macros.h"

#include "MacroFS.h"
#include "ScriptsPublicAccess.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

const char *const Macros::DIRS[] = {SCRIPTS_DIR, "/" MACROFS_MOUNT "/", nullptr};

static bool on_card(const char *dir)
{
    return strncmp(dir, "/sd/", 4) == 0;
}

// m6, g81, m496.3: the letter, the number and the subcode in 16 bits
bool Macros::code_of(const char *sub, uint16_t &key)
{
    char letter = tolower((unsigned char)sub[0]);
    if ((letter != 'm' && letter != 'g') || !isdigit((unsigned char)sub[1]))
        return false;

    char *p;
    unsigned long number = strtoul(sub + 1, &p, 10);
    unsigned long subcode = 0;
    if (*p == '.') {
        if (!isdigit((unsigned char)p[1]))
            return false;

        subcode = strtoul(p + 1, &p, 10);
    }
    if (*p != '\0' || number > 2047 || subcode > 15)
        return false;

    key = uint16_t((letter == 'g') << 15 | number << 4 | subcode);
    return true;
}

int Macros::index_of(uint16_t key) const
{
    unsigned lo = 0, hi = n_codes;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        if (codes[mid] == key)
            return mid;

        if (codes[mid] < key) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    return -1;
}

void Macros::insert(uint16_t key)
{
    if (index_of(key) >= 0 || n_codes == MAX_CODES)
        return;

    unsigned i = n_codes++;
    while (i > 0 && codes[i - 1] > key) {
        codes[i] = codes[i - 1];
        i--;
    }
    codes[i] = key;
}

void Macros::erase(uint16_t key)
{
    int i = index_of(key);
    if (i < 0)
        return;

    for (unsigned j = i + 1; j < n_codes; j++)
        codes[j - 1] = codes[j];
    n_codes--;
}

bool Macros::exists(const char *dir, const char *sub)
{
    char path[script::Source::MAX_PATH];
    if (snprintf(path, sizeof(path), "%s%s.ngc", dir, sub) >= (int)sizeof(path))
        return false;

    if (!on_card(dir)) {
        const char *data;
        size_t size;
        return MacroFS::find(path + strlen(dir), data, size);
    }
    FILINFO info;
    return f_stat(path + 3, &info) == FR_OK && !(info.fattrib & AM_DIR);
}

// the .ngc files' names, without .ngc
void Macros::scan(const char *dir, Visitor fn, void *ctx)
{
    if (!on_card(dir)) {
        MacroFS::each(fn, ctx);
        return;
    }
    DIR_t d;
    if (f_opendir(&d, dir + 3) != FR_OK)
        return;

    FILINFO info;
    while (f_readdir(&d, &info) == FR_OK && info.fname[0] != '\0') {
        size_t n = strlen(info.fname);
        if (n > 4 && strcasecmp(info.fname + n - 4, ".ngc") == 0) {
            info.fname[n - 4] = '\0';
            fn(info.fname, ctx);
        }
    }
    f_closedir(&d);
}

void Macros::index(const char *name, void *ctx)
{
    uint16_t key;
    if (code_of(name, key))
        static_cast<Macros *>(ctx)->insert(key);
}

void Macros::tally(const char *, void *ctx)
{
    (*static_cast<unsigned *>(ctx))++;
}

void Macros::load()
{
    n_codes = 0;
    for (const char *const *dir = DIRS; *dir != nullptr; dir++)
        scan(*dir, index, this);
}

void Macros::each(Visitor fn, void *ctx) const
{
    for (const char *const *dir = DIRS; *dir != nullptr; dir++)
        scan(*dir, fn, ctx);
}

unsigned Macros::count() const
{
    unsigned n = 0;
    each(tally, &n);
    return n;
}

void Macros::file_changed(const char *path)
{
    for (const char *const *dir = DIRS; *dir != nullptr; dir++) {
        size_t n = strlen(*dir);
        if (strncmp(path, *dir, n) != 0)
            continue;

        char name[script::MAX_LABEL + 8];
        size_t len = strlen(path + n);
        if (len <= 4 || len >= sizeof(name) || strcasecmp(path + n + len - 4, ".ngc") != 0)
            return;

        memcpy(name, path + n, len - 4);
        name[len - 4] = '\0';
        uint16_t key;
        if (!code_of(name, key))
            return;

        bool anywhere = false;
        for (const char *const *d = DIRS; *d != nullptr && !anywhere; d++)
            anywhere = exists(*d, name);
        if (anywhere) {
            insert(key);
        } else {
            erase(key);
        }
        return;
    }
}

bool Macros::has(const char *sub) const
{
    uint16_t key;
    if (code_of(sub, key))
        return index_of(key) >= 0;

    for (const char *const *dir = DIRS; *dir != nullptr; dir++) {
        if (exists(*dir, sub))
            return true;
    }
    return false;
}

bool Macros::resolve(const char *sub, char *path, size_t room) const
{
    for (const char *const *dir = DIRS; *dir != nullptr; dir++) {
        if (!exists(*dir, sub))
            continue;

        return snprintf(path, room, "%s%s.ngc", *dir, sub) < (int)room;
    }
    return false;
}
