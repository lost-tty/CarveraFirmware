#include "ConfigTable.h"
#include "PinSpec.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <cmath>

// A copy of remove_non_number() from utils.cpp, so ConfigTable builds alone in host tests.
static std::string strip_non_number(const char *text)
{
    static const char *mask = "0123456789-.abcdefpxABCDEFPX";
    std::string s(text);
    size_t found = s.find_first_not_of(mask);
    while (found != std::string::npos) {
        s.erase(found, 1);
        found = s.find_first_not_of(mask);
    }
    return s;
}

static int sessions;                         // Depth of nested build() calls.
static ConfigSource active_source;           // The source build()/set_source() was last given.
alignas(8) static char room[ConfigTable::MAX_BLOCK];   // The struct of `built`.
static const ConfigTable::Group *built;      // The owner group in room, or nullptr.

#define FOR_EACH_GROUP(g) \
    for (const ConfigTable::Group *const *m_ = config_groups; *m_ != nullptr; m_++) \
        for (const ConfigTable::Group *g = *m_; g->prefix != nullptr; g++)

static bool joins_flat(const char *prefix)
{
    size_t n = strlen(prefix);
    return n > 0 && prefix[n - 1] == '_';
}

// The group's key for name, or nullptr. A root group (empty prefix) matches the whole name.
static const ConfigTable::Key *key_in(const ConfigTable::Group *g, const char *name, size_t *plen)
{
    *plen = strlen(g->prefix);
    const char *rest;
    if (*plen == 0) {
        rest = name;
    } else if (joins_flat(g->prefix)) {
        if (strncmp(name, g->prefix, *plen) != 0)
            return nullptr;

        rest = name + *plen;
    } else {
        if (strncmp(name, g->prefix, *plen) != 0 || name[*plen] != '.')
            return nullptr;

        rest = name + *plen + 1;
    }
    for (uint8_t i = 0; i < g->n; i++) {
        if (strcmp(g->keys[i].name, rest) == 0)
            return &g->keys[i];
    }
    return nullptr;
}

bool ConfigTable::find(const char *name, const Group **out_group, const Key **out_key)
{
    const Group *best_group = nullptr;
    const Key *best_key = nullptr;
    size_t best_prefix_len = 0;

    FOR_EACH_GROUP(g) {
        size_t plen;
        const Key *k = key_in(g, name, &plen);
        // The longest matching prefix wins, so a switch key is never taken for a root key.
        if (k != nullptr && plen >= best_prefix_len) {
            best_group = g;
            best_key = k;
            best_prefix_len = plen;
        }
    }

    if (best_key == nullptr) return false;
    *out_group = best_group;
    *out_key = best_key;
    return true;
}

// Parses "M801", "G28" or "". A subcode such as G28.1 is ignored.
static uint16_t parse_gcode(const char *text)
{
    text += strspn(text, " \t");
    char letter = *text;
    if (letter != 'M' && letter != 'G' && letter != 'm' && letter != 'g') {
        return ConfigTable::GCODE_NONE;
    }
    char *end;
    long n = strtol(text + 1, &end, 10);
    if (end == text + 1 || n < 0 || n >= ConfigTable::GCODE_G) return ConfigTable::GCODE_NONE;
    return (letter == 'G' || letter == 'g') ? (n | ConfigTable::GCODE_G) : n;
}

static void parse_field(char *field, const ConfigTable::Key *key, const char *text)
{
    switch (key->type) {
        case ConfigTable::FLOAT: {
            std::string s = strip_non_number(text);
            char *endptr = nullptr;
            float v = strtof(s.c_str(), &endptr);
            if (endptr > s.c_str()) memcpy(field, &v, sizeof(v));
            break;
        }
        case ConfigTable::INT: {
            std::string s = strip_non_number(text);
            char *endptr = nullptr;
            long v = strtol(s.c_str(), &endptr, 10);
            if (endptr > s.c_str()) { int32_t iv = (int32_t)v; memcpy(field, &iv, sizeof(iv)); }
            break;
        }
        case ConfigTable::BOOL: {
            bool v = strpbrk(text, "ty1") != nullptr;
            memcpy(field, &v, sizeof(v));
            break;
        }
        case ConfigTable::STR:
            strncpy(field, text, key->size - 1);
            field[key->size - 1] = '\0';
            break;
        case ConfigTable::PIN: {
            uint16_t s = PinSpec::parse(text);
            memcpy(field, &s, sizeof(s));
            break;
        }
        case ConfigTable::ENUM: {
            uint8_t v = ConfigTable::ENUM_INVALID;
            for (uint8_t i = 0; key->names[i] != nullptr; i++) {
                if (strcmp(key->names[i], text) == 0) { v = i; break; }
            }
            *(uint8_t *)field = v;
            break;
        }
        case ConfigTable::GCODE: {
            uint16_t v = parse_gcode(text);
            memcpy(field, &v, sizeof(v));
            break;
        }
        case ConfigTable::FLOATS: {
            // Missing values of "x,y,z" are NAN, so "" leaves the whole list unset.
            const char *p = text;
            for (uint8_t i = 0; i < key->size; i++) {
                float v = NAN;
                char *end;
                if (*p) {
                    v = strtof(p, &end);
                    if (end == p) v = NAN;
                    p = end + strspn(end, ", \t");
                }
                memcpy(field + i * sizeof(float), &v, sizeof(v));
            }
            break;
        }
    }
}

static void format_field(const char *field, const ConfigTable::Key *key, char *buf, size_t bufsize)
{
    switch (key->type) {
        case ConfigTable::FLOAT: {
            float v; memcpy(&v, field, sizeof(v));
            snprintf(buf, bufsize, "%g", v);
            break;
        }
        case ConfigTable::INT: {
            int32_t v; memcpy(&v, field, sizeof(v));
            snprintf(buf, bufsize, "%ld", (long)v);
            break;
        }
        case ConfigTable::BOOL: {
            bool v; memcpy(&v, field, sizeof(v));
            snprintf(buf, bufsize, "%s", v ? "true" : "false");
            break;
        }
        case ConfigTable::STR:
            snprintf(buf, bufsize, "%s", field);
            break;
        case ConfigTable::PIN: {
            uint16_t s; memcpy(&s, field, sizeof(s));
            PinSpec::format(s, buf, bufsize);
            break;
        }
        case ConfigTable::ENUM: {
            uint8_t v = *(const uint8_t *)field;
            snprintf(buf, bufsize, "%s", v == ConfigTable::ENUM_INVALID ? "?" : key->names[v]);
            break;
        }
        case ConfigTable::GCODE: {
            uint16_t v; memcpy(&v, field, sizeof(v));
            if (v == ConfigTable::GCODE_NONE) {
                snprintf(buf, bufsize, "%s", "");
            } else {
                snprintf(buf, bufsize, "%c%u", (v & ConfigTable::GCODE_G) ? 'G' : 'M',
                         (unsigned)(v & ~ConfigTable::GCODE_G));
            }
            break;
        }
        case ConfigTable::FLOATS: {
            size_t n = 0;
            buf[0] = '\0';
            for (uint8_t i = 0; i < key->size; i++) {
                float v; memcpy(&v, field + i * sizeof(float), sizeof(v));
                if (std::isnan(v)) break;
                n += snprintf(buf + n, n < bufsize ? bufsize - n : 0, "%s%g", i ? "," : "", v);
            }
            break;
        }
    }
}

void ConfigTable::set_field(void *base, const Key *key, const char *text)
{
    parse_field((char *)base + key->off, key, text);
}

static void store_value(char *field, const ConfigTable::Key *key, ConfigTable::Value v)
{
    switch (key->type) {
        case ConfigTable::FLOAT: memcpy(field, &v.f, sizeof(v.f)); break;
        case ConfigTable::INT:   memcpy(field, &v.i, sizeof(v.i)); break;
        case ConfigTable::BOOL: {
            bool b = v.i != 0;
            memcpy(field, &b, sizeof(b));
            break;
        }
        default: parse_field(field, key, v.s); break;
    }
}

void ConfigTable::set_value(void *base, const Key *key, Value v)
{
    store_value((char *)base + key->off, key, v);
}




// A group with size 0 shares the struct of the last sized group before it.
const ConfigTable::Group *ConfigTable::owner_of(const Group *group)
{
    const Group *cur = nullptr;
    FOR_EACH_GROUP(g) {
        if (g->size != 0)
            cur = g;

        if (g == group)
            return cur;
    }
    return nullptr;
}

// An instance override takes precedence over the key table's default.
static ConfigTable::Value default_value(const ConfigTable::Group *group,
    const ConfigTable::Key *key)
{
    ConfigTable::Value v = key->dflt;
    for (uint8_t i = 0; i < group->n_ov; i++) {
        if (group->ov[i].off == key->off) v = group->ov[i].v;
    }
    return v;
}

// The group is the owner itself or one of the size-0 groups after it in its table.
static bool shares(const ConfigTable::Group *owner, const ConfigTable::Group *group)
{
    for (const ConfigTable::Group *g = owner; g->prefix != nullptr; g++) {
        if (g != owner && g->size != 0)
            return false;

        if (g == group)
            return true;
    }
    return false;
}

bool ConfigTable::fill(const Group *owner, void *out, ConfigSource src)
{
    if (owner == nullptr || owner->size > MAX_BLOCK)
        return false;

    memset(out, 0, owner->size);
    for (const Group *g = owner; g->prefix != nullptr && (g == owner || g->size == 0); g++) {
        for (uint8_t i = 0; i < g->n; i++) {
            set_value(out, &g->keys[i], default_value(g, &g->keys[i]));
        }
    }
    if (src.read_group == nullptr)
        return true;

    return src.read_group(owner, out, src.ctx);
}

bool ConfigTable::in_block(const Group *group)
{
    const Group *owner = owner_of(group);
    if (owner == nullptr)
        return false;

    // Between sessions the source may change under the block, so only a session reuses it.
    if (built == owner && sessions > 0)
        return true;

    built = nullptr;
    if (!fill(owner, room, active_source))
        return false;

    built = owner;
    return true;
}

bool ConfigTable::read(const Group *group, void *out, size_t size)
{
    const Group *owner = owner_of(group);
    if (owner == nullptr || size != owner->size || !in_block(group))
        return false;

    memcpy(out, room, size);
    return true;
}

const void *ConfigTable::block(const Group *group)
{
    if (sessions == 0 || !in_block(group))
        return nullptr;

    return room;
}

void ConfigTable::set_source(ConfigSource src)
{
    active_source = src;
    built = nullptr;
}

bool ConfigTable::build(ConfigSource src)
{
    active_source = src;
    built = nullptr;
    sessions++;
    return true;
}

void ConfigTable::release()
{
    if (sessions == 0 || --sessions > 0)
        return;

    built = nullptr;
}

bool ConfigTable::apply(const Group *group, ConfigSource src)
{
    const Group *owner = owner_of(group);
    if (owner == nullptr)
        return false;

    built = nullptr;
    if (!fill(owner, room, src))
        return false;

    built = owner;
    if (group->changed != nullptr)
        group->changed(group, room);
    return true;
}

void ConfigTable::notify(const char *name)
{
    const Group *g; const Key *k;
    if (!find(name, &g, &k) || g->changed == nullptr) return;
    apply(g, active_source);
}

void ConfigTable::format_default(const Group *group, const Key *key, char *buf, size_t bufsize)
{
    Value v = default_value(group, key);
    alignas(float) char field[MAX_FIELD];
    store_value(field, key, v);
    format_field(field, key, buf, bufsize);
}

bool ConfigTable::get(const char *name, char *buf, size_t bufsize)
{
    const Group *g; const Key *k;
    if (!find(name, &g, &k) || !in_block(g))
        return false;

    format_field(room + k->off, k, buf, bufsize);
    return true;
}

void ConfigTable::format(const Group *group, const Key *key, char *buf, size_t bufsize)
{
    if (!in_block(group)) {
        buf[0] = '\0';
        return;
    }
    format_field(room + key->off, key, buf, bufsize);
}

void ConfigTable::apply_kv(const Group *owner, void *out, const char *key, const char *value)
{
    // Only a key of the owner's groups can be meant, and other lines (among them
    // MakeraStudio's settings) are not looked up at all. A hit is confirmed by find(), whose
    // longest-prefix rule may give the key to another group.
    bool hit = false;
    for (const Group *g = owner; g->prefix != nullptr && (g == owner || g->size == 0); g++) {
        size_t plen;
        if (key_in(g, key, &plen) != nullptr) {
            hit = true;
            break;
        }
    }
    if (!hit)
        return;

    const Group *g; const Key *k;
    if (find(key, &g, &k) && shares(owner, g))
        set_field(out, k, value);
}

void ConfigTable::for_each(EachFn fn, void *user, const char *prefix)
{
    char name[132];
    size_t plen = strlen(prefix);
    FOR_EACH_GROUP(g) {
        for (uint8_t i = 0; i < g->n; i++) {
            if (g->prefix[0] == '\0' || joins_flat(g->prefix)) {
                snprintf(name, sizeof(name), "%s%s", g->prefix, g->keys[i].name);
            } else {
                snprintf(name, sizeof(name), "%s.%s", g->prefix, g->keys[i].name);
            }
            if (strncmp(name, prefix, plen) != 0) continue;
            fn(name, g, &g->keys[i], user);
        }
    }
}
