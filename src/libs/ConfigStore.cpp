#include "ConfigStore.h"
#include <cstring>
#include "ff.h"

namespace {

const char *fat_path(const char *path)
{
    return strncmp(path, "/sd/", 4) == 0 ? path + 3 : path;
}

// The file's bytes, 32 at a time: f_read takes the volume's mutex per call.
struct Reader {
    FIL_t f;
    char chunk[32];
    size_t have = 0, at = 0;
    bool done = false;

    bool open(const char *path)
    {
        done = false;
        have = at = 0;
        return f_open(&f, fat_path(path), FA_READ) == FR_OK;
    }
    int get()
    {
        if (at == have) {
            UINT n = 0;
            if (done || f_read(&f, chunk, sizeof(chunk), &n) != FR_OK || n == 0) {
                done = true;
                return -1;
            }
            have = n;
            at = 0;
        }
        return (unsigned char)chunk[at++];
    }
    void close()
    {
        f_close(&f);
    }
};

// Static, as the Main task's stack has no room for them. Reads and edit_file() never nest.
Reader in;
FIL_t out;
bool out_failed;
const size_t PATH_ROOM = 160;         // a path with its .tmp or .bak

// Like fgets: the line with its newline, or the first n - 1 bytes of a longer one.
bool gets_line(char *line, size_t n)
{
    size_t i = 0;
    int c = -1;
    while (i + 1 < n && (c = in.get()) >= 0) {
        line[i++] = (char)c;
        if (c == '\n')
            break;
    }
    line[i] = '\0';
    return i > 0;
}

void put(const char *s, size_t n)
{
    UINT w = 0;
    if (f_write(&out, s, n, &w) != FR_OK || w != n)
        out_failed = true;
}

void put(const char *s)
{
    put(s, strlen(s));
}

bool exists(const char *path)
{
    if (!in.open(path))
        return false;

    in.close();
    return true;
}

bool move(const char *from, const char *to)
{
    return f_rename(fat_path(from), fat_path(to)) == FR_OK;
}

void erase(const char *path)
{
    f_unlink(fat_path(path));
}

// path with suffix appended, in side; nullptr when it does not fit.
const char *beside(char *side, size_t room, const char *path, const char *suffix)
{
    if (strlen(path) + strlen(suffix) >= room)
        return nullptr;

    strcpy(side, path);
    strcat(side, suffix);
    return side;
}

// Rest of an over-long line: either copied to out or dropped.
void copy_rest()
{
    int c;
    while ((c = in.get()) >= 0) {
        char ch = (char)c;
        put(&ch, 1);
        if (c == '\n')
            return;
    }
}

void skip_rest()
{
    int c;
    while ((c = in.get()) >= 0 && c != '\n') { }
}

void put_line(const char *setting, const char *value, const char *tail)
{
    put(setting);
    put("\t", 1);
    put(value);
    put(tail);
}

struct ParsedLine {
    size_t key_begin, key_len;
    size_t val_begin, val_len;
    size_t comment_at; // index of '#', '\r', '\n', or '\0' at/after value
    bool has_kv() const { return key_len > 0 && val_len > 0; }
};

ParsedLine parse_line(const char *line)
{
    ParsedLine p{};
    p.key_begin = strspn(line, " \t");
    char c = line[p.key_begin];
    if (c == '\0' || c == '#' || c == '\r' || c == '\n')
        return p;
    size_t key_end = p.key_begin + strcspn(line + p.key_begin, " \t\r\n");
    p.key_len = key_end - p.key_begin;
    p.val_begin = key_end + strspn(line + key_end, " \t");
    size_t val_end = p.val_begin + strcspn(line + p.val_begin, " \t\r\n#");
    p.val_len = val_end - p.val_begin;
    p.comment_at = p.val_begin + strcspn(line + p.val_begin, "#\r\n");
    return p;
}

bool edit_file(const char *path, const char *setting, const char *value)
{
    // One buffer serves the .tmp/.bak path and the line buffer in turn.
    char buf[PATH_ROOM];
    if (beside(buf, sizeof(buf), path, ".tmp") == nullptr)
        return false;

    ConfigStore::recover(path);

    bool have_in = in.open(path);
    out_failed = false;
    if (f_open(&out, fat_path(buf), FA_WRITE | FA_CREATE_ALWAYS) != FR_OK) {
        if (have_in)
            in.close();

        return false;
    }

    bool found = false;
    size_t setting_len = strlen(setting);
    char *line = buf;
    const size_t line_size = 132;
    if (have_in) {
        while (gets_line(line, line_size)) {
            // An over-long line continues in the stream; its key is always in this part.
            size_t n = strlen(line);
            bool partial = n > 0 && line[n - 1] != '\n';

            ParsedLine p = parse_line(line);
            bool match = p.key_len == setting_len && line[p.key_begin + p.key_len] != '\0'
                && memcmp(line + p.key_begin, setting, setting_len) == 0;

            if (!match) {
                put(line);
                if (partial)
                    copy_rest();

                continue;
            }
            if (value == nullptr || found) {
                found = true;
                if (partial)
                    skip_rest();

                continue;
            }
            found = true;
            int c = line[p.comment_at];
            if (c == '#') {
                put_line(setting, value, "\t");
                put(line + p.comment_at);
                if (partial)
                    copy_rest();

            } else if (c == '\0' && partial) {
                // The old value runs past the buffer, and its comment may follow.
                while ((c = in.get()) >= 0 && c != '#' && c != '\n') { }
                if (c == '#') {
                    put_line(setting, value, "\t#");
                    copy_rest();
                } else {
                    put_line(setting, value, "\n");
                }
            } else {
                put_line(setting, value, "\n");
                if (partial)
                    skip_rest();
            }
        }
        in.close();
    }

    if (!found && value != nullptr) {
        put_line(setting, value, "\t# added\n");
    }
    if (f_close(&out) != FR_OK || out_failed) {
        erase(beside(buf, sizeof(buf), path, ".tmp"));
        return false;
    }

    // FAT cannot rename over an existing file, so the old one is moved aside first.
    erase(beside(buf, sizeof(buf), path, ".bak"));
    bool moved = move(path, buf);
    if (!move(beside(buf, sizeof(buf), path, ".tmp"), path)) {
        if (moved)
            move(beside(buf, sizeof(buf), path, ".bak"), path);

        erase(beside(buf, sizeof(buf), path, ".tmp"));
        return false;
    }
    erase(beside(buf, sizeof(buf), path, ".bak"));
    return true;
}

bool sd_read_group(const ConfigTable::Group *owner, void *out_struct, void *ctx)
{
    const char *path = ctx != nullptr ? static_cast<const char *>(ctx) : ConfigStore::DEFAULT_PATH;
    struct Ctx { const ConfigTable::Group *owner; void *out; } c{owner, out_struct};
    // A missing file is not an error.
    ConfigStore::for_each_line(path, [](const char *key, const char *val, void *u) {
        auto *p = static_cast<Ctx *>(u);
        ConfigTable::apply_kv(p->owner, p->out, key, val);
    }, &c);
    return true;
}

} // namespace

ConfigSource ConfigStore::source(const char *path)
{
    return ConfigSource{sd_read_group, const_cast<char *>(path)};
}

void ConfigStore::recover(const char *path)
{
    char side[PATH_ROOM];
    if (exists(path) || beside(side, sizeof(side), path, ".bak") == nullptr)
        return;

    move(side, path);
}

bool ConfigStore::rewrite(const char *path, const char *setting, const char *value)
{
    return edit_file(path, setting, value);
}

bool ConfigStore::remove_key(const char *path, const char *setting)
{
    return edit_file(path, setting, nullptr);
}

bool ConfigStore::for_each_line(const char *path, LineFn fn, void *user)
{
    if (!in.open(path))
        return false;

    char line[132];
    while (gets_line(line, sizeof(line))) {
        size_t n = strlen(line);
        if (n > 0 && line[n - 1] != '\n')
            skip_rest();

        ParsedLine p = parse_line(line);
        if (!p.has_kv())
            continue;
        line[p.key_begin + p.key_len] = '\0';
        line[p.val_begin + p.val_len] = '\0';
        fn(line + p.key_begin, line + p.val_begin, user);
    }
    in.close();
    return true;
}

bool ConfigStore::get_raw(const char *path, const char *setting, char *buf, size_t bufsize)
{
    struct Ctx {
        const char *setting;
        char *buf;
        size_t bufsize;
        bool found;
    } ctx{setting, buf, bufsize, false};

    for_each_line(path, [](const char *k, const char *v, void *u) {
        Ctx *c = static_cast<Ctx *>(u);
        if (strcmp(k, c->setting) == 0) {
            strncpy(c->buf, v, c->bufsize - 1);
            c->buf[c->bufsize - 1] = '\0';
            c->found = true;
        }
    }, &ctx);
    return ctx.found;
}

bool ConfigStore::set(const char *path, const char *name, const char *value)
{
    if (!rewrite(path, name, value)) return false;
    ConfigTable::set_source(source(path));
    ConfigTable::notify(name);
    return true;
}

bool ConfigStore::unset(const char *path, const char *name)
{
    if (!remove_key(path, name)) return false;
    ConfigTable::set_source(source(path));
    ConfigTable::notify(name);
    return true;
}
