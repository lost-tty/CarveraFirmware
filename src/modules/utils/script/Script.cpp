#include "Script.h"

#include "MacroFS.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>

namespace script {

using gcode::skip_space;

// the card's files are "/sd/..." to the firmware, "/..." to FatFs; the embedded ones "/macros/..."
static const char *fat_path(const char *path)
{
    return strncmp(path, "/sd/", 4) == 0 ? path + 3 : path;
}

static const char *blob_name(const char *path)
{
    static const char PREFIX[] = "/" MACROFS_MOUNT "/";
    return strncmp(path, PREFIX, sizeof(PREFIX) - 1) == 0 ? path + sizeof(PREFIX) - 1 : nullptr;
}

void Source::clear()
{
    for (unsigned i = 0; i < MAX_SEGMENTS; i++) {
        if (segments[i].used)
            remove(i);
    }
    pinned = 0;
}

bool Source::room() const
{
    for (unsigned i = 0; i < MAX_SEGMENTS; i++) {
        if (!segments[i].used)
            return true;
    }
    return false;
}

static bool stat_source(const char *path, const char *&data, size_t &size, size_t *packed = nullptr)
{
    if (strlen(path) >= Source::MAX_PATH)
        return false;

    const char *name = blob_name(path);
    if (name != nullptr)
        return MacroFS::find(name, data, size, packed);

    FILINFO info;
    if (f_stat(fat_path(path), &info) != FR_OK || (info.fattrib & AM_DIR))
        return false;

    data = nullptr;
    size = info.fsize;
    if (packed != nullptr)
        *packed = 0;
    return true;
}

bool Source::exists(const char *path)
{
    const char *data;
    size_t size;
    return stat_source(path, data, size);
}

int Source::add(const char *path)
{
    int slot = -1;
    for (unsigned i = 0; i < MAX_SEGMENTS && slot < 0; i++) {
        if (!segments[i].used)
            slot = i;
    }
    if (slot < 0)
        return -1;

    Segment &s = segments[slot];
    size_t size, packed;
    if (!stat_source(path, s.data, size, &packed))
        return -1;
    s.base = this->size();
    s.size = size;
    if (s.data != nullptr)
        s.packed = packed;
    strcpy(s.path, path);
    s.used = true;
    s.open = false;
    s.job = false;
    touch(slot);
    return slot;
}

bool Source::add_job(const char *path)
{
    remove_job();
    int i = add(path);
    if (i < 0)
        return false;

    segments[i].job = true;
    return true;
}

void Source::remove_job()
{
    int i = job();
    if (i >= 0)
        remove(i);
}

void Source::remove(int i)
{
    close(i);
    segments[i].used = false;
    segments[i].job = false;
    pinned &= ~uint16_t(1u << i);
}

int Source::job() const
{
    for (unsigned i = 0; i < MAX_SEGMENTS; i++) {
        if (segments[i].used && segments[i].job)
            return i;
    }
    return -1;
}

int Source::evictable() const
{
    int oldest = -1;
    for (unsigned i = 0; i < MAX_SEGMENTS; i++) {
        const Segment &s = segments[i];
        if (!s.used || s.job || (pinned & (1u << i)))
            continue;

        if (oldest < 0 || s.stamp < segments[oldest].stamp)
            oldest = i;
    }
    return oldest;
}

unsigned Source::size() const
{
    unsigned end = 0;
    for (unsigned i = 0; i < MAX_SEGMENTS; i++) {
        if (segments[i].used && segments[i].base + segments[i].size > end)
            end = segments[i].base + segments[i].size;
    }
    return end;
}

const char *Source::basename(unsigned segment) const
{
    const char *slash = strrchr(segments[segment].path, '/');
    return slash != nullptr ? slash + 1 : segments[segment].path;
}

std::string Source::located(const std::string &err, unsigned offset) const
{
    unsigned n = 0;
    int segment = segment_of(offset);
    if (segment < 0 || sscanf(err.c_str(), "line %u:", &n) != 1)
        return err;

    char buf[16];
    snprintf(buf, sizeof(buf), ":%u:", n);
    return std::string(basename(segment)) + buf + err.substr(err.find(':') + 1);
}

void Source::close(int i)
{
    Segment &s = segments[i];
    if (s.open && s.data == nullptr)
        f_close(&s.fil);

    s.open = false;
    if (window_segment == i)
        window_segment = -1;
}

int Source::segment_of(unsigned offset) const
{
    for (unsigned i = 0; i < MAX_SEGMENTS; i++) {
        const Segment &s = segments[i];
        if (s.used && offset >= s.base && offset < s.base + s.size)
            return i;
    }
    return -1;
}

bool Source::open(int i)
{
    Segment &s = segments[i];
    if (s.open)
        return true;

    if (s.data == nullptr && f_open(&s.fil, fat_path(s.path), FA_READ) != FR_OK)
        return false;

    s.open = true;
    return true;
}

const char *Source::chunk(unsigned offset, unsigned &length, unsigned need)
{
    int i = segment_of(offset);
    if (i < 0)
        return nullptr;

    Segment &s = segments[i];
    unsigned end = s.base + s.size;
    touch(i);
    bool inside = window_segment == i && offset >= window_at && offset < window_at + window_len
                  && (offset + need <= window_at + window_len || window_at + window_len >= end);
    if (!inside) {
        unsigned want = end - offset < sizeof(window) ? end - offset : sizeof(window);
        UINT got = 0;
        if (s.data != nullptr) {
            got = MacroFS::read(s.data, s.packed, offset - s.base, window, want);
            if (got == 0) {
                window_segment = -1;
                return nullptr;
            }
        } else {
            if (!open(i))
                return nullptr;

            if (f_tell(&s.fil) != offset - s.base && f_lseek(&s.fil, offset - s.base) != FR_OK)
                return nullptr;

            if (f_read(&s.fil, window, want, &got) != FR_OK || got == 0) {
                window_segment = -1;
                return nullptr;
            }
        }
        window_segment = i;
        window_at = offset;
        window_len = got;
    }
    unsigned stop = window_at + window_len < end ? window_at + window_len : end;
    length = stop - offset;
    return window + (offset - window_at);
}

bool Source::read(unsigned offset, char *out, size_t length)
{
    unsigned avail;
    const char *p = chunk(offset, avail, length);
    if (p == nullptr || avail < length)
        return false;

    memcpy(out, p, length);
    return true;
}

// Copies the line at offset into out, ended by a '\0'. If the line is longer than out can hold,
// len is set to room and next is left as it was.
bool Source::line_at(unsigned offset, char *out, size_t room, size_t &len, unsigned &next)
{
    unsigned at = offset;
    for (len = 0;;) {
        unsigned avail;
        const char *p = chunk(at, avail);
        if (p == nullptr)
            break; // the last line of the source has no newline

        const char *e = (const char *)memchr(p, '\n', avail);
        unsigned n = e ? unsigned(e - p) : avail;
        if (len + n >= room) {
            out[room - 1] = '\0';
            len = room;
            return true;
        }
        memcpy(out + len, p, n);
        len += n;
        at += n + (e != nullptr);
        // a segment end also ends the line
        if (e != nullptr || segment_of(at) != segment_of(offset))
            break;
    }
    out[len] = '\0';
    next = at;
    return at > offset;
}

unsigned Source::next(unsigned offset)
{
    for (unsigned at = offset;;) {
        unsigned avail;
        const char *p = chunk(at, avail);
        if (p == nullptr)
            return at > offset ? at : size();

        const char *e = (const char *)memchr(p, '\n', avail);
        at += e ? unsigned(e - p) + 1 : avail;
        if (e != nullptr || segment_of(at) != segment_of(offset))
            return at;
    }
}

unsigned Source::line_of(unsigned offset)
{
    int i = segment_of(offset);
    if (i < 0)
        return 0;

    unsigned n = 1;
    for (unsigned at = segments[i].base; at < offset; ) {
        unsigned avail;
        const char *p = chunk(at, avail);
        if (p == nullptr)
            break;

        if (avail > offset - at)
            avail = offset - at;
        for (const char *e = p; (e = (const char *)memchr(e, '\n', p + avail - e)) != nullptr; e++)
            n++;
        at += avail;
    }
    return n;
}

// cuts blanks off both ends of a line of len characters; returns where it starts now
static char *trim(char *s, size_t &len)
{
    while (len > 0 && memchr(" \t\r", s[len - 1], 3) != nullptr)
        len--;
    s[len] = '\0';
    size_t lead = strspn(s, " \t\r");
    len -= lead;
    return s + lead;
}

static const char *KEYWORDS[] = {"sub", "endsub", "call", "return", "abort", "if", "elseif", "else", "endif",
                                 "while", "endwhile", "break", "continue", "repeat", "endrepeat"};

// "o<name> keyword rest": label = the name or number as written, arg = offset of rest
static bool split_control(const char *s, const char *&label, size_t &length, Kind &kind,
                          uint8_t &arg, std::string &err)
{
    const char *p = s + 1;
    if (*p == '<') {
        // a name is spelled like a parameter's: m491.1 and the like included
        char name[gcode::MAX_PARAM_NAME];
        if (!gcode::named_param(p, name, sizeof(name), err))
            return false;

        label = s + 2;
        length = p - label - 1;
    } else {
        label = p;
        strtol(p, const_cast<char **>(&p), 10);
        length = p - label;
    }
    skip_space(p);
    const char *k = p;
    while (isalpha((unsigned char)*p)) p++;
    for (unsigned n = 0; n < sizeof(KEYWORDS) / sizeof(*KEYWORDS); n++) {
        if (strlen(KEYWORDS[n]) == size_t(p - k) && strncasecmp(k, KEYWORDS[n], p - k) == 0) {
            kind = Kind(n);
            skip_space(p);
            arg = p - s;
            return true;
        }
    }
    err = "unknown o-word " + std::string(k, p - k);
    return false;
}

// label points into text
static bool o_word(const char *text, const char *&label, size_t &length, Kind &kind)
{
    uint8_t arg;
    std::string e;
    return is_control(text) && split_control(text, label, length, kind, arg, e);
}

static long label_number(const char *s, size_t n)
{
    char buf[16];
    if (n >= sizeof(buf))
        n = sizeof(buf) - 1;
    memcpy(buf, s, n);
    buf[n] = '\0';
    return strtol(buf, nullptr, 10);
}

// numeric labels compare by value, so o1 and o01 are the same block
static bool label_equal(const char *a, size_t alen, const char *b, size_t blen)
{
    if (isdigit((unsigned char)a[0]) && isdigit((unsigned char)b[0]))
        return label_number(a, alen) == label_number(b, blen);

    return alen == blen && strncasecmp(a, b, alen) == 0;
}

static void copy_label(char *out, const char *label, size_t length)
{
    if (length > MAX_LABEL)
        length = MAX_LABEL;
    memcpy(out, label, length);
    out[length] = '\0';
}

bool Blocks::push(Kind kind, const char *label, size_t length, unsigned line, uint32_t offset,
                  std::string &err)
{
    if (n == MAX_OPEN) {
        err = "blocks nested too deep";
        return false;
    }
    Open &o = open[n++];
    o.kind = kind;
    o.line = line;
    o.offset = offset;
    copy_label(o.label, label, length);
    return true;
}

bool Blocks::take(Kind kind, const char *label, size_t length, unsigned line, uint32_t offset,
                  std::string &err)
{
    Open *top = n == 0 ? nullptr : &open[n - 1];
    auto ours = [&](const Open &o) {
        return label_equal(o.label, strlen(o.label), label, length);
    };
    bool in_if = top != nullptr && top->kind >= IF && top->kind <= ELSE && ours(*top);
    switch (kind) {
        case SUB:
            if (top != nullptr) {
                err = std::string("sub inside ") + KEYWORDS[top->kind];
                return false;
            }
            return push(kind, label, length, line, offset, err);
        case IF: case WHILE: case REPEAT:
            return push(kind, label, length, line, offset, err);
        case ELSEIF: case ELSE:
            if (!in_if) {
                err = "no matching if";
                return false;
            }
            if (top->kind == ELSE) {
                err = "branch after else";
                return false;
            }
            top->kind = kind;
            top->line = line;
            top->offset = offset;
            copy_label(top->label, label, length);
            return true;
        case ENDIF:
            if (!in_if) {
                err = "no matching if";
                return false;
            }
            n--;
            return true;
        case ENDWHILE: case ENDREPEAT: case ENDSUB: {
            Kind want = kind == ENDWHILE ? WHILE : kind == ENDREPEAT ? REPEAT : SUB;
            if (top == nullptr || top->kind != want || !ours(*top)) {
                err = std::string("no matching ") + KEYWORDS[want];
                return false;
            }
            n--;
            return true;
        }
        case BREAK: case CONTINUE:
            for (unsigned i = 0; i < n; i++) {
                if ((open[i].kind == WHILE || open[i].kind == REPEAT) && ours(open[i]))
                    return true;
            }
            err = "no matching loop";
            return false;
        case RETURN: case ABORT:
            if (n == 0 || open[0].kind != SUB) {
                err = std::string(KEYWORDS[kind]) + " outside sub";
                return false;
            }
            return true;
        case CALL:
            return true;
    }
    return true;
}

// [expr] [expr] ... up to MAX_ARGS values; a trailing comment is allowed
static bool parse_args(const char *p, float *out, unsigned &n, const gcode::ParamStore *params, std::string &err)
{
    n = 0;
    for (;;) {
        skip_space(p);
        if (*p == 0 || *p == ';' || *p == '(') return true;
        if (n == Runner::MAX_ARGS) {
            err = "too many arguments";
            return false;
        }
        if (*p != '[') {
            err = "expected [expression]";
            return false;
        }
        if (!gcode::eval(p, out[n++], params, err)) return false;
    }
}

// tokenizes with every parameter defined, to find syntax errors before anything runs
class Permissive : public gcode::ParamStore {
public:
    bool get(int, float &v) const override { v = 0; return true; }
    bool set(int, float) override { return true; }
    bool get_named(const char *, float &v) const override { v = 0; return true; }
    bool set_named(const char *, float, std::string &) override { return true; }
};

bool Library::evict(std::string &err)
{
    int s = source->evictable();
    if (s < 0) {
        err = "too many scripts at once";
        return false;
    }
    forget(s);
    source->remove(s);
    return true;
}

static __attribute__((noinline)) void line_error(std::string &err, unsigned line, const char *msg,
                                                 const char *extra = nullptr)
{
    char lbuf[24];
    snprintf(lbuf, sizeof(lbuf), "line %u: ", line);
    err = lbuf;
    err += msg;
    if (extra != nullptr)
        err += extra;
}

static __attribute__((noinline)) bool check_non_control(const char *t, gcode::ParamStore &permissive,
                                                        std::string &err)
{
    if (t[0] == '#')
        return gcode::assign(t, permissive, err);
    gcode::Line l;
    if (l.parse(t, &permissive))
        return true;
    err = l.error_text();
    return false;
}

static __attribute__((noinline)) bool check_control_args(const char *p,
                                                         const gcode::ParamStore *params,
                                                         unsigned &nargs, std::string &err)
{
    float args[Runner::MAX_ARGS];
    return parse_args(p, args, nargs, params, err);
}

bool Library::check(int segment, std::string &err)
{
    Source &src = *source;
    blocks.n = 0;
    Permissive permissive;
    std::string e;
    const Source::Segment &seg = src.segment(segment);
    unsigned end = seg.base + seg.size, n = 0;
    error_offset = seg.base;

    size_t size;
    for (unsigned at = seg.base, next; at < end && src.line_at(at, text, sizeof(text), size, next);
         at = next, n++) {
        error_offset = at;
        if (size >= sizeof(text)) {
            line_error(err, n + 1, "line too long");
            return false;
        }
        const char *t = trim(text, size);
        if (size == 0 || t[0] == ';')
            continue;

        if (!is_control(t)) {
            if (!check_non_control(t, permissive, e)) {
                line_error(err, n + 1, e.c_str());
                return false;
            }
            continue;
        }

        const char *label;
        size_t length;
        Kind kind;
        uint8_t arg;
        if (!split_control(t, label, length, kind, arg, e)) {
            line_error(err, n + 1, e.c_str());
            return false;
        }
        if (length > MAX_LABEL) {
            line_error(err, n + 1, "label too long");
            return false;
        }
        unsigned nargs;
        if (!check_control_args(t + arg, &permissive, nargs, e)) {
            line_error(err, n + 1, e.c_str());
            return false;
        }
        bool needs_one = kind == IF || kind == ELSEIF || kind == WHILE || kind == REPEAT
                         || kind == ABORT;
        bool any = kind == RETURN || kind == CALL;
        if ((needs_one && nargs != 1) || (kind == RETURN && nargs > 1)
            || (!needs_one && !any && nargs != 0)) {
            line_error(err, n + 1, needs_one ? "expected one [condition]" : "unexpected argument");
            return false;
        }

        char name[MAX_LABEL + 1];
        copy_label(name, label, length);
        if (kind == SUB && find_sub(name) >= 0) {
            line_error(err, n + 1, "duplicate sub ", name);
            return false;
        }
        if (!blocks.take(kind, label, length, n + 1, at, e)) {
            line_error(err, n + 1, e.c_str());
            return false;
        }
        if (kind == SUB) {
            if (n_subs == MAX_SUBS && !evict(e)) {
                line_error(err, n + 1, e.c_str());
                return false;
            }
            Sub &s = subs[n_subs++];
            s.offset = at;
            s.line = n + 1;
            s.segment = segment;
            strcpy(s.name, name);
        }
    }
    if (blocks.n != 0) {
        error_offset = blocks.open[blocks.n - 1].offset;
        line_error(err, blocks.open[blocks.n - 1].line, "unclosed ",
                   KEYWORDS[blocks.open[blocks.n - 1].kind]);
        return false; // a block ends in the file that opened it
    }

    return true;
}

int Library::find_sub(const char *name) const
{
    for (unsigned i = 0; i < n_subs; i++) {
        if (label_equal(subs[i].name, strlen(subs[i].name), name, strlen(name)))
            return i;
    }
    return -1;
}

void Library::forget(int segment)
{
    unsigned kept = 0;
    for (unsigned i = 0; i < n_subs; i++) {
        if (subs[i].segment != segment)
            subs[kept++] = subs[i];
    }
    n_subs = kept;
}

unsigned Library::next_executable(unsigned line)
{
    int job = source ? source->job() : -1;
    if (job < 0 || line == 0)
        return line;

    const Source::Segment &s = source->segment(job);
    unsigned at = s.base, end = s.base + s.size, n = 1;
    while (n < line && at < end) {
        unsigned next = source->next(at);
        if (next <= at)
            return 0;
        at = next;
        n++;
    }
    size_t size;
    for (unsigned next; at < end && source->line_at(at, text, MAX_TEXT, size, next);
         at = next, n++) {
        if (size >= MAX_TEXT)
            return n;
        const char *t = trim(text, size);
        if (size == 0 || t[0] == ';' || t[0] == '#' || is_control(t))
            continue;
        gcode::Line words;
        if (words.parse(t, nullptr) && words.words().empty())
            continue;
        return n;
    }
    return 0;
}

int Library::find(const char *name, std::string &err)
{
    int i = find_sub(name);
    if (i >= 0) {
        source->touch(subs[i].segment);
        return i;
    }

    char path[Source::MAX_PATH];
    if (resolver == nullptr || !resolver->resolve(name, path, sizeof(path))) {
        err = std::string("no sub ") + name;
        return -1;
    }
    if (!source->room() && !evict(err))
        return -1;

    int segment = source->add(path);
    if (segment < 0) {
        err = std::string("cannot read ") + path;
        return -1;
    }
    source->pin_also(segment);
    bool ok = check(segment, err);
    if (ok && (i = find_sub(name)) >= 0)
        return i;

    err = ok ? std::string(path) + " holds no o<" + name + "> sub"
             : source->located(err, error_offset);
    forget(segment);
    source->remove(segment);
    return -1;
}

void Library::reset()
{
    n_subs = 0;
    if (source != nullptr)
        source->clear();
}

Runner::Runner(Library &library, gcode::ParamStore &machine)
    : library(library), machine(machine), store(*this)
{
    named[0] = Named{GLOBAL, "_value", 0};
    named[1] = Named{GLOBAL, "_value_returned", 0};
    n_named = 2;
}

Runner::Named *Runner::find_named(const char *name, uint8_t depth)
{
    for (unsigned i = 0; i < n_named; i++) {
        if (named[i].depth == depth && strcmp(named[i].name, name) == 0)
            return &named[i];
    }
    return nullptr;
}

const Runner::Named *Runner::find_named(const char *name, uint8_t depth) const
{
    return const_cast<Runner *>(this)->find_named(name, depth);
}

bool Runner::Store::has(int n) const
{
    if (n >= 1 && n <= (int)MAX_ARGS && !r.at_main())
        return r.n_frames != 0 && (r.top().has_arg & (1u << (n - 1))) != 0;
    return r.machine.has(n);
}

bool Runner::Store::get(int n, float &v) const
{
    if (n >= 1 && n <= (int)MAX_ARGS && !r.at_main()) {
        if (r.n_frames == 0)
            return false;

        const Frame &f = r.top();
        if (!(f.has_arg & (1u << (n - 1)))) return false;
        v = r.args[f.base + n - 1];
        return true;
    }
    return r.machine.get(n, v);
}

bool Runner::Store::set(int n, float v)
{
    if (n >= 1 && n <= (int)MAX_ARGS && !r.at_main()) {
        Frame &f = r.top();
        unsigned need = (unsigned)f.base + (unsigned)n;
        if (r.n_args < need) {
            if (need > MAX_ARG_POOL)
                return false;

            while (r.n_args < need)
                r.args[r.n_args++] = 0;
        }
        r.args[f.base + n - 1] = v;
        f.has_arg |= 1u << (n - 1);
        return true;
    }
    return r.machine.set(n, v);
}

bool Runner::Store::get_named(const char *name, float &v) const
{
    if (name[0] == '_' && r.machine.get_named(name, v)) return true;
    const Named *n = r.find_named(name, name[0] == '_' ? GLOBAL : r.n_frames - 1);
    if (n == nullptr) return false;
    v = n->value;
    return true;
}

bool Runner::Store::has_named(const char *name) const
{
    if (name[0] == '_' && r.machine.has_named(name)) return true;
    return r.find_named(name, name[0] == '_' ? GLOBAL : r.n_frames - 1) != nullptr;
}

bool Runner::Store::set_named(const char *name, float v, std::string &err)
{
    if (name[0] == '_') {
        if (r.machine.set_named(name, v, err)) return true;
        if (r.machine.has_named(name)) return false;
    }
    uint8_t depth = name[0] == '_' ? GLOBAL : r.n_frames - 1;
    if (Named *n = r.find_named(name, depth)) {
        n->value = v;
        return true;
    }
    if (r.n_named >= MAX_NAMED) {
        err = "too many named parameters";
        return false;
    }
    if (strlen(name) > MAX_NAME) {
        err = "parameter name too long";
        return false;
    }
    Named &n = r.named[r.n_named++];
    n.depth = depth;
    strcpy(n.name, name);
    n.value = v;
    return true;
}

bool Runner::push(int sub, const float *args, unsigned nargs, std::string &err)
{
    if (n_frames >= MAX_DEPTH) {
        err = "call too deep";
        return false;
    }
    if (n_args + nargs > MAX_ARG_POOL) {
        err = "too many arguments in flight";
        return false;
    }
    Frame &f = frames[n_frames++];
    f.at = sub < 0 ? 0 : library.source->next(library.subs[sub].offset);
    f.line = sub < 0 ? 1 : library.subs[sub].line + 1;
    f.origin = sub < 0 ? 0 : library.subs[sub].offset;
    f.entered = 0;
    if (sub >= 0) {
        if (++last_entered % 256 == 0)
            ++last_entered;

        f.entered = last_entered;
    }
    f.base = n_args;
    f.testing = false;
    f.main = sub < 0;
    f.has_arg = nargs == 0 ? 0 : (nargs >= 32 ? ~0u : (1u << nargs) - 1);
    f.n_loops = 0;
    memcpy(this->args + n_args, args, nargs * sizeof(float));
    n_args += nargs;
    return true;
}

void Runner::pop()
{
    uint8_t depth = n_frames - 1;
    Frame &f = top();
    if (f.main)
        main_ended = Place{f.at, f.line};

    unsigned kept = 0;
    for (unsigned i = 0; i < n_named; i++) {
        if (named[i].depth != depth)
            named[kept++] = named[i];
    }
    n_named = kept;
    n_args = f.base;
    n_frames--;
}

uint16_t Runner::standing_in() const
{
    uint16_t mask = 0;
    for (unsigned i = 0; i < n_frames; i++) {
        int s = library.source->segment_of(frames[i].main ? frames[i].at : frames[i].origin);
        if (s >= 0)
            mask |= uint16_t(1u << s);
    }
    return mask;
}

bool Runner::call(const char *sub, const float *args, unsigned nargs, std::string &err)
{
    if (n_frames == 0)
        reset();

    if (nargs > MAX_ARGS) {
        err = "too many arguments";
        return false;
    }
    library.source->pin(standing_in());
    int index = library.find(sub, err);
    if (index < 0)
        return false;

    return push(index, args, nargs, err);
}

std::string Runner::frame_args(unsigned level) const
{
    const Frame &f = frames[level];
    std::string out;
    char buf[MAX_NAME + 24];
    for (unsigned n = 0; n < MAX_ARGS; n++) {
        if (!(f.has_arg & (1u << n)))
            continue;

        snprintf(buf, sizeof(buf), "%s%u=%g", out.empty() ? "" : " ", n + 1,
                 (double)args[f.base + n]);
        out += buf;
    }
    for (unsigned i = 0; i < n_named; i++) {
        const Named &v = named[i];
        if (v.depth != level)
            continue;

        snprintf(buf, sizeof(buf), "%s%s=%g", out.empty() ? "" : " ", v.name, (double)v.value);
        out += buf;
    }
    return out;
}

bool Runner::start_main(unsigned offset, std::string &err)
{
    reset();
    if (!push(-1, nullptr, 0, err))
        return false;

    frames[0].at = frames[0].origin = main_start = offset;
    return true;
}

bool Runner::goto_main(unsigned line, std::string &err)
{
    if (!at_main()) {
        err = "a sub is running";
        return false;
    }
    Source &src = *library.source;
    const Source::Segment &s = src.segment(src.segment_of(main_start));
    Blocks &blocks = library.blocks;
    blocks.n = 0;
    std::string e;
    unsigned at = s.base, end = s.base + s.size, n = 1;
    size_t size;
    char *text = library.text;
    for (unsigned next; n < line && at < end && src.line_at(at, text, MAX_TEXT, size, next);
         at = next, n++) {
        const char *t = trim(text, size);
        const char *label;
        size_t length;
        Kind kind;
        if (o_word(t, label, length, kind)) {
            blocks.take(kind, label, length, n, at, e);
        }
    }
    if (blocks.n != 0) {
        char buf[64];
        snprintf(buf, sizeof(buf), "line %u is inside a block opened at line %u", line,
                 blocks.open[blocks.n - 1].line);
        err = buf;
        return false;
    }
    Frame &f = frames[0];
    f.at = at;
    f.line = n;
    f.testing = false;
    f.n_loops = 0;
    return true;
}

bool Runner::set_local(const char *name, float v)
{
    std::string ignored;
    return n_frames != 0 && name[0] != '_' && store.set_named(name, v, ignored);
}

// the line stays where it is, to be read again
Runner::Result Runner::refused(std::string &err, const std::string &msg, bool counted)
{
    if (!machine.behind())
        return fail(err, msg);

    if (counted)
        silent_steps--;

    return WAIT;
}

Runner::Result Runner::fail(std::string &err, const std::string &msg)
{
    last_place = n_frames == 0 ? Place{0, 0} : Place{top().at, top().line};
    err = msg;
    stop();
    return ERROR;
}

bool Runner::arguments(const char *p, float *out, unsigned &n, std::string &err)
{
    return parse_args(p, out, n, &store, err);
}

// whether the loop's line carries this label
bool Runner::loop_is(const Loop &l, const char *label, size_t length)
{
    char *text = library.text;
    size_t size;
    unsigned next;
    const char *at;
    size_t n;
    Kind kind;
    return library.source->line_at(l.at, text, MAX_TEXT, size, next) && size < MAX_TEXT
           && o_word(trim(text, size), at, n, kind) && label_equal(at, n, label, length);
}

bool Runner::call_line(const char *text, char *sub, size_t room, std::string &err)
{
    while (*text == ' ' || *text == '\t')
        text++;

    const char *label;
    size_t length;
    Kind kind;
    uint8_t arg;
    if (!split_control(text, label, length, kind, arg, err))
        return false;

    if (kind != CALL) {
        err = "only a call runs from here";
        return false;
    }
    if (length >= room) {
        err = "sub name too long";
        return false;
    }
    memcpy(sub, label, length);
    sub[length] = '\0';
    float v[MAX_ARGS];
    unsigned n;
    return arguments(text + arg, v, n, err) && call(sub, v, n, err);
}

bool Runner::find(const Mark &from, const char *label, size_t length, unsigned kinds, Mark &out,
                  std::string &err)
{
    Source &src = *library.source;
    char *text = library.text;   // this->line holds the line the search starts from
    Blocks &blocks = library.blocks;
    blocks.n = 0;
    int segment = src.segment_of(from.at);
    unsigned line = from.line + 1;
    std::string e;
    unsigned next;
    size_t size;
    for (unsigned at = from.next;
         src.segment_of(at) == segment && src.line_at(at, text, MAX_TEXT, size, next);
         at = next, line++) {
        if (size >= MAX_TEXT) {
            next = src.next(at);
            continue;
        }
        const char *t = trim(text, size);
        const char *l;
        size_t n;
        Kind kind;
        if (!o_word(t, l, n, kind))
            continue;

        if (blocks.n == 0 && (kinds & (1u << kind)) && label_equal(l, n, label, length)) {
            out = Mark{at, line, next};
            return true;
        }
        blocks.take(kind, l, n, line, at, e);
    }
    err = "no end to o" + std::string(label, length);
    return false;
}

// leaves the frame on the next line to look at
bool Runner::control(const Mark &here, const char *text, std::string &err)
{
    const char *label;
    size_t length;
    Kind kind;
    uint8_t arg;
    if (!split_control(text, label, length, kind, arg, err))
        return false;

    const char *rest = text + arg;
    Frame &f = top();
    float v[MAX_ARGS];
    unsigned n;
    Mark end;
    switch (kind) {
        case SUB: // a definition met in straight-line flow: skip over it
            if (!find(here, label, length, 1u << ENDSUB, end, err))
                return false;

            jump_after(end);
            return true;
        case ENDSUB: case RETURN:
            if (f.main) {
                err = std::string(KEYWORDS[kind]) + " outside sub";
                return false;
            }
            n = 0;
            if (kind == RETURN && !arguments(rest, v, n, err))
                return false;

            if (n) find_named("_value", GLOBAL)->value = v[0];
            find_named("_value_returned", GLOBAL)->value = n;
            pop();
            return true;
        case ABORT:
            if (!arguments(rest, v, n, err)) return false;
            abort_reason = v[0] != 0 ? v[0] : 1;
            stop();
            return true;
        case CALL: {
            unsigned caller = n_frames - 1;
            char sub[MAX_LABEL + 1];
            if (!call_line(text, sub, sizeof(sub), err))
                return false;

            frames[caller].at = here.next;
            frames[caller].line = here.line + 1;
            return true;
        }
        case IF: case ELSEIF: case ELSE: {
            if (kind != IF && !f.testing) { // fell out of a taken branch: to the endif
                if (!find(here, label, length, 1u << ENDIF, end, err))
                    return false;

                jump_after(end);
                return true;
            }
            bool cond = kind == ELSE;
            if (kind != ELSE) {
                if (!arguments(rest, v, n, err)) return false;
                cond = v[0] != 0;
            }
            f.testing = !cond;
            if (cond) {
                jump_after(here);
                return true;
            }
            if (!find(here, label, length, 1u << ELSEIF | 1u << ELSE | 1u << ENDIF, end, err)) {
                return false;
            }
            jump_to(end.at, end.line);
            return true;
        }
        case ENDIF:
            f.testing = false;
            jump_after(here);
            return true;
        case WHILE: case REPEAT: {
            bool entered = f.n_loops != 0 && f.loops[f.n_loops - 1].at == here.at;
            if (!entered || kind == WHILE) {
                if (!arguments(rest, v, n, err)) return false;
                if (kind == REPEAT && v[0] < 0) {
                    err = "negative repeat count";
                    return false;
                }
            }
            if (!entered) {
                if (f.n_loops == MAX_LOOPS) {
                    err = "loops nested too deep";
                    return false;
                }
                Loop &l = f.loops[f.n_loops++];
                l.at = here.at;
                l.line = here.line;
                l.left = kind == REPEAT ? uint32_t(v[0]) : 0;
            }
            Loop &loop = f.loops[f.n_loops - 1];
            bool more = kind == WHILE ? v[0] != 0 : loop.left > 0;
            if (more) {
                if (kind == REPEAT)
                    loop.left--;

                jump_after(here);
                return true;
            }
            f.n_loops--;
            unsigned ends = kind == WHILE ? 1u << ENDWHILE : 1u << ENDREPEAT;
            if (!find(here, label, length, ends, end, err))
                return false;

            jump_after(end);
            return true;
        }
        case ENDWHILE: case ENDREPEAT: case CONTINUE: case BREAK: {
            // loops opened inside this one sit above it on the stack; the file was checked, so
            // an end closes the innermost and a break names one that is open
            auto ours = [&]() {
                return f.n_loops == 1 || loop_is(f.loops[f.n_loops - 1], label, length);
            };
            bool leaving = kind == BREAK || kind == CONTINUE;
            while (leaving && f.n_loops != 0 && !ours())
                f.n_loops--;

            if (f.n_loops == 0 || !ours()) {
                err = std::string(KEYWORDS[kind]) + " outside its loop";
                return false;
            }
            if (kind != BREAK) {
                jump_to(f.loops[f.n_loops - 1].at, f.loops[f.n_loops - 1].line);
                return true;
            }
            f.n_loops--;
            if (!find(here, label, length, 1u << ENDWHILE | 1u << ENDREPEAT, end, err)) {
                return false;
            }
            jump_after(end);
            return true;
        }
    }
    return false;
}

// %.4f without trailing zeros; false when it does not fit
static bool format_value(char *buf, size_t size, float v)
{
    int n = snprintf(buf, size, "%.4f", v);
    if (n >= (int)size) return false;
    for (char *e = buf + n - 1; *e == '0' || *e == '.'; e--) {
        bool dot = *e == '.';
        *e = 0;
        if (dot) break;
    }
    return true;
}

static __attribute__((noinline)) void set_param_err(std::string &err, const char *prefix,
                                                    const char *name, size_t len, const char *suffix)
{
    err = prefix;
    if (name != nullptr)
        err.append(name, len);
    if (suffix != nullptr)
        err += suffix;
}

bool expand_params(const char *begin, const char *end, const gcode::ParamStore &store,
                   std::string &out, std::string &err)
{
    while (begin < end && *begin == ' ') ++begin;
    out.clear();
    char tmp[Runner::MAX_NAME + 1];
    for (const char *cur = begin; cur < end; ++cur) {
        if (*cur != '#') {
            out += *cur;
            continue;
        }
        const char *p = cur + 1;
        float v;
        bool ok;
        if (p < end && *p == '<') {
            ++p;
            const char *e = static_cast<const char *>(memchr(p, '>', size_t(end - p)));
            size_t n = e != nullptr ? size_t(e - p) : 0;
            ok = n != 0 && n <= Runner::MAX_NAME;
            if (ok) {
                memcpy(tmp, p, n);
                tmp[n] = '\0';
                ok = store.get_named(tmp, v);
                p = e + 1;
            }
            if (!ok) {
                if (n == 0)
                    err = "bad parameter name";
                else
                    set_param_err(err, "no value for parameter #<", p, n, ">");
            }
        } else {
            size_t len = 0;
            while (p + len < end && len < 11 && isdigit(static_cast<unsigned char>(p[len]))) {
                tmp[len] = p[len];
                ++len;
            }
            tmp[len] = '\0';
            ok = len != 0 && store.get(strtol(tmp, nullptr, 10), v);
            if (!ok) {
                if (len == 0)
                    err = "bad parameter number";
                else
                    set_param_err(err, "no value for parameter #", tmp, len, nullptr);
            }
            p += len;
        }
        if (!ok) return false;
        if (!format_value(tmp, 24, v)) {
            err = "value out of range";
            return false;
        }
        out += tmp;
        cur = p - 1;
    }
    return true;
}

// (MSG, text) as is; (DEBUG, text) and (PRINT, text) with #n and #<name> replaced by their values
bool Runner::message(const char *text, std::string &out, std::string &err)
{
    const char *c = strchr(text, ','), *r = strrchr(text, ')');
    const char *begin = c ? c + 1 : text;
    // an unclosed comment runs to the end
    const char *end = c != nullptr && r != nullptr && r > c ? r : text + strlen(text);
    if (strncasecmp(text, "(MSG", 4) == 0) {
        while (begin < end && *begin == ' ') ++begin;
        out.assign(begin, size_t(end - begin));
        return true;
    }
    return expand_params(begin, end, store, out, err);
}

static __attribute__((noinline)) bool is_comment_line(const char *text)
{
    gcode::Line words;
    return words.parse(text, nullptr) && words.words().empty();
}

Runner::Result Runner::step(std::string &out, std::string &err)
{
    while (n_frames != 0) {
        Frame &f = top();
        unsigned at = f.at, next;
        size_t size;
        if (!library.source->line_at(at, line, sizeof(line), size, next)) {
            pop();
            if (at_main())
                return RETURNED;

            continue;
        }
        if (size >= sizeof(line))
            return fail(err, "line too long");

        const char *text = trim(line, size);

        std::string e;
        bool msg = size > 5 && text[0] == '('
                   && (strncasecmp(text + 1, "MSG,", 4) == 0
                       || strncasecmp(text + 1, "DEBUG,", 6) == 0
                       || strncasecmp(text + 1, "PRINT,", 6) == 0);
        if (msg) {
            if (!message(text, out, e))
                return refused(err, e, false);

            took(f, at, next);
            silent_steps = 0;
            return MESSAGE;
        }
        if (size == 0 || text[0] == ';') {
            advance(f, next);
            continue;
        }
        bool ctl = is_control(text);
        if ((ctl || text[0] == '#') && ++silent_steps > MAX_SILENT_STEPS) {
            return fail(err, "script does not progress");
        }
        if (ctl) {
            size_t depth = n_frames;
            if (!control(Mark{at, f.line, next}, text, e))
                return refused(err, e, true);

            if (n_frames < depth && at_main())
                return RETURNED;
        } else if (text[0] == '#') {
            if (!gcode::assign(text, store, e))
                return refused(err, e, true);

            advance(f, next);
        } else {
            took(f, at, next);
            if (is_comment_line(text))
                continue; // a comment

            out = text;
            silent_steps = 0;
            return LINE;
        }
    }
    return DONE;
}

}
