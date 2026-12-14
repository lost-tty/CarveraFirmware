#pragma once

#include "GcodeLine.h"
#include "ff.h"

#include <cstdint>
#include <cstdio>
#include <string>

// O-word scripts (LinuxCNC subset): o<name> sub/endsub/call/return, oN if/elseif/else/endif, while/endwhile,
// repeat/endrepeat, break, continue. #1..#30 are call arguments, #<name> sub-local, #<_name> global.
// "o<name> abort [reason]" is ours: it ends the whole script and halts the machine with that reason.
// Nothing here allocates: the files, subs, frames and names live in fixed arrays.
namespace script {

static const unsigned MAX_TEXT = 256;   // RS274NGC's longest line; longer ones are refused
static const unsigned MAX_LABEL = 16;   // of an o-word, a sub's name

// The files a program reads as one address space: each segment has a base offset. A segment
// slot is reused once its file was evicted, so a stale offset finds no segment.
class Source {
public:
    static const unsigned MAX_SEGMENTS = 8;
    static const unsigned MAX_PATH = 96;
    struct Segment {
        uint32_t base, size;
        char path[MAX_PATH];
        const char *data;   // an embedded BPE-compressed file; null: the card, through fil
        union {
            FIL_t fil;
            uint16_t packed; // compressed byte length when data != nullptr
        };
        bool used;          // the slot
        bool open;
        bool job;           // read as it runs, after the scripts are loaded
        uint32_t stamp;     // of its last use; the oldest unpinned goes first
    };
    Source() {}
    ~Source() { clear(); }
    void clear();
    static bool exists(const char *path);
    int add(const char *path);   // the segment, -1 when the file cannot be read or there is no room
    bool add_job(const char *path);
    void remove_job();
    void remove(int segment);
    int job() const;
    bool room() const;
    bool valid(int i) const { return i >= 0 && i < (int)MAX_SEGMENTS && segments[i].used; }
    const Segment &segment(int i) const { return segments[i]; }
    void pin(uint16_t mask) { pinned = mask; }   // segments a call chain stands in
    void pin_also(int i) { pinned |= uint16_t(1u << i); }
    int evictable() const;   // the least recently used segment that is neither pinned nor the job
    void touch(int i) { segments[i].stamp = ++stamps; }
    unsigned size() const;   // one past the last offset in use
    bool line_at(unsigned offset, char *out, size_t room, size_t &len, unsigned &next);
    unsigned next(unsigned offset);                                       // offset of the line after the one at offset
    bool read(unsigned offset, char *buf, size_t length);
    const char *chunk(unsigned offset, unsigned &length, unsigned need = 1);
    unsigned line_of(unsigned offset);                                    // 1-based line within its segment
    int segment_of(unsigned offset) const;
    const char *basename(unsigned segment) const;
    // "line N: ..." -> "file.ngc:N: ..."
    std::string located(const std::string &err, unsigned offset) const;

private:
    bool open(int segment);
    void close(int segment);
    Source(const Source &);
    Source &operator=(const Source &);
    Segment segments[MAX_SEGMENTS];
    uint16_t pinned = 0;
    uint32_t stamps = 0;
    static const unsigned SECTOR = 512;
    char window[SECTOR];
    int window_segment = -1;
    unsigned window_at = 0, window_len = 0;
};

inline bool is_control(const char *p)
{
    return (p[0] == 'o' || p[0] == 'O') && (p[1] == '<' || (p[1] >= '0' && p[1] <= '9'));
}

enum Kind : uint8_t { SUB, ENDSUB, CALL, RETURN, ABORT, IF, ELSEIF, ELSE, ENDIF, WHILE, ENDWHILE, BREAK, CONTINUE, REPEAT, ENDREPEAT };

struct Sub {
    uint32_t offset;
    uint32_t line;   // within its segment
    uint8_t segment;
    char name[MAX_LABEL + 1];
};

// the blocks open at a line: o-words pair by label, a branch takes the place of its if or elseif
struct Blocks {
    static const unsigned MAX_OPEN = 8;
    struct Open {
        Kind kind;
        unsigned line;
        uint32_t offset;
        char label[MAX_LABEL + 1];
    };
    Open open[MAX_OPEN];
    uint8_t n = 0;
    bool take(Kind kind, const char *label, size_t length, unsigned line, uint32_t offset,
              std::string &err);
    bool push(Kind kind, const char *label, size_t length, unsigned line, uint32_t offset,
              std::string &err);
};

// Finds the file a sub lives in.
class Resolver {
public:
    virtual ~Resolver() {}
    virtual bool resolve(const char *sub, char *path, size_t room) const = 0;
};

// Validates a file when it is first called and keeps its subs; the runner finds the blocks as
// it reads. A full table drops the subs of the least recently used file.
class Library {
public:
    static const unsigned MAX_SUBS = 16;

    // err: "line N: ...", N within the segment, its offset in error_offset
    bool check(int segment, std::string &err);
    int find_sub(const char *name) const;        // index into subs, or -1
    int find(const char *name, std::string &err); // find_sub, reading the file on a miss
    void reset();
    void forget(int segment);                     // its subs
    unsigned next_executable(unsigned line);      // first G-code-emitting line >= line in job, or 0
    const char *name(int i) const { return subs[i].name; }

    Source *source = nullptr;
    Resolver *resolver = nullptr;
    unsigned error_offset = 0;
    Sub subs[MAX_SUBS];
    uint8_t n_subs = 0;
    char text[MAX_TEXT];   // the line being checked or searched; check, find and goto never overlap
    Blocks blocks;

private:
    bool evict(std::string &err);
};

// Executes a script one G-code line at a time. Lines come back as written; the dispatcher evaluates
// them with parameters().
// Globals (#<_name>) persist from one program to the next.
class Runner {
public:
    Runner(Library &library, gcode::ParamStore &machine);
    // the source from offset on as the bottom frame, where #1..#30 are the machine's
    bool start_main(unsigned offset, std::string &err);
    bool goto_main(unsigned line, std::string &err);
    // starts the sub, or nests it on the one running
    bool call(const char *sub, const float *args, unsigned nargs, std::string &err);
    // the sub and arguments of an "o<name> call [..]" line, then as call(); sub holds the name
    bool call_line(const char *text, char *sub, size_t room, std::string &err);
    bool set_local(const char *name, float v); // a #<name> for the sub just started, e.g. a G-code block's words
    // MESSAGE: a (MSG,..) (DEBUG,..) or (PRINT,..) comment, text in out; RETURNED: a sub returned
    // to the bottom frame, before its next line
    enum Result { LINE, MESSAGE, RETURNED, DONE, ERROR, WAIT };   // WAIT: the same line again later
    Result step(std::string &out, std::string &err);
    struct Place {
        uint32_t offset, line;
    };
    // where the line step() last returned stood, or where its error was raised
    Place last() const { return last_place; }
    unsigned depth() const { return n_frames; }
    uint32_t origin(unsigned level) const { return frames[level].origin; }
    unsigned next_line(unsigned level) const { return frames[level].line; }
    // new on each call, 0 for the job; the low byte of a sub's is never 0
    uint32_t entered(unsigned level) const { return frames[level].entered; }
    std::string frame_args(unsigned level) const;   // "1=5 depth=2"
    // for the dispatcher: the running sub's arguments and #<name>s, then the machine's
    const gcode::ParamStore &parameters() const { return store; }
    float aborted() const { return abort_reason; } // non-zero after an abort ended the script
    bool running() const { return n_frames != 0; }
    bool at_main() const { return n_frames == 1 && frames[0].main; }
    // the bottom frame's next line, or where it ended
    Place main() const { return n_frames == 0 ? main_ended : Place{frames[0].at, frames[0].line}; }
    void stop() { while (n_frames != 0) pop(); }

    static const unsigned MAX_DEPTH = 8;
    static const unsigned MAX_ARGS = 30;       // of one call
    static const unsigned MAX_ARG_POOL = 40;   // of every frame together
    static const unsigned MAX_NAMED = 24;
    static const unsigned MAX_NAME = 20;       // of a #<name>
    static const unsigned MAX_LOOPS = 2;       // nested in one frame
    static const unsigned MAX_SILENT_STEPS = 10000; // control steps without a line: the script loops forever

private:
    struct Mark {
        uint32_t at, line, next; // a line, its number and the offset of the one after
    };
    struct Loop {
        uint32_t at, line;   // its while or repeat line; the label is read back from there
        uint32_t left;
    };
    struct Frame {
        uint32_t at;      // offset of the next line to look at
        uint32_t line;
        uint32_t origin;  // offset of its sub or the job
        uint32_t entered;
        uint16_t base;    // its arguments start here in args
        bool testing;     // arrived at an elseif/else because the previous condition was false
        bool main;
        uint32_t has_arg;
        Loop loops[MAX_LOOPS]; // innermost last
        uint8_t n_loops;
    };
    struct Named {
        uint8_t depth; // frame index, GLOBAL for #<_name>
        char name[MAX_NAME + 1];
        float value;
    };
    static const uint8_t GLOBAL = 0xFF;

    // #1..#30 and #<name> from the frame, #<_name> global, everything else the machine
    class Store : public gcode::ParamStore {
    public:
        explicit Store(Runner &r) : r(r) {}
        bool get(int n, float &v) const override;
        bool has(int n) const override;
        bool set(int n, float v) override;
        bool get_named(const char *name, float &v) const override;
        bool has_named(const char *name) const override;
        bool set_named(const char *name, float v, std::string &err) override;
        bool behind() const override { return r.machine.behind(); }
        Runner &r;
    };

    Result fail(std::string &err, const std::string &msg);
    Result refused(std::string &err, const std::string &msg, bool counted);
    void reset() { stop(); silent_steps = 0; abort_reason = 0; }
    bool control(const Mark &here, const char *text, std::string &err);
    bool find(const Mark &from, const char *label, size_t length, unsigned kinds, Mark &out,
              std::string &err);
    Frame &top() { return frames[n_frames - 1]; }
    const Frame &top() const { return frames[n_frames - 1]; }
    void jump_to(uint32_t at, uint32_t line)
    {
        top().at = at;
        top().line = line;
    }
    void jump_after(const Mark &m) { jump_to(m.next, m.line + 1); }
    static void advance(Frame &f, unsigned next)
    {
        f.at = next;
        f.line++;
    }
    void took(Frame &f, unsigned at, unsigned next)
    {
        last_place = Place{at, f.line};
        advance(f, next);
    }
    bool arguments(const char *p, float *out, unsigned &n, std::string &err);
    bool loop_is(const Loop &l, const char *label, size_t length);
    bool message(const char *text, std::string &out, std::string &err);
    bool push(int sub, const float *args, unsigned nargs, std::string &err);
    void pop();
    uint16_t standing_in() const;   // the segments of every frame, as a pin mask
    Named *find_named(const char *name, uint8_t depth);
    const Named *find_named(const char *name, uint8_t depth) const;

    Library &library;
    gcode::ParamStore &machine;
    Store store;
    Frame frames[MAX_DEPTH];
    uint8_t n_frames = 0;
    float args[MAX_ARG_POOL];  // the top frame's arguments are the tail
    uint16_t n_args = 0;
    Named named[MAX_NAMED];
    uint8_t n_named = 0;
    unsigned silent_steps = 0;
    char line[MAX_TEXT];
    Place last_place = {0, 0};
    uint32_t last_entered = 0;
    uint32_t main_start = 0;
    Place main_ended = {0, 0};
    float abort_reason = 0;
};

// Expand #n and #<name> references in [begin, end) using store (leading/trailing spaces trimmed).
bool expand_params(const char *begin, const char *end, const gcode::ParamStore &store,
                   std::string &out, std::string &err);

}
