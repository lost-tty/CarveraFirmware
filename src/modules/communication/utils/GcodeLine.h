#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace gcode {

struct Word {
    char letter;
    uint8_t subcode;  // G and M only
    bool has_value;   // "G28 X Y": a bare letter reads as 0
    float value;
};

// The words of one line, at most MAX of them: a longer line is refused.
class Words {
public:
    static const size_t MAX = 16;

    void clear() { n = 0; }
    bool push_back(const Word &w);   // false: full
    size_t size() const { return n; }
    bool empty() const { return n == 0; }
    const Word &operator[](size_t i) const { return fixed[i]; }
    Word &operator[](size_t i) { return fixed[i]; }
    const Word *begin() const { return fixed; }
    const Word *end() const { return fixed + n; }
    Word *begin() { return fixed; }
    Word *end() { return fixed + n; }

private:
    size_t n = 0;
    Word fixed[MAX];
};

class ParamStore {
public:
    virtual ~ParamStore() {}
    virtual bool get(int n, float &v) const = 0;
    virtual bool has(int n) const { float v; return get(n, v); }
    virtual bool set(int n, float v) = 0;
    virtual bool get_named(const char *name, float &v) const { (void)name; (void)v; return false; } // #<name>, scripts only
    virtual bool set_named(const char *name, float v, std::string &err) { (void)name; (void)v; (void)err; return false; }
    virtual bool has_named(const char *name) const { float v; return get_named(name, v); }
    // a read was refused because the machine has not caught up yet
    virtual bool behind() const { return false; }
};

inline void skip_space(const char *&p) { while (*p == ' ' || *p == '\t') p++; }

// Expression: number, #n, #<name>, [expr], FUNC[expr]; ** * / MOD + - EQ NE GT GE LT LE AND OR XOR
// with LinuxCNC precedence and unary sign. Advances p.
bool eval(const char *&p, float &out, const ParamStore *params, std::string &err);

bool operand(const char *&p, float &out, const ParamStore *params, std::string &err);

// reads a #<name> at p (p on '<'), returns false if malformed
static const size_t MAX_PARAM_NAME = 24;   // of a #<name>
// p at the <, lowercased into name; past the > on return
bool named_param(const char *&p, char *name, size_t room, std::string &err);

// "#n = expr", "#<name> = expr" or "#[expr] = expr" with p on the '#'; a trailing comment is allowed
bool assign(const char *p, ParamStore &store, std::string &err);

// Operators need brackets: X[#101+1]. Only G and M may repeat.
class Line {
public:
    bool parse(const char *text, const ParamStore *params);
    const std::string &error_text() const { return err; }
    const Words &words() const { return list; }

private:
    Words list;
    std::string err;
};

}
