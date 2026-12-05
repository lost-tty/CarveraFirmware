#include "GcodeLine.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>

namespace gcode {

bool Words::push_back(const Word &w)
{
    if (n == MAX)
        return false;

    fixed[n++] = w;
    return true;
}


static bool is_digit(char c)
{
    return c >= '0' && c <= '9';
}

static bool starts_value(char c)
{
    return is_digit(c) || c == '.' || c == '#' || c == '[' || c == '-' || c == '+';
}

static bool parse_uint(const char *&p, unsigned max, unsigned &out)
{
    if (!is_digit(*p)) return false;
    unsigned n = 0;
    while (is_digit(*p)) {
        n = n * 10U + (unsigned)(*p++ - '0');
        if (n > max) return false;
    }
    out = n;
    return true;
}

static bool number(const char *&p, float &out, std::string &err)
{
    const char *s = p;
    uint32_t mant = 0;
    unsigned sig = 0, frac = 0;
    bool dot = false;
    for (; is_digit(*p) || (*p == '.' && !dot); p++) {
        if (*p == '.') { dot = true; continue; }
        uint8_t d = (uint8_t)(*p - '0');
        if (mant != 0 || d != 0) {
            if (++sig <= 9) {
                mant = mant * 10U + d;
                if (dot) frac++;
            }
        } else if (dot) {
            frac++;
        }
    }
    size_t n = (size_t)(p - s);
    bool exponent = *p == 'E' || *p == 'e'; // no exponents in RS274, and X1E5 is not an E word either
    if (n == 0 || (n == 1 && *s == '.') || n > 31 || exponent) {
        err = "bad number";
        return false;
    }
    if (sig <= 9 && frac <= 9) {
        static const float k_inv10[10] = {
            1.0F, 1e-1F, 1e-2F, 1e-3F, 1e-4F, 1e-5F, 1e-6F, 1e-7F, 1e-8F, 1e-9F
        };
        out = (float)mant * k_inv10[frac];
        return true;
    }
    char buf[32];
    memcpy(buf, s, n);
    buf[n] = 0;
    out = strtof(buf, nullptr);
    return true;
}

static const int MAX_DEPTH = 4; // bracket nesting on the main-loop stack

static bool unary(const char *&p, float &out, const ParamStore *params, std::string &err, int depth);
static bool expr(const char *&p, float &out, const ParamStore *params, std::string &err, int depth, int min_prec);
static bool primary(const char *&p, float &out, const ParamStore *params, std::string &err, int depth);

static bool is_alpha(char c)
{
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
}

bool named_param(const char *&p, char *name, size_t room, std::string &err)
{
    if (*p++ != '<') {
        err = "bad parameter name";
        return false;
    }
    size_t n = 0;
    while (*p && *p != '>') {
        if (*p != ' ') {
            if (n + 1 >= room) {
                err = "parameter name too long";
                return false;
            }
            name[n++] = tolower((unsigned char)*p);
        }
        p++;
    }
    name[n] = '\0';
    if (*p != '>' || n == 0) {
        err = "bad parameter name";
        return false;
    }
    p++;
    return true;
}

static float deg(float rad) { return rad * 180 / M_PI; }
static float rad(float deg) { return deg * M_PI / 180; }
static float sin_deg(float a) { return sinf(rad(a)); }
static float cos_deg(float a) { return cosf(rad(a)); }
static float tan_deg(float a) { return tanf(rad(a)); }
static float asin_deg(float a) { return deg(asinf(a)); }
static float acos_deg(float a) { return deg(acosf(a)); }

struct Fn { const char *name; float (*fn)(float); };
static const Fn FUNCTIONS[] = {
    {"ABS", fabsf}, {"SQRT", sqrtf}, {"EXP", expf}, {"LN", logf}, {"FIX", floorf}, {"FUP", ceilf}, {"ROUND", roundf},
    {"SIN", sin_deg}, {"COS", cos_deg}, {"TAN", tan_deg}, {"ASIN", asin_deg}, {"ACOS", acos_deg},
};

// FUNC[expr], ATAN[y]/[x], EXISTS[#<name>]; p is after the identifier
static bool function(const char *name, const char *&p, float &out, const ParamStore *params, std::string &err, int depth)
{
    skip_space(p);
    if (*p != '[') {
        err = std::string("unknown word ") + name;
        return false;
    }
    if (strcasecmp(name, "EXISTS") == 0) {
        p++;
        skip_space(p);
        if (*p != '#') {
            err = "EXISTS needs #<name> or #n";
            return false;
        }
        p++;
        bool found = false;
        if (*p == '<') {
            char pname[MAX_PARAM_NAME];
            if (!named_param(p, pname, sizeof(pname), err))
                return false;
            found = params != nullptr && params->has_named(pname);
        } else if (isdigit((unsigned char)*p)) {
            int n = 0;
            while (isdigit((unsigned char)*p)) n = n * 10 + (*p++ - '0');
            found = params != nullptr && params->has(n);
        } else {
            err = "EXISTS needs #<name> or #n";
            return false;
        }
        skip_space(p);
        if (*p++ != ']') {
            err = "missing ]";
            return false;
        }
        out = found ? 1 : 0;
        return true;
    }
    float a;
    if (!primary(p, a, params, err, depth)) return false; // the bracketed argument
    if (strcasecmp(name, "ATAN") == 0) {
        skip_space(p);
        if (*p++ != '/') {
            err = "ATAN needs [y]/[x]";
            return false;
        }
        float b;
        if (!primary(p, b, params, err, depth)) return false;
        out = deg(atan2f(a, b));
        return true;
    }
    for (const Fn &f : FUNCTIONS) {
        if (strcasecmp(name, f.name) == 0) {
            out = f.fn(a);
            return true;
        }
    }
    err = std::string("unknown function ") + name;
    return false;
}

static bool primary(const char *&p, float &out, const ParamStore *params, std::string &err, int depth)
{
    if (depth > MAX_DEPTH) {
        err = "expression too deep";
        return false;
    }
    skip_space(p);
    if (*p == '[') {
        p++;
        if (!expr(p, out, params, err, depth + 1, 0)) return false;
        skip_space(p);
        if (*p != ']') {
            err = "missing ]";
            return false;
        }
        p++;
        return true;
    }
    if (*p == '#') {
        p++;
        if (*p == '<') {
            char name[MAX_PARAM_NAME];
            if (!named_param(p, name, sizeof(name), err))
                return false;

            if (params == nullptr) {
                err = "no parameters";
                return false;
            }
            if (!params->get_named(name, out)) {
                // a refused read is tried again
                if (params->behind())
                    err = "not caught up";
                else
                    err = std::string("no value for parameter #<") + name + ">";

                return false;
            }
            return true;
        }
        float n;
        if (!unary(p, n, params, err, depth + 1)) return false;
        if (!(n >= 0 && n <= 99999) || n != (int)n) {
            err = "bad parameter number";
            return false;
        }
        if (params == nullptr) {
            err = "no parameters";
            return false;
        }
        if (!params->get((int)n, out)) {
            if (params->behind()) {
                err = "not caught up";
                return false;
            }
            char buf[32];
            snprintf(buf, sizeof(buf), "no value for parameter #%d", (int)n);
            err = buf;
            return false;
        }
        return true;
    }
    if (is_alpha(*p)) {
        char name[8];
        unsigned n = 0;
        while (is_alpha(*p) || is_digit(*p)) {
            if (n < sizeof(name) - 1) name[n++] = *p;
            p++;
        }
        name[n] = 0;
        return function(name, p, out, params, err, depth);
    }
    return number(p, out, err);
}

static bool unary(const char *&p, float &out, const ParamStore *params, std::string &err, int depth)
{
    bool neg = false;
    for (skip_space(p); *p == '-' || *p == '+'; skip_space(p)) neg ^= *p++ == '-';
    if (!primary(p, out, params, err, depth)) return false;
    if (neg) out = -out;
    return true;
}

// binary operators by precedence: 1 AND OR XOR, 2 EQ NE GT GE LT LE, 3 + -, 4 * / MOD, 5 **
static float op_mul(float a, float b) { return a * b; }
static float op_div(float a, float b) { return a / b; }
static float op_add(float a, float b) { return a + b; }
static float op_sub(float a, float b) { return a - b; }
static float op_eq(float a, float b) { return a == b; }
static float op_ne(float a, float b) { return a != b; }
static float op_gt(float a, float b) { return a > b; }
static float op_ge(float a, float b) { return a >= b; }
static float op_lt(float a, float b) { return a < b; }
static float op_le(float a, float b) { return a <= b; }
static float op_and(float a, float b) { return a != 0 && b != 0; }
static float op_or(float a, float b) { return a != 0 || b != 0; }
static float op_xor(float a, float b) { return (a != 0) != (b != 0); }

struct Op { const char *text; uint8_t len; uint8_t prec; float (*fn)(float, float); };
static const Op OPS[] = {
    {"**", 2, 5, powf}, {"*", 1, 4, op_mul}, {"/", 1, 4, op_div}, {"MOD", 3, 4, fmodf}, {"+", 1, 3, op_add}, {"-", 1, 3, op_sub},
    {"EQ", 2, 2, op_eq}, {"NE", 2, 2, op_ne}, {"GT", 2, 2, op_gt}, {"GE", 2, 2, op_ge}, {"LT", 2, 2, op_lt}, {"LE", 2, 2, op_le},
    {"AND", 3, 1, op_and}, {"OR", 2, 1, op_or}, {"XOR", 3, 1, op_xor},
};

static const Op *peek_op(const char *p)
{
    for (const Op &op : OPS) {
        if (strncasecmp(p, op.text, op.len) != 0) continue;
        if (is_alpha(op.text[0]) && (is_alpha(p[op.len]) || is_digit(p[op.len]))) continue; // ANDX is not AND
        return &op;
    }
    return nullptr;
}

// precedence climbing: one stack frame per bracket level and per precedence step, not per operator
static bool expr(const char *&p, float &out, const ParamStore *params, std::string &err, int depth, int min_prec)
{
    if (!unary(p, out, params, err, depth)) return false;
    for (;;) {
        skip_space(p);
        const Op *op = peek_op(p);
        if (op == nullptr || op->prec < min_prec) return true;
        p += op->len;
        float rhs;
        if (!expr(p, rhs, params, err, depth, op->prec + 1)) return false;
        if (rhs == 0 && (op->text[0] == '/' || op->text[0] == 'M')) {
            err = "division by zero";
            return false;
        }
        out = op->fn(out, rhs);
    }
}

bool operand(const char *&p, float &out, const ParamStore *params, std::string &err)
{
    return primary(p, out, params, err, 0);
}

bool eval(const char *&p, float &out, const ParamStore *params, std::string &err)
{
    if (!expr(p, out, params, err, 0, 0)) return false;
    if (!std::isfinite(out)) {
        err = "value out of range";
        return false;
    }
    return true;
}

bool assign(const char *p, ParamStore &store, std::string &err)
{
    if (*p++ != '#') {
        err = "expected #";
        return false;
    }
    char name[MAX_PARAM_NAME] = "";
    float index = 0;
    if (*p == '<') {
        if (!named_param(p, name, sizeof(name), err))
            return false;

    } else if (!unary(p, index, &store, err, 1) || index < 0 || index != (int)index) {
        if (err.empty()) err = "bad parameter number";
        return false;
    }
    skip_space(p);
    if (*p++ != '=') {
        err = "expected =";
        return false;
    }
    float v;
    if (!eval(p, v, &store, err)) return false;
    skip_space(p);
    if (*p && *p != ';' && *p != '(') {
        err = "trailing characters";
        return false;
    }
    err.clear();
    bool ok = name[0] == '\0' ? store.set((int)index, v) : store.set_named(name, v, err);
    if (!ok && err.empty()) err = "parameter is read-only";
    return ok;
}

static bool code(const char *&p, Word &w, std::string &err)
{
    skip_space(p);
    unsigned n = 0;
    if (!parse_uint(p, 9999U, n)) {
        err = "bad code";
        return false;
    }
    w.value = (float)n;
    w.has_value = true;
    if (*p != '.') return true;
    p++;
    if (!parse_uint(p, 99U, n)) {
        err = "bad subcode";
        return false;
    }
    w.subcode = (uint8_t)n;
    return true;
}

bool Line::parse(const char *p, const ParamStore *params)
{
    list.clear();
    err.clear();
    for (;;) {
        skip_space(p);
        char c = *p;
        if (c == 0 || c == ';' || c == '\r' || c == '\n') return true;
        if (c == '(') {
            int depth = 1;
            for (p++; *p && depth > 0; p++) {
                if (*p == '(') depth++;
                else if (*p == ')') depth--;
            }
            if (depth > 0) return true; // unterminated comment runs to end of line like Grbl
            continue;
        }
        if (c == '%') {
            p++;
            continue;
        }
        char letter = toupper((unsigned char)c);
        if (letter < 'A' || letter > 'Z') {
            char buf[24];
            if (c >= ' ' && c < 127) snprintf(buf, sizeof(buf), "unexpected '%c'", c);
            else snprintf(buf, sizeof(buf), "unexpected byte 0x%02X", (unsigned char)c);
            err = buf;
            return false;
        }
        p++;
        Word w{letter, 0, 0, false};
        if (letter == 'G' || letter == 'M') {
            if (!code(p, w, err)) return false;
        } else {
            skip_space(p);
            if (starts_value(*p)) {
                if (!unary(p, w.value, params, err, 0)) return false;
                w.has_value = true;
                if (!std::isfinite(w.value)) {
                    err = "value out of range";
                    return false;
                }
                skip_space(p);
                if (*p == '+' || *p == '-' || *p == '*' || *p == '/') {
                    err = "operators need brackets";
                    return false;
                }
            }
            if (letter == 'N') continue;
            for (const Word &o : list) {
                if (o.letter == letter) {
                    err = std::string("duplicate word ") + letter;
                    return false;
                }
            }
        }
        if (!list.push_back(w)) {
            err = "too many words";
            return false;
        }
    }
}

}
