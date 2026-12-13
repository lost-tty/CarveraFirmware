#pragma once

#include <cstddef>
#include <cstdint>

namespace WebJson {

// Fixed-capacity JSON writer (zero heap, auto-separators, tracks truncation).
class Buf {
public:
    Buf(char* dst, size_t cap) : p(dst), end(dst + (cap > 0 ? cap - 1 : 0)), start(dst)
    {
        if (cap > 0) *p = '\0';
    }

    void raw(const char* s);
    void ch(char c);
    void fmt(const char* format, ...) __attribute__((format(printf, 2, 3)));
    void str(const char* s);
    void flt(float v, const char* format = "%g");

    // Object helpers (automatic leading comma inside `{...}`).
    void obj() { ch('{'); sep = false; }
    void end_obj() { ch('}'); sep = true; }
    void key(const char* k);
    void kv(const char* k, const char* s) { key(k); str(s); }
    void kv(const char* k, int v)         { key(k); fmt("%d", v); }
    void kv(const char* k, unsigned v)    { key(k); fmt("%u", v); }
    void kv(const char* k, bool v)        { key(k); raw(v ? "true" : "false"); }
    void kv(const char* k, float v, const char* f = "%g") { key(k); flt(v, f); }
    void arr(const char* k, const float* v, size_t n, const char* f);

    size_t len() const { return (size_t)(p - start); }
    bool overflow() const { return trunc; }

private:
    char* p;
    char* end;
    char* start;
    bool trunc = false;
    bool sep = false;
};

// True if this Frame type is formatted as JSON for WebSocket clients.
bool is_ws_json(uint8_t type);

// Format a WebSocket telemetry frame as JSON into dst[cap].
// Returns length written, or 0 on overflow / unknown type.
size_t format_ws(uint8_t type, char* dst, size_t cap);

} // namespace WebJson
