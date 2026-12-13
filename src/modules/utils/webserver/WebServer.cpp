#include "WebServer.h"
#include "WebJson.h"
#include "PlayerTask.h"
#include "WifiProvider.h"
#include "ConfigTable.h"
#include "ConfigStore.h"
#include "libs/MachineTelemetry.h"
#include "libs/checksumm.h"
#include "libs/StreamOutputPool.h"
#include "libs/Logging.h"
#include "libs/Frame.h"
#include "libs/SharedBuffer.h"
#include "modules/utils/simpleshell/FileTransfer.h"
#include "libs/StreamOutput.h"
#include "libs/Watchdog.h"
#include "modules/communication/ConsoleWatch.h"
#include "utils.h"
#include "Program.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#define WEBSERVER_CONFIG(X) \
    X(int, port, "port", 80)
CONFIG_STRUCT(WebServerConfig, WEBSERVER_CONFIG);
CONFIG_KEYS(webserver_config_keys, WebServerConfig, WEBSERVER_CONFIG);
CONFIG_GROUPS(web_server_config_groups,
    CFG_GROUP("webserver", webserver_config_keys, WebServerConfig, nullptr));

extern const char _binary_web_cpio_start[], _binary_web_cpio_end[];

namespace {
    // RFC 6455 handshake: SHA-1 + Base64 of (key + GUID), zero heap
    void sha1_ws_accept(const char* key, char out[29])
    {
        static const char guid[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
        uint8_t msg[128] = {};
        size_t klen = strlen(key);
        if (klen > 60) klen = 60;
        memcpy(msg, key, klen);
        memcpy(msg + klen, guid, 36);
        size_t len = klen + 36;
        msg[len] = 0x80;
        size_t blocks = (len + 9 <= 64) ? 1 : 2;
        uint64_t bits = (uint64_t)len * 8;
        for (int i = 0; i < 8; i++)
            msg[blocks * 64 - 1 - i] = (uint8_t)(bits >> (i * 8));

        uint32_t h0 = 0x67452301, h1 = 0xEFCDAB89, h2 = 0x98BADCFE, h3 = 0x10325476, h4 = 0xC3D2E1F0;
        auto rol = [](uint32_t v, int n) { return (v << n) | (v >> (32 - n)); };
        for (size_t blk = 0; blk < blocks; blk++) {
            uint32_t w[80];
            const uint8_t* p = msg + blk * 64;
            for (int i = 0; i < 16; i++)
                w[i] = ((uint32_t)p[i * 4] << 24) | ((uint32_t)p[i * 4 + 1] << 16)
                       | ((uint32_t)p[i * 4 + 2] << 8) | p[i * 4 + 3];
            for (int i = 16; i < 80; i++)
                w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);

            uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
            for (int i = 0; i < 80; i++) {
                uint32_t f, k;
                if (i < 20)      { f = (b & c) | ((~b) & d); k = 0x5A827999; }
                else if (i < 40) { f = b ^ c ^ d;            k = 0x6ED9EBA1; }
                else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
                else             { f = b ^ c ^ d;            k = 0xCA62C1D6; }
                uint32_t t = rol(a, 5) + f + e + k + w[i];
                e = d; d = c; c = rol(b, 30); b = a; a = t;
            }
            h0 += a; h1 += b; h2 += c; h3 += d; h4 += e;
        }
        uint8_t dig[20];
        uint32_t hs[5] = { h0, h1, h2, h3, h4 };
        for (int i = 0; i < 5; i++) {
            dig[i * 4]     = (uint8_t)(hs[i] >> 24);
            dig[i * 4 + 1] = (uint8_t)(hs[i] >> 16);
            dig[i * 4 + 2] = (uint8_t)(hs[i] >> 8);
            dig[i * 4 + 3] = (uint8_t)hs[i];
        }
        static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        int j = 0;
        for (int i = 0; i < 20; i += 3) {
            uint32_t v = ((uint32_t)dig[i] << 16)
                       | (i + 1 < 20 ? ((uint32_t)dig[i + 1] << 8) : 0)
                       | (i + 2 < 20 ? dig[i + 2] : 0);
            out[j++] = b64[(v >> 18) & 63];
            out[j++] = b64[(v >> 12) & 63];
            out[j++] = (i + 1 < 20) ? b64[(v >> 6) & 63] : '=';
            out[j++] = (i + 2 < 20) ? b64[v & 63] : '=';
        }
        out[j] = 0;
    }

    // SVR4 "newc" cpio lookup in the embedded web.cpio flash archive
    uint32_t hex8(const char* s)
    {
        uint32_t v = 0;
        for (int i = 0; i < 8; i++) {
            char c = s[i];
            uint32_t d = (c >= '0' && c <= '9') ? c - '0'
                       : (c >= 'a' && c <= 'f') ? c - 'a' + 10
                       : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : 0;
            v = (v << 4) | d;
        }
        return v;
    }

    uint32_t flash_asset_mtime()
    {
        const char* p = _binary_web_cpio_start;
        if (p + 110 <= _binary_web_cpio_end && memcmp(p, "070701", 6) == 0)
            return hex8(p + 46);
        return 0;
    }

    // Look up an entry in /sd/web.cpio if it exists and is strictly newer than min_mtime.
    // On hit, returns an open fd positioned for FdSource::start(fd, size, offset).
    int find_sd_asset(const char* want, uint32_t min_mtime, size_t& offset, size_t& size,
                      uint32_t& mtime)
    {
        int fd = open("/sd/web.cpio", O_RDONLY);
        if (fd < 0)
            return -1;
        off_t pos = 0;
        char hdr[110];
        char name[WEB_PATH_MAX + 8];
        bool checked_mtime = false;
        while (::read(fd, hdr, sizeof(hdr)) == (ssize_t)sizeof(hdr)) {
            if (memcmp(hdr, "070701", 6) != 0)
                break;
            uint32_t mt = hex8(hdr + 46);
            uint32_t fsize = hex8(hdr + 54);
            uint32_t nsize = hex8(hdr + 94);
            if (!checked_mtime) {
                checked_mtime = true;
                if (mt <= min_mtime)
                    break;
            }
            if (nsize == 0 || nsize >= sizeof(name))
                break;
            if (::read(fd, name, nsize) != (ssize_t)nsize)
                break;
            name[nsize - 1] = 0;
            if (strcmp(name, "TRAILER!!!") == 0)
                break;
            off_t body = pos + 110 + (off_t)nsize;
            body += (4 - (body & 3)) & 3;
            if (strcmp(name, want) == 0) {
                offset = (size_t)body;
                size = fsize;
                mtime = mt;
                return fd;
            }
            pos = body + (off_t)fsize;
            pos += (4 - (pos & 3)) & 3;
            if (::lseek(fd, pos, SEEK_SET) != pos)
                break;
        }
        close(fd);
        return -1;
    }

    bool find_asset(const char* want, const uint8_t*& data, size_t& size)
    {
        const char* p = _binary_web_cpio_start;
        const char* end = _binary_web_cpio_end;
        while (p + 110 <= end && memcmp(p, "070701", 6) == 0) {
            uint32_t fsize = hex8(p + 54);
            uint32_t nsize = hex8(p + 94);
            const char* name = p + 110;
            if (name + nsize > end || nsize == 0)
                return false;
            if (strcmp(name, "TRAILER!!!") == 0)
                return false;
            const char* body = name + nsize;
            body += (4 - ((body - _binary_web_cpio_start) & 3)) & 3;
            if (body + fsize > end)
                return false;
            if (strcmp(name, want) == 0) {
                data = (const uint8_t*)body;
                size = fsize;
                return true;
            }
            p = body + fsize;
            p += (4 - ((p - _binary_web_cpio_start) & 3)) & 3;
        }
        return false;
    }

    size_t ws_frame(uint8_t* dst, uint8_t opcode, const void* payload, size_t len)
    {
        size_t h = 0;
        dst[h++] = 0x80 | (opcode & 0x0F);
        if (len < 126) {
            dst[h++] = (uint8_t)len;
        } else {
            dst[h++] = 126;
            dst[h++] = (uint8_t)(len >> 8);
            dst[h++] = (uint8_t)len;
        }
        if (len > 0)
            memmove(dst + h, payload, len);
        return h + len;
    }

    const TickType_t REQUEST_MS = pdMS_TO_TICKS(10000);     // a request's head, from its first byte
    const TickType_t UPLOAD_MS = pdMS_TO_TICKS(10000);      // an upload's silence
    const TickType_t LINGER_MS = pdMS_TO_TICKS(2000);       // a reply handed to the module, then the client
                                             // is dropped if it has not closed
    const size_t LIST_LINE = 300;            // the longest entry line, NAME_MAX and the numbers
    const size_t BODY_MAX = WEB_LINE_MAX - 1;
    const char* const CORS = "Access-Control-Allow-Origin: *\r\n";

    const char* reason(int code)
    {
        switch (code) {
            case 200: return "OK";
            case 201: return "Created";
            case 202: return "Accepted";
            case 400: return "Bad Request";
            case 403: return "Forbidden";
            case 404: return "Not Found";
            case 405: return "Method Not Allowed";
            case 408: return "Request Timeout";
            case 409: return "Conflict";
            case 411: return "Length Required";
            case 413: return "Payload Too Large";
            case 500: return "Internal Server Error";
            case 503: return "Service Unavailable";
            case 507: return "Insufficient Storage";
        }
        return "Error";
    }

    // What a file call's errno tells the client: 4xx when its request is what has to change,
    // 503 when a retry may do, 500 for the card. A missing parent is 409 on a PUT, so the
    // client can tell it from a wrong file name, 404 otherwise.
    int errno_code(int err, bool creating, const char*& why)
    {
        switch (err) {
            case ENOENT:
            case ENOTDIR:
                why = creating ? "no such directory" : "no such file";
                return creating ? 409 : 404;

            case ENOSPC:        why = "card full"; return 507;
            case EROFS:         why = "card write-protected"; return 403;
            case EACCES:
            case EPERM:         why = "access denied"; return 403;
            case EINVAL:
            case ENAMETOOLONG:  why = "bad name"; return 400;
            case EEXIST:        why = "exists"; return 409;
            case EISDIR:        why = "is a directory"; return 409;
            case EBUSY:         why = "busy"; return 409;
            case EXDEV:         why = "not on one card"; return 409;
            case ENODEV:        why = "no card"; return 503;
            case ENOMEM:        why = "out of memory"; return 503;
            case EMFILE:        why = "too many open files"; return 503;
        }
        why = "card error";
        return 500;
    }

    // length < 0: chunked
    bool write_head(WifiLink* link, WebPeer* p, int code, const char* type, long length,
                    const char* extra)
    {
        char h[WEB_RING];
        int n = snprintf(h, sizeof(h), "HTTP/1.1 %d %s\r\nConnection: close\r\n%sContent-Type: %s\r\n",
                         code, reason(code), CORS, type);
        if (length >= 0)
            n += snprintf(h + n, sizeof(h) - n, "Content-Length: %ld\r\n", length);
        else
            n += snprintf(h + n, sizeof(h) - n, "Transfer-Encoding: chunked\r\n");

        if (extra != nullptr)
            n += snprintf(h + n, sizeof(h) - n, "%s", extra);

        n += snprintf(h + n, sizeof(h) - n, "\r\n");
        n = std::min<int>(n, sizeof(h) - 1);
        return link->write(p, (const uint8_t*)h, n) == n;
    }

    // a Makera frame, as Gather and the broadcast pool hand them to puts(): its type and
    // payload, or false for plain text
    bool unwrap(const uint8_t* b, size_t n, uint8_t& type, const uint8_t*& payload,
                size_t& len)
    {
        if (n < Frame::OVERHEAD || b[0] != (Frame::HEADER >> 8) || b[1] != (Frame::HEADER & 0xFF))
            return false;

        type = b[4];
        payload = b + Frame::PAYLOAD_AT;
        len = (size_t)(b[2] << 8 | b[3]) - 3;
        return len + Frame::OVERHEAD <= n;
    }

    const char* event_name(uint8_t type, char tmp[9])
    {
        switch (type) {
            case Frame::STATUS: return "status";
            case Frame::DIAG: return "diag";
            case Frame::LOAD_INFO: return "load";
            case Frame::LOAD_FINISH: return "load-end";
            case Frame::LOAD_ERROR: return "load-error";
            case Frame::JOB: return "job";
            case Frame::MODAL: return "modal";
            case Frame::ATC: return "atc";
            case Frame::MSG: return "msg";
            case Frame::INFO: return "info";
        }
        snprintf(tmp, 9, "frame-%02x", type);
        return tmp;
    }

    // the payload's lines without their line ends, one call per line
    template <typename F>
    void each_line(const uint8_t* p, size_t len, F f)
    {
        while (len > 0) {
            const uint8_t* nl = (const uint8_t*)memchr(p, '\n', len);
            size_t n = nl == nullptr ? len : (size_t)(nl - p);
            size_t line = n;
            if (line > 0 && p[line - 1] == '\r')
                line--;

            f(p, line);
            if (nl == nullptr)
                return;

            p += n + 1;
            len -= n + 1;
        }
    }

    // A chunked text body written straight into the peer's ring: a table command's output
    // frame by frame, the first frame picking the status, or a listing line by line. A write
    // the link gives up on ends the reply; the rest is dropped without waiting.
    class WebReply : public FrameStream {
    public:
        WebReply(WifiLink* link, WebPeer* p) : link(link), p(p) {}

        void begin(int code, const char* type = "text/plain")
        {
            started = true;
            failed = !write_head(link, p, code, type, -1, nullptr);
        }

        void send(uint8_t type, const void* payload, size_t len) override
        {
            if (failed)
                return;

            if (!started) {
                begin(type == Frame::LOAD_ERROR ? 404
                      : type == Frame::INFO && len >= 6 && memcmp(payload, "error:", 6) == 0
                            ? 400 : 200);
            }
            if (failed || type == Frame::LOAD_FINISH || type == Frame::LOAD_ERROR)
                return;

            chunk((const uint8_t*)payload, len);
        }

        void end()
        {
            if (!started)
                begin(200);

            if (!failed)
                put((const uint8_t*)"0\r\n\r\n", 5);
        }

        bool ok() const { return !failed; }

        void chunk(const uint8_t* b, size_t n)
        {
            if (n == 0)
                return;

            char size[12];
            int k = snprintf(size, sizeof(size), "%x\r\n", (unsigned)n);
            put((const uint8_t*)size, k);
            while (n > 0 && !failed) {
                size_t piece = std::min<size_t>(n, WEB_RING);
                put(b, piece);
                b += piece;
                n -= piece;
            }
            put((const uint8_t*)"\r\n", 2);
        }

    private:
        void put(const uint8_t* b, size_t n)
        {
            if (!failed && link->write(p, b, n) != (int)n)
                failed = true;
        }

        WifiLink* link;
        WebPeer* p;
        bool started = false;
        bool failed = false;
    };

    void part_name(char out[WEB_PATH_MAX + 8], const char* path)
    {
        snprintf(out, WEB_PATH_MAX + 8, "%s.part", path);
    }

    // the md5 and the packed copy a console transfer keeps beside a file under gcodes/
    void remove_sidecars(const char* path)
    {
        const char* g = strstr(path, "/gcodes/");
        if (g == nullptr)
            return;

        char side[WEB_PATH_MAX + 16];
        snprintf(side, sizeof(side), "/sd/gcodes/.md5/%s", g + 8);
        remove(side);
        snprintf(side, sizeof(side), "/sd/gcodes/.lz/%s", g + 8);
        remove(side);
    }

    bool being_played(const char* path)
    {
        Program::Guard g;
        return program.playing() && strcasecmp(program.job_name(), path) == 0;
    }

    bool drained(const WebPeer& p)
    {
        return p.tx.queued == 0 && p.tx.source == nullptr;
    }
}

void WebConsole::attach(WebServer* owner)
{
    this->owner = owner;
    lock = xSemaphoreCreateMutexStatic(&lock_store);
}

int FrameStream::puts(const char* s, int size)
{
    size_t n = size == 0 ? strlen(s) : size;
    uint8_t type;
    const uint8_t* payload;
    size_t len;
    if (unwrap((const uint8_t*)s, n, type, payload, len))
        send(type, payload, len);
    else
        send(Frame::INFO, s, n);

    return n;
}

// One SSE record for the frame: "event: <type>", a "data: " line per payload line, an
// empty line. Its length is summed first and the record skipped whole when the ring has no
// room for it, so the main loop never waits on the listener and a status update is lost
// rather than torn; skipped info records are counted and told as "event: lost". The pieces
// are several writes, so a record from another task while one is under way is skipped too.
void WebConsole::write(uint8_t type, const void* payload, size_t len, bool wait)
{
    if (xSemaphoreTake(lock, wait ? pdMS_TO_TICKS(WIFI_TX_STUCK_MS) : 0) != pdTRUE) {
        if (type == Frame::INFO)
            lost.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    int n_ws = 0, n_sse = 0;
    WebPeer* ws_peers[WEB_PEERS];
    WebPeer* sse_peers[WEB_PEERS];
    for (int i = 0; i < WEB_PEERS; i++) {
        WebPeer* p = owner->peer(i);
        if (p->state == WebPeer::WS) ws_peers[n_ws++] = p;
        else if (p->state == WebPeer::STREAM) sse_peers[n_sse++] = p;
    }
    if (n_ws == 0 && n_sse == 0) {
        xSemaphoreGive(lock);
        return;
    }
    WifiLink* link = owner->wifi_link();
    // wait == true uses WifiLink::write()'s tx_room semaphore (bounded by WIFI_TX_STUCK_MS);
    // wait == false checks room upfront so broadcasts/status never block.
    auto try_write = [&](WebPeer* p, WebPeer::State want, const uint8_t* data, size_t n) -> bool {
        if (p->state != want) return false;
        if (!wait && n > link->room()) return false;
        watchdog.alive();
        return link->write(p, data, n) == (int)n;
    };
    char tmp[9];
    const char* name = event_name(type, tmp);
    const uint8_t* b = (const uint8_t*)payload;
    uint32_t lost_now = lost.load(std::memory_order_relaxed);
    bool sent_lost = false;
    bool missed = false;
    bool throttle_status = (type == Frame::STATUS);
    static constexpr uint32_t SNAPSHOT_BACKLOG = 384;

    if (n_ws > 0) {
        uint8_t lf[32];
        size_t lfn = 0;
        if (lost_now != 0) {
            char lbuf[24];
            int ll = snprintf(lbuf, sizeof(lbuf), "lost\n%lu", (unsigned long)lost_now);
            if (ll > 0) lfn = ws_frame(lf, 0x1, lbuf, (size_t)ll);
        }
        auto emit_ws = [&](const char* ev, size_t dlen, bool throttle, bool count_miss) {
            size_t el = strlen(ev);
            char* dst = (char*)(record + 4);
            memcpy(dst, ev, el); dst[el] = '\n';
            size_t fl = ws_frame(record, 0x1, dst, el + 1 + dlen);
            for (int i = 0; i < n_ws; i++) {
                WebPeer* p = ws_peers[i];
                if (throttle && p->tx.queued > SNAPSHOT_BACKLOG) continue;
                if (lfn != 0 && try_write(p, WebPeer::WS, lf, lfn)) sent_lost = true;
                if (!try_write(p, WebPeer::WS, record, fl) && count_miss) missed = true;
            }
            if (sent_lost) lfn = 0;
        };
        auto push_ws = [&](const char* ev, const void* data, size_t dlen, bool throttle, bool count_miss) {
            size_t el = strlen(ev);
            if (el + 1 + dlen + 4 > sizeof(record)) { if (count_miss) missed = true; return; }
            if (dlen > 0) memcpy(record + 4 + el + 1, data, dlen);
            emit_ws(ev, dlen, throttle, count_miss);
        };

        if (WebJson::is_ws_json(type)) {
            size_t el = strlen(name);
            if (4 + el + 1 < sizeof(record)) {
                size_t jlen = WebJson::format_ws(type, (char*)(record + 4 + el + 1), sizeof(record) - 4 - el - 1);
                if (jlen > 0) emit_ws(name, jlen, throttle_status, true);
                else missed = true;
            }
        } else {
            push_ws(name, b, len, throttle_status, true);
        }

        if (type == Frame::STATUS) {
            MachineTelemetry::ProbeResult pr;
            MachineTelemetry::get_probe_result(pr);
            if (pr.seq != probe_seq && pr.seq != 0) {
                probe_seq = pr.seq;
                if (pr.ok) {
                    char pb[96];
                    WebJson::Buf jb(pb, sizeof(pb));
                    jb.obj();
                    jb.kv("x", pr.x, "%.3f"); jb.kv("y", pr.y, "%.3f"); jb.kv("z", pr.z, "%.3f");
                    jb.kv("seq", (unsigned)pr.seq);
                    jb.end_obj();
                    if (!jb.overflow()) push_ws("probe", pb, jb.len(), false, false);
                }
            }
        } else if (type == Frame::INFO) {
            each_line(b, len, [&](const uint8_t* ln, size_t n) {
                if (n > 6 && strncasecmp((const char*)ln, "error:", 6) == 0) {
                    const char* s = (const char*)ln + 6;
                    size_t r = n - 6;
                    while (r > 0 && *s == ' ') { s++; r--; }
                    if (r > 0) push_ws("err", s, r, false, false);
                }
            });
        }
    }

    if (n_sse > 0) {
        size_t need = 7 + strlen(name) + 1 + 1;
        each_line(b, len, [&](const uint8_t*, size_t n) { need += 6 + n + 1; });
        char lost_rec[32];
        int lost_len = 0;
        if (lost_now != 0) {
            lost_len = snprintf(lost_rec, sizeof(lost_rec), "event: lost\ndata: %lu\n\n",
                                (unsigned long)lost_now);
            need += lost_len;
        }
        if (need <= sizeof(record)) {
            uint8_t* w = record;
            if (lost_len != 0) {
                memcpy(w, lost_rec, lost_len);
                w += lost_len;
            }
            w += snprintf((char*)w, sizeof(record) - (w - record), "event: %s\n", name);
            each_line(b, len, [&](const uint8_t* s, size_t n) {
                memcpy(w, "data: ", 6);
                w += 6;
                memcpy(w, s, n);
                w += n;
                *w++ = '\n';
            });
            *w++ = '\n';
            size_t total = w - record;
            for (int i = 0; i < n_sse; i++) {
                if (throttle_status && sse_peers[i]->tx.queued > SNAPSHOT_BACKLOG)
                    continue;
                if (try_write(sse_peers[i], WebPeer::STREAM, record, total)) {
                    if (lost_len != 0) sent_lost = true;
                } else {
                    missed = true;
                }
            }
        } else {
            missed = true;
        }
    }

    if (sent_lost)
        lost.fetch_sub(lost_now, std::memory_order_relaxed);
    if (missed && type == Frame::INFO)
        lost.fetch_add(1, std::memory_order_relaxed);
    xSemaphoreGive(lock);
}

WebServer::WebServer(WifiProvider* wifi) : wifi(wifi)
{
    console.attach(this);
}

void WebServer::on_module_loaded()
{
    uint16_t port = ConfigTable::config<WebServerConfig>(web_server_config_groups).port;
    wifi->add_http(this, port, WEB_PEERS);
}

void WebServer::attach(WifiLink* link, uint8_t link_no)
{
    this->link = link;
    this->link_no = link_no;
}

SharedBuffer& WebServer::shared()
{
    return file_transfer.shared;
}

int WebServer::stream_count() const
{
    int n = 0;
    for (const WebPeer& p : peers) {
        if (p.state == WebPeer::STREAM || p.state == WebPeer::WS)
            n++;
    }
    return n;
}

WebPeer* WebServer::peer_for(const uint8_t ip[4], uint16_t port)
{
    WebPeer* free_slot = nullptr;
    for (WebPeer& p : peers) {
        if (!p.live()) {
            if (free_slot == nullptr)
                free_slot = &p;

            continue;
        }
        if (p.is(ip, port))
            return &p;
    }
    if (free_slot == nullptr) {
        // a new connection within the module's limit: a peer still lingering for its
        // client's close is done with
        for (WebPeer& p : peers) {
            if (p.state == WebPeer::DONE && drained(p)) {
                release(&p);
                free_slot = &p;
                break;
            }
        }
    }
    if (free_slot == nullptr)
        return nullptr;

    WebPeer& p = *free_slot;
    // what still waits in the slot's ring went to its last client
    link->forget(&p);
    p.who = Endpoint(ip, port);
    p.link = link_no;
    p.rx_bytes = p.tx_bytes = 0;
    p.state = WebPeer::REQUEST;
    p.method = WebPeer::NONE;
    p.have_length = p.expect_continue = p.line_over = p.attached = false;
    p.fresh = true;
    p.line_len = p.query = p.ws_stage = p.ws_opcode = 0;
    p.ws_len = p.ws_got = 0;
    p.content_length = p.seen = 0;
    p.dropped_seen = p.tx.dropped;
    p.gen_seen = p.tx.gen;
    p.fd = -1;
    p.path[0] = 0;
    p.path[4] = 0;
    p.since = xTaskGetTickCount();
    return &p;
}

// Request and header lines are read here, then a POST's body; an upload's body is the
// sink's from the byte after the empty line, what this buffer still holds of it first
// (WifiLink::attach). A request's head has REQUEST_MS from the connection, however slowly it
// comes.
bool WebServer::take(WifiRxBuf& b)
{
    WebPeer* p = peer_for(b.ip, b.port);
    if (p == nullptr) {
        b.off = b.len;
        return true;
    }
    p->fresh = true;
    while (b.off < b.len) {
        if (p->state == WebPeer::WS) {
            take_ws(p, b.data[b.off++]);
            p->rx_bytes = p->rx_bytes + 1;
            if (p->state != WebPeer::WS) {
                b.off = b.len;
                return true;
            }
            continue;
        }
        if (p->state == WebPeer::BODY) {
            p->line[p->line_len++] = b.data[b.off++];
            p->rx_bytes = p->rx_bytes + 1;
            if (p->line_len == p->content_length)
                on_body(p);

            continue;
        }
        if (p->state != WebPeer::REQUEST && p->state != WebPeer::HEADERS) {
            // a reply under way or sent: the client's further bytes are ignored
            b.off = b.len;
            return true;
        }
        uint8_t c = b.data[b.off++];
        p->rx_bytes = p->rx_bytes + 1;
        if (c != '\n') {
            if (p->line_len < WEB_LINE_MAX - 1)
                p->line[p->line_len++] = c;
            else
                p->line_over = true;

            continue;
        }
        on_line(p);
        if (p->state == WebPeer::UPLOAD)
            return false;
    }
    return true;
}

// The sink goes on the link after the receive loop, never inside it: attach() releases the
// head buffer, and a release after it would drop whatever the task received meanwhile.
void WebServer::attach_upload(WebPeer* p)
{
    p->attached = link->attach(p, &p->up);
    if (p->attached)
        return;

    close(p->fd);
    p->fd = -1;
    char part[WEB_PATH_MAX + 8];
    part_name(part, p->path);
    remove(part);
    fail(p, 503);
    if (WifiRxBuf* b = link->rx_head()) {
        if (b->link == p->link && p->is(b->ip, b->port)) {
            b->off = b->len;
            link->rx_release();
        }
    }
}

void WebServer::on_line(WebPeer* p)
{
    if (p->line_len > 0 && p->line[p->line_len - 1] == '\r')
        p->line_len--;

    p->line[p->line_len] = 0;
    bool over = p->line_over;
    p->line_len = 0;
    p->line_over = false;

    if (p->state == WebPeer::REQUEST) {
        if (p->line[0] == 0)
            return;

        if (over || !parse_request(p)) {
            fail(p, 400);
        } else {
            if (strcmp(p->path, "/ws") == 0)
                p->path[4] = 0;
            p->state = WebPeer::HEADERS;
        }

        return;
    }

    if (p->line[0] == 0) {
        dispatch(p);
        return;
    }
    if (over)
        return;

    if (strncasecmp(p->line, "content-length:", 15) == 0) {
        char* digits = p->line + 15;
        while (*digits == ' ')
            digits++;

        if (!isdigit((unsigned char)*digits)) {
            fail(p, 400);
            return;
        }
        char* end;
        errno = 0;
        unsigned long v = strtoul(digits, &end, 10);
        while (*end == ' ')
            end++;

        if (end == digits || *end != 0 || errno == ERANGE) {
            fail(p, 400);
            return;
        }
        p->content_length = v;
        p->have_length = true;
    } else if (strncasecmp(p->line, "expect:", 7) == 0) {
        const char* val = p->line + 7;
        while (*val == ' ')
            val++;

        p->expect_continue = strncasecmp(val, "100-continue", 12) == 0;
    } else if (strncasecmp(p->line, "sec-websocket-key:", 18) == 0 && strcmp(p->path, "/ws") == 0) {
        const char* val = p->line + 18;
        while (*val == ' ')
            val++;

        char* dst = p->path + 4;
        size_t k = 0;
        while (val[k] != 0 && val[k] != ' ' && k < 31) {
            dst[k] = val[k];
            k++;
        }
        dst[k] = 0;
    }
}

// "METHOD target HTTP/x.y"; the target's path, percent-decoded, and after its NUL the
// query, a GET command's arguments
bool WebServer::parse_request(WebPeer* p)
{
    char* method = p->line;
    char* target = strchr(method, ' ');
    if (target == nullptr)
        return false;

    *target++ = 0;
    char* version = strchr(target, ' ');
    if (version == nullptr || strncmp(version + 1, "HTTP/", 5) != 0)
        return false;

    *version = 0;
    if (strcmp(method, "GET") == 0)
        p->method = WebPeer::GET;
    else if (strcmp(method, "POST") == 0)
        p->method = WebPeer::POST;
    else if (strcmp(method, "PUT") == 0)
        p->method = WebPeer::PUT;
    else if (strcmp(method, "DELETE") == 0)
        p->method = WebPeer::DELETE_;
    else
        p->method = WebPeer::OTHER;

    if (target[0] != '/')
        return false;

    size_t n = 0;
    for (const char* s = target; *s != 0; s++) {
        char c = *s;
        if (c == '?' && p->query == 0) {
            c = 0;
            p->query = n + 1;
        } else if (c == '%') {
            if (!isxdigit((unsigned char)s[1]) || !isxdigit((unsigned char)s[2]))
                return false;

            char hex[3] = { s[1], s[2], 0 };
            c = (char)strtoul(hex, nullptr, 16);
            if (c == 0)
                return false;

            s += 2;
        } else if (c == '+' && p->query != 0) {
            c = ' ';
        }
        if ((c != 0 && (unsigned char)c < 0x20) || n >= WEB_PATH_MAX - 1)
            return false;

        p->path[n++] = c;
    }
    p->path[n] = 0;
    if (p->query == n + 1)
        p->query = 0;

    return strstr(p->path, "..") == nullptr && strchr(p->path, '\\') == nullptr
           && strstr(p->path, "//") == nullptr;
}

void WebServer::dispatch(WebPeer* p)
{
    if (p->method == WebPeer::OTHER || p->method == WebPeer::NONE) {
        fail(p, 405);
        return;
    }
    const char* path = p->path;
    if (strcmp(path, "/ws") == 0) {
        if (p->method == WebPeer::GET)
            begin_ws(p);
        else
            fail(p, 405);
    } else if (strcmp(path, "/events") == 0) {
        if (p->method == WebPeer::GET)
            begin_stream(p);
        else
            fail(p, 405);
    } else if (strcmp(path, "/cmd") == 0) {
        if (p->method == WebPeer::POST)
            want_body(p);
        else
            fail(p, 405);
    } else if (strncmp(path, "/cmd/", 5) == 0) {
        // a GET runs a command the table marks as a query, its arguments the query string;
        // a SHELL command is not here at all, /fs is its way
        SimpleShell::Access access;
        if (!simpleshell.find(path + 5, access) || access == SimpleShell::SHELL)
            fail(p, 404);
        else if (p->method == WebPeer::POST)
            want_body(p);
        else if (p->method != WebPeer::GET || access != SimpleShell::QUERY)
            fail(p, 405);
        else
            run_command(p, path + 5, p->query != 0 ? path + p->query : "");
    } else if (strcmp(path, "/fs") == 0 || strncmp(path, "/fs/", 4) == 0) {
        dispatch_fs(p);
    } else if (strcmp(path, "/config") == 0 || strncmp(path, "/config/", 8) == 0) {
        dispatch_config(p);
    } else if (strncmp(path, "/api/", 5) == 0) {
        dispatch_api(p);
    } else if (strcmp(path, "/update") == 0) {
        if (p->method != WebPeer::POST) {
            fail(p, 405);
        } else if (!p->have_length || p->content_length == 0) {
            fail(p, 411);
        } else if (being_played("/sd/firmware.bin") || path_busy(p, "/sd/firmware.bin")) {
            fail(p, 409, "busy");
        } else {
            strcpy(p->path, "/sd/firmware.bin");
            put_file(p);
        }
    } else if (p->method == WebPeer::GET && get_asset(p)) {
        // served from flash web.cpio
    } else {
        fail(p, 404);
    }
}

void WebServer::begin_ws(WebPeer* p)
{
    const char* ws_key = p->path + 4;
    if (ws_key[0] == 0) {
        fail(p, 400);
        return;
    }
    if (stream_count() >= WEB_STREAMS) {
        fail(p, 503);
        return;
    }
    char accept[29];
    sha1_ws_accept(ws_key, accept);
    char resp[160];
    int n = snprintf(resp, sizeof(resp),
                     "HTTP/1.1 101 Switching Protocols\r\n"
                     "Upgrade: websocket\r\n"
                     "Connection: Upgrade\r\n"
                     "Sec-WebSocket-Accept: %s\r\n\r\n",
                     accept);
    if (n <= 0 || link->write(p, (const uint8_t*)resp, (size_t)n) == 0) {
        release(p);
        return;
    }
    p->state = WebPeer::WS;
    p->ws_stage = 0;
    p->since = xTaskGetTickCount();
    console_bus.append_stream(&console);
    console_watch.add(&console);
}

void WebServer::take_ws(WebPeer* p, uint8_t c)
{
    auto finish = [&]() {
        uint8_t op = p->ws_opcode;
        uint16_t len = p->ws_len;
        p->ws_stage = 0;
        if (op == 0x8) {
            uint8_t bye[2] = { 0x88, 0x00 };
            link->write(p, bye, 2);
            release(p);
            printk("ws close: client\n");
        } else if (op == 0x9) {
            uint8_t pong[WEB_LINE_MAX + 4];
            size_t n = ws_frame(pong, 0xA, p->line, len);
            link->write(p, pong, n);
        } else if (op == 0x1 && len > 0) {
            p->line[len] = 0;
            SimpleShell::run(std::string(p->line, len), &cmd_console);
        }
    };

    switch (p->ws_stage) {
        case 0:
            p->ws_opcode = c & 0x0F;
            if ((c & 0x80) == 0) {
                release(p);
                return;
            }
            p->ws_stage = 1;
            break;
        case 1: {
            if ((c & 0x80) == 0) {
                // RFC 6455 requires client frames to be masked
                release(p);
                return;
            }
            uint8_t len7 = c & 0x7F;
            if (len7 == 127) {
                release(p);
                return;
            }
            if (len7 == 126) {
                p->ws_len = 0;
                p->ws_stage = 2;
            } else {
                p->ws_len = len7;
                if (p->ws_len >= WEB_LINE_MAX) {
                    release(p);
                    return;
                }
                p->ws_stage = 4;
            }
            break;
        }
        case 2:
            p->ws_len = (uint16_t)c << 8;
            p->ws_stage = 3;
            break;
        case 3:
            p->ws_len |= c;
            if (p->ws_len >= WEB_LINE_MAX) {
                release(p);
                return;
            }
            p->ws_stage = 4;
            break;
        case 4:
        case 5:
        case 6:
        case 7:
            p->ws_mask[p->ws_stage - 4] = c;
            p->ws_stage++;
            if (p->ws_stage == 8) {
                p->ws_got = 0;
                if (p->ws_len == 0)
                    finish();
            }
            break;
        case 8:
            p->line[p->ws_got] = (char)(c ^ p->ws_mask[p->ws_got & 3]);
            p->ws_got++;
            if (p->ws_got == p->ws_len)
                finish();
            break;
    }
}

bool WebServer::get_asset(WebPeer* p)
{
    const char* req = strcmp(p->path, "/") == 0 ? "index.html" : p->path + 1;
    char gz[WEB_PATH_MAX + 4];
    int n = snprintf(gz, sizeof(gz), "%s.gz", req);
    if (n <= 0 || (size_t)n >= sizeof(gz))
        return false;

    const uint8_t* data = nullptr;
    size_t size = 0;
    size_t sd_off = 0;
    uint32_t mtime = flash_asset_mtime();
    int sd_fd = find_sd_asset(gz, mtime, sd_off, size, mtime);
    if (sd_fd < 0 && !find_asset(gz, data, size))
        return false;

    const char* ext = strrchr(req, '.');
    const char* type = "application/octet-stream";
    if (ext != nullptr) {
        if (strcmp(ext, ".html") == 0)      type = "text/html; charset=utf-8";
        else if (strcmp(ext, ".js") == 0)   type = "application/javascript";
        else if (strcmp(ext, ".css") == 0)  type = "text/css";
    }
    const char* extra = "Content-Encoding: gzip\r\nCache-Control: no-cache\r\n";
    if (!head(p, 200, type, (long)size, extra)) {
        if (sd_fd >= 0) close(sd_fd);
        release(p);
        return true;
    }
    if (size == 0) {
        if (sd_fd >= 0) close(sd_fd);
        done(p);
        return true;
    }
    if (sd_fd >= 0) {
        p->fd = sd_fd;
        p->file.start(sd_fd, size, sd_off);
        if (!link->write_source(p, &p->file)) {
            close(sd_fd);
            p->fd = -1;
            release(p);
            return true;
        }
        p->since = xTaskGetTickCount();
    } else {
        p->fd = -1;
        p->mem.start(data, size);
        if (!link->write_source(p, &p->mem)) {
            release(p);
            return true;
        }
    }
    p->state = WebPeer::DOWNLOAD;
    return true;
}

// The peer becomes the web console's listener.
void WebServer::begin_stream(WebPeer* p)
{
    if (stream_count() >= WEB_STREAMS) {
        fail(p, 503);
        return;
    }
    static const char head[] = "HTTP/1.1 200 OK\r\nConnection: close\r\n"
                               "Access-Control-Allow-Origin: *\r\n"
                               "Content-Type: text/event-stream\r\nCache-Control: no-cache\r\n"
                               "\r\nretry: 1000\n\n";
    if (link->write(p, (const uint8_t*)head, sizeof(head) - 1) == 0) {
        release(p);
        return;
    }
    p->state = WebPeer::STREAM;
    p->since = xTaskGetTickCount();
    console_bus.append_stream(&console);
    console_watch.add(&console);
}

// a POST's body into the line buffer, then on_body()
void WebServer::want_body(WebPeer* p)
{
    if (!p->have_length) {
        fail(p, 411);
        return;
    }
    if (p->content_length > BODY_MAX) {
        fail(p, 413);
        return;
    }
    p->line_len = 0;
    if (p->content_length == 0) {
        on_body(p);
        return;
    }
    if (p->expect_continue)
        link->write(p, (const uint8_t*)"HTTP/1.1 100 Continue\r\n\r\n", 25);

    p->state = WebPeer::BODY;
}

void WebServer::on_body(WebPeer* p)
{
    p->line[p->line_len] = 0;
    if (strncmp(p->path, "/config/", 8) == 0) {
        // the value as the body, written to the card and to the owning module
        if (p->line_len == 0 || !ConfigStore::set(SimpleShell::CONFIG_PATH, p->path + 8, p->line))
            fail(p, 400);
        else
            head(p, 200, "text/plain", 0, nullptr);

        done(p);
        return;
    }
    if (strcmp(p->path, "/cmd") == 0) {
        // the output, now or later, goes to the event stream
        head(p, 202, "text/plain", 0, nullptr);
        done(p);
        SimpleShell::run(std::string(p->line, p->line_len), &cmd_console);
        return;
    }
    if (strncmp(p->path, "/fs/", 4) == 0) {
        // POST /fs/<old> with destination VFS path as body: rename/move
        const char* src = p->path + 3;
        const char* dst = p->line;
        size_t dlen = p->line_len;
        if (dlen < 2 || dlen >= WEB_PATH_MAX || dst[0] != '/' || dst[dlen - 1] == '/'
            || strstr(dst, "..") != nullptr || strchr(dst, '\\') != nullptr
            || strstr(dst, "//") != nullptr) {
            fail(p, 400);
            return;
        }
        if (being_played(src) || being_played(dst)) {
            fail(p, 409, "being played");
            return;
        }
        if (path_busy(p, src) || path_busy(p, dst)) {
            fail(p, 409, "busy");
            return;
        }
        if (rename(src, dst) != 0) {
            fail_errno(p, errno, true);
            return;
        }
        remove_sidecars(src);
        player_task.file_changed(src);
        player_task.file_changed(dst);
        head(p, 200, "text/plain", 0, nullptr);
        done(p);
        return;
    }
    run_command(p, p->path + 5, p->line);
}

// a table command, its output the reply, chunked frame by frame
void WebServer::run_command(WebPeer* p, const char* name, const char* args)
{
    if (PlayerTask::on_player(name)) {
        // player/program commands belong to PlayerTask; output goes to the event stream
        head(p, 202, "text/plain", 0, nullptr);
        done(p);
        std::string line(name);
        if (args != nullptr && args[0] != 0) {
            line += ' ';
            line += args;
        }
        player_task.run_command(line, &cmd_console);
        return;
    }
    WebReply reply(link, p);
    bool known;
    {
        StreamOutput::Gather gather(&reply);
        known = simpleshell.parse_command(name, std::string(args), &reply);
    }
    if (!known) {
        fail(p, 404);
        return;
    }
    reply.end();
    done(p);
}

// A setting by its key: the value in effect as the body, a PUT's body as the new value, a
// DELETE back to the default. The listing streams a JSON array.
void WebServer::dispatch_config(WebPeer* p)
{
    const char* key = strncmp(p->path, "/config/", 8) == 0 ? p->path + 8 : "";
    if (key[0] == 0) {
        if (p->method != WebPeer::GET) {
            fail(p, 405);
            return;
        }
        const char* prefix = "";
        if (p->query != 0 && strncmp(p->path + p->query, "prefix=", 7) == 0)
            prefix = p->path + p->query + 7;

        if (!ConfigTable::build(ConfigStore::source(SimpleShell::CONFIG_PATH))) {
            fail(p, 503, "out of memory");
            return;
        }
        WebReply reply(link, p);
        reply.begin(200, "application/json");
        reply.chunk((const uint8_t*)"[", 1);

        struct Ctx {
            WebReply* reply;
            const char* prefix;
            size_t plen;
            bool first;
        } ctx{ &reply, prefix, strlen(prefix), true };

        ConfigTable::for_each([](const char* name, const ConfigTable::Group* g,
                                 const ConfigTable::Key* k, void* u) {
            Ctx* c = static_cast<Ctx*>(u);
            if (!c->reply->ok()) return;
            watchdog.alive();
            char value[64], dflt[64];
            ConfigTable::format(g, k, value, sizeof(value));
            ConfigTable::format_default(g, k, dflt, sizeof(dflt));
            char buf[256];
            WebJson::Buf jb(buf, sizeof(buf));
            if (!c->first) jb.ch(',');
            jb.obj();
            jb.kv("k", name);
            jb.kv("v", value);
            if (strcmp(value, dflt) != 0) jb.kv("d", dflt);
            jb.end_obj();
            if (jb.overflow()) return;
            c->first = false;
            c->reply->chunk((const uint8_t*)buf, jb.len());
        }, &ctx, prefix);
        ConfigTable::release();

        ConfigStore::for_each_line(SimpleShell::CONFIG_PATH, [](const char* name, const char* val,
                                                                void* u) {
            Ctx* c = static_cast<Ctx*>(u);
            if (!c->reply->ok()) return;
            if (strncmp(name, c->prefix, c->plen) != 0) return;
            const ConfigTable::Group* g; const ConfigTable::Key* k;
            if (ConfigTable::find(name, &g, &k)) return;
            watchdog.alive();
            char buf[256];
            WebJson::Buf jb(buf, sizeof(buf));
            if (!c->first) jb.ch(',');
            jb.obj();
            jb.kv("k", name);
            jb.kv("v", val);
            jb.end_obj();
            if (jb.overflow()) return;
            c->first = false;
            c->reply->chunk((const uint8_t*)buf, jb.len());
        }, &ctx);

        reply.chunk((const uint8_t*)"]", 1);
        reply.end();
        done(p);
        return;
    }
    switch (p->method) {
        case WebPeer::GET: {
            char value[64];
            if (!ConfigTable::get(key, value, sizeof(value) - 1)) {
                fail(p, 404);
                return;
            }
            size_t n = strlen(value);
            value[n++] = '\n';
            head(p, 200, "text/plain", n, nullptr);
            link->write(p, (const uint8_t*)value, n);
            done(p);
            break;
        }
        case WebPeer::PUT:
            want_body(p);
            break;

        case WebPeer::DELETE_:
            if (!ConfigStore::unset(SimpleShell::CONFIG_PATH, key))
                fail(p, 400);
            else
                head(p, 200, "text/plain", 0, nullptr);

            done(p);
            break;

        default:
            fail(p, 405);
    }
}

void WebServer::dispatch_api(WebPeer* p)
{
    if (p->method != WebPeer::GET) {
        fail(p, 405);
        return;
    }
    const char* ep = p->path + 5;
    if (strcmp(ep, "keepout") == 0)      api_keepout(p);
    else if (strcmp(ep, "temp") == 0)    api_temp(p);
    else if (strcmp(ep, "level") == 0)   api_level(p);
    else if (strcmp(ep, "rack") == 0)    api_rack(p);
    else                                 fail(p, 404);
}

void WebServer::api_keepout(WebPeer* p)
{
    MachineTelemetry::KeepoutHeader h;
    MachineTelemetry::get_keepout_header(h);

    WebReply reply(link, p);
    reply.begin(200, "application/json");
    char buf[160];
    WebJson::Buf hb(buf, sizeof(buf));
    hb.obj();
    hb.kv("enabled", h.enabled != 0);
    hb.kv("reach", h.reach, "%.3f");
    hb.kv("mask", (unsigned)h.mask);
    hb.key("zones"); hb.ch('[');
    reply.chunk((const uint8_t*)buf, hb.len());

    bool first = true;
    for (uint8_t n = 0; n < h.zones && reply.ok(); ++n) {
        MachineTelemetry::KeepoutZone z;
        MachineTelemetry::get_keepout_zone(n, z);
        bool any = false;
        for (int i = 0; i < 3; ++i)
            any = any || !std::isnan(z.min[i]) || !std::isnan(z.max[i]);
        if (!any) continue;

        WebJson::Buf zb(buf, sizeof(buf));
        if (!first) zb.ch(',');
        zb.obj();
        zb.kv("n", (unsigned)(n + 1));
        zb.kv("enabled", (h.mask & (1u << n)) != 0);
        static const char* const MIN_K[3] = { "x_min", "y_min", "z_min" };
        static const char* const MAX_K[3] = { "x_max", "y_max", "z_max" };
        for (int i = 0; i < 3; ++i) {
            if (!std::isnan(z.min[i])) zb.kv(MIN_K[i], z.min[i], "%.3f");
            if (!std::isnan(z.max[i])) zb.kv(MAX_K[i], z.max[i], "%.3f");
        }
        zb.end_obj();
        if (zb.overflow()) continue;
        first = false;
        reply.chunk((const uint8_t*)buf, zb.len());
    }
    reply.chunk((const uint8_t*)"]}", 2);
    reply.end();
    done(p);
}

void WebServer::api_temp(WebPeer* p)
{
    MachineTelemetry::TempHistory h{};
    MachineTelemetry::get_temp_history(CHECKSUM("spindle"), h);

    char buf[192];
    WebJson::Buf b(buf, sizeof(buf));
    b.obj();
    b.kv("warn", h.warn_c, "%.1f");
    b.kv("max", (int)h.max_c);
    b.key("hist"); b.ch('[');
    for (uint8_t i = 0; i < h.count; ++i) {
        if (i > 0) b.ch(',');
        b.flt(h.half_c[i] * 0.5f, "%.1f");
    }
    b.ch(']');
    b.end_obj();
    head(p, 200, "application/json", (long)b.len(), nullptr);
    link->write(p, (const uint8_t*)buf, b.len());
    done(p);
}

void WebServer::api_level(WebPeer* p)
{
    MachineTelemetry::LevelGridInfo g;
    MachineTelemetry::get_level_info(g);
    if (!g.valid) {
        head(p, 200, "application/json", 4, nullptr);
        link->write(p, (const uint8_t*)"null", 4);
        done(p);
        return;
    }

    WebReply reply(link, p);
    reply.begin(200, "application/json");
    char buf[160];
    WebJson::Buf hb(buf, sizeof(buf));
    hb.obj();
    hb.kv("active", g.active != 0);
    hb.kv("nx", (unsigned)g.nx);
    hb.kv("ny", (unsigned)g.ny);
    hb.kv("x0", g.x_start, "%.3f");
    hb.kv("y0", g.y_start, "%.3f");
    hb.kv("w",  g.x_size,  "%.3f");
    hb.kv("d",  g.y_size,  "%.3f");
    hb.kv("delta", g.max_delta, "%.3f");
    hb.key("z"); hb.ch('[');
    reply.chunk((const uint8_t*)buf, hb.len());

    bool first = true;
    for (uint8_t y = 0; y < g.ny && reply.ok(); ++y) {
        for (uint8_t x0 = 0; x0 < g.nx && reply.ok(); x0 += 8) {
            float row[8];
            uint8_t cnt = (g.nx - x0) < 8 ? (g.nx - x0) : 8;
            if (!MachineTelemetry::get_level_chunk(g.nx, g.ny, y, x0, row, cnt)) {
                for (uint8_t i = 0; i < cnt; ++i) row[i] = 0.0f;
            }
            WebJson::Buf rb(buf, sizeof(buf));
            for (uint8_t i = 0; i < cnt; ++i) {
                if (!first) rb.ch(',');
                first = false;
                rb.flt(row[i], "%.4f");
            }
            reply.chunk((const uint8_t*)buf, rb.len());
        }
    }
    reply.chunk((const uint8_t*)"]}", 2);
    reply.end();
    done(p);
}

void WebServer::api_rack(WebPeer* p)
{
    static const char* const KEYS[] = {
        "anchor1_x", "anchor1_y",
        "anchor2_offset_x", "anchor2_offset_y",
        "toolrack_offset_x", "toolrack_offset_y", "toolrack_z",
        "rotation_offset_y", "bed_z",
    };
    WebReply reply(link, p);
    reply.begin(200, "application/json");
    reply.chunk((const uint8_t*)"{", 1);

    bool first = true;
    for (const char* k : KEYS) {
        char full[40], val[32];
        snprintf(full, sizeof(full), "coordinate.%s", k);
        if (!ConfigTable::get(full, val, sizeof(val))) continue;
        char* end = nullptr;
        float v = strtof(val, &end);
        if (end == val || !std::isfinite(v)) continue;

        char item[64];
        WebJson::Buf ib(item, sizeof(item));
        if (!first) ib.ch(',');
        first = false;
        ib.fmt("\"%s\":", k);
        ib.flt(v, "%g");
        reply.chunk((const uint8_t*)item, ib.len());
    }
    reply.chunk((const uint8_t*)"}", 1);
    reply.end();
    done(p);
}

void WebServer::dispatch_fs(WebPeer* p)
{
    // the VFS under /fs: /fs/sd/gcodes/, /fs/macros/, /fs/ the mounts
    if (p->method == WebPeer::POST) {
        // keep /fs prefix in p->path so on_body distinguishes /fs/ from /cmd/ and /config/
        const char* path = strcmp(p->path, "/fs") == 0 ? "/" : p->path + 3;
        size_t n = strlen(path);
        if (path[n - 1] == '/')
            fail(p, 400);
        else if (being_played(path))
            fail(p, 409, "being played");
        else if (path_busy(p, path))
            fail(p, 409, "busy");
        else
            want_body(p);

        return;
    }
    char* path = p->path;
    if (strcmp(path, "/fs") == 0)
        strcpy(path, "/");
    else
        memmove(path, path + 3, strlen(path) - 2);

    size_t n = strlen(path);
    bool dir = path[n - 1] == '/';
    switch (p->method) {
        case WebPeer::GET:
            if (!dir) {
                get_file(p);
                break;
            }
            if (n > 1)
                path[n - 1] = 0;

            list_dir(p);
            break;

        case WebPeer::PUT:
            if (dir) {
                if (n <= 1 || (p->have_length && p->content_length != 0)) {
                    fail(p, 400);
                    break;
                }
                path[n - 1] = 0;
                if (mkdir(path, 0755) != 0) {
                    fail_errno(p, errno, true);
                    break;
                }
                head(p, 201, "text/plain", 0, nullptr);
                done(p);
            } else if (!p->have_length) {
                fail(p, 411);
            } else if (being_played(path)) {
                fail(p, 409, "being played");
            } else if (path_busy(p, path)) {
                fail(p, 409, "busy");
            } else {
                put_file(p);
            }
            break;

        case WebPeer::DELETE_:
            if (dir)
                fail(p, 400);
            else if (being_played(path))
                fail(p, 409, "being played");
            else if (path_busy(p, path))
                fail(p, 409, "busy");
            else
                delete_file(p);

            break;

        default:
            fail(p, 405);
    }
}

void WebServer::get_file(WebPeer* p)
{
    int fd = open(p->path, O_RDONLY);
    if (fd < 0) {
        fail_errno(p, errno, false);
        return;
    }
    long size = lseek(fd, 0, SEEK_END);
    if (size < 0) {
        close(fd);
        fail_errno(p, errno, false);
        return;
    }
    if (!head(p, 200, "application/octet-stream", size, nullptr)) {
        close(fd);
        release(p);
        return;
    }
    if (size == 0) {
        close(fd);
        done(p);
        return;
    }
    p->fd = fd;
    p->file.start(fd, size);
    if (!link->write_source(p, &p->file)) {
        close(fd);
        p->fd = -1;
        release(p);
        return;
    }
    p->state = WebPeer::DOWNLOAD;
    p->since = xTaskGetTickCount();
}

void WebServer::put_file(WebPeer* p)
{
    char part[WEB_PATH_MAX + 8];
    part_name(part, p->path);
    int fd = open(part, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) {
        fail_errno(p, errno, true);
        return;
    }
    p->fd = fd;
    p->up.start(fd, p->content_length, &shared());
    p->seen = 0;
    p->since = xTaskGetTickCount();
    if (p->content_length == 0) {
        finish_upload(p, true);
        return;
    }
    if (p->expect_continue)
        link->write(p, (const uint8_t*)"HTTP/1.1 100 Continue\r\n\r\n", 25);

    p->state = WebPeer::UPLOAD;
}

bool WebServer::path_busy(const WebPeer* self, const char* path) const
{
    for (const auto& p : peers) {
        if (&p == self)
            continue;
        if (p.state == WebPeer::UPLOAD || p.state == WebPeer::DOWNLOAD) {
            if (strcasecmp(p.path, path) == 0)
                return true;
            if (p.state == WebPeer::UPLOAD) {
                char part[WEB_PATH_MAX + 8];
                part_name(part, p.path);
                if (strcasecmp(part, path) == 0)
                    return true;
            }
        }
    }
    return false;
}

void WebServer::finish_upload(WebPeer* p, bool ok)
{
    if (p->attached)
        link->detach(p);

    p->attached = false;
    close(p->fd);
    p->fd = -1;
    // re-check after detach: the final write may have failed after the last poll
    if (ok && p->up.failed())
        ok = false;

    char part[WEB_PATH_MAX + 8];
    part_name(part, p->path);
    if (!ok) {
        remove(part);
        if (p->up.failed())
            fail_errno(p, p->up.error(), true);
        else
            fail(p, 408);

        return;
    }
    if (being_played(p->path)) {
        remove(part);
        fail(p, 409, "being played");
        return;
    }
    if (path_busy(p, p->path)) {
        remove(part);
        fail(p, 409, "busy");
        return;
    }
    remove(p->path);
    if (rename(part, p->path) != 0) {
        int err = errno;
        remove(part);
        fail_errno(p, err, true);
        return;
    }
    // a console upload's md5 beside the old file would be sent for this one
    remove_sidecars(p->path);
    player_task.file_changed(p->path);
    head(p, 201, "text/plain", 0, nullptr);
    done(p);
}

// Streams a JSON array: [{"name":"...","dir":<bool>,"size":<u32>,"time":"YYYY-MM-DDTHH:MM:SS"},...]
void WebServer::list_dir(WebPeer* p)
{
    DIR* d = opendir(p->path);
    if (d == nullptr) {
        fail_errno(p, errno, false);
        return;
    }
    bool root = strcmp(p->path, "/") == 0;
    WebReply reply(link, p);
    reply.begin(200, "application/json");
    reply.chunk((const uint8_t*)"[", 1);
    bool first = true;
    struct dirent* e;
    while (reply.ok() && (e = readdir(d)) != nullptr) {
        if (e->d_name[0] == '.')
            continue;

        char when[32] = "";
        if (!root) {
            struct tm t;
            get_fftime(e->d_date, e->d_time, &t);
            snprintf(when, sizeof(when), "%04d-%02d-%02dT%02d:%02d:%02d", t.tm_year + 1980,
                     t.tm_mon, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec);
        }
        char line[LIST_LINE];
        WebJson::Buf jb(line, sizeof(line));
        if (!first) jb.ch(',');
        jb.obj();
        jb.kv("name", e->d_name);
        jb.kv("dir",  e->d_isdir != 0);
        jb.kv("size", e->d_isdir || root ? 0u : (unsigned)e->d_fsize);
        jb.kv("time", when);
        jb.end_obj();
        if (jb.overflow()) continue;
        first = false;
        reply.chunk((const uint8_t*)line, jb.len());
    }
    closedir(d);
    reply.chunk((const uint8_t*)"]", 1);
    reply.end();
    done(p);
}

void WebServer::delete_file(WebPeer* p)
{
    if (remove(p->path) != 0) {
        fail_errno(p, errno, false);
        return;
    }
    remove_sidecars(p->path);
    player_task.file_changed(p->path);
    head(p, 200, "text/plain", 0, nullptr);
    done(p);
}

bool WebServer::head(WebPeer* p, int code, const char* type, long length, const char* extra)
{
    return write_head(link, p, code, type, length, extra);
}

// the body is a line for whoever reads curl's output: why, or the status text
void WebServer::fail(WebPeer* p, int code, const char* why)
{
    char text[64];
    int n = snprintf(text, sizeof(text), "%s\n", why != nullptr ? why : reason(code));
    n = std::min<int>(n, sizeof(text) - 1);
    head(p, code, "text/plain", n, code == 503 ? "Retry-After: 1\r\n" : nullptr);
    link->write(p, (const uint8_t*)text, n);
    done(p);
}

void WebServer::fail_errno(WebPeer* p, int err, bool creating)
{
    const char* why;
    int code = errno_code(err, creating, why);
    fail(p, code, why);
}

void WebServer::done(WebPeer* p)
{
    p->state = WebPeer::DONE;
    p->since = xTaskGetTickCount();
}

void WebServer::reap(const ClientInfo* listed, u8 count)
{
    for (WebPeer& p : peers) {
        if (!p.live())
            continue;

        if (p.fresh) {
            p.fresh = false;
            continue;
        }
        bool known = false;
        for (u8 i = 0; i < count && !known; i++)
            known = p.is(listed[i].remote_ip, listed[i].remote_port);

        if (!known) {
            bool was_ws = p.state == WebPeer::WS;
            release(&p);
            if (was_ws)
                printk("ws close: reap\n");
        }
    }
}

void WebServer::service()
{
    TickType_t now = xTaskGetTickCount();
    for (WebPeer& p : peers) {
        if (!p.live())
            continue;

        // A discarded/torn peer (tx.gen advanced) cannot recover. For live event streams
        // (WS/SSE), a whole unsent frame drop (tx.dropped only) leaves framing intact.
        if (p.tx.gen != p.gen_seen) {
            bool was_ws = p.state == WebPeer::WS;
            release(&p);
            if (was_ws)
                printk("ws close: tx discard\n");
            continue;
        }
        if (p.tx.dropped != p.dropped_seen) {
            if ((p.state != WebPeer::WS && p.state != WebPeer::STREAM) || p.tx_bytes == 0) {
                release(&p);
                continue;
            }
            p.dropped_seen = p.tx.dropped;
        }
        switch (p.state) {
            case WebPeer::REQUEST:
            case WebPeer::HEADERS:
            case WebPeer::BODY:
                if (now - p.since > REQUEST_MS)
                    release(&p);

                break;

            case WebPeer::UPLOAD:
                if (!p.attached) {
                    attach_upload(&p);
                } else if (p.up.failed()) {
                    finish_upload(&p, false);
                } else if (p.up.done()) {
                    finish_upload(&p, true);
                } else if (p.up.got() != p.seen) {
                    p.seen = p.up.got();
                    p.since = now;
                } else if (now - p.since > UPLOAD_MS) {
                    finish_upload(&p, false);
                }
                break;

            case WebPeer::DOWNLOAD:
                if (p.fd < 0) {
                    if (!p.mem.busy)
                        done(&p);
                } else if (p.file.failed()) {
                    // a short body is the only way to tell the client a read went wrong
                    release(&p);
                } else if (!p.file.busy) {
                    close(p.fd);
                    p.fd = -1;
                    done(&p);
                }
                break;

            case WebPeer::DONE:
                if (!drained(p))
                    p.since = now;
                else if (now - p.since > LINGER_MS)
                    release(&p);

                break;

            default:
                break;
        }
    }
}

void WebServer::release(WebPeer* p)
{
    link->forget(p);
    if (p->state == WebPeer::UPLOAD) {
        if (p->attached)
            link->detach(p);

        char part[WEB_PATH_MAX + 8];
        part_name(part, p->path);
        close(p->fd);
        remove(part);
    } else if (p->fd >= 0) {
        close(p->fd);
    }
    p->fd = -1;
    bool was_stream = (p->state == WebPeer::STREAM || p->state == WebPeer::WS);
    if (was_stream) {
        console.acquire();
        p->state = WebPeer::FREE;
        link->forget(p);
        console.release_lock();
    }
    ClientInfo c;
    c.connection_state = 0;
    memcpy(c.remote_ip, p->who.ip, 4);
    c.remote_port = p->who.port;
    u16 status = 0;
    locked([&] { return M8266WIFI_SPI_Disconnect_TcpClient(link_no, &c, &status); });
    p->who = Endpoint();
    p->state = WebPeer::FREE;
    if (was_stream && stream_count() == 0) {
        console_watch.remove(&console);
        console_bus.remove_stream(&console);
    }
}

void WebServer::list(StreamOutput* stream)
{
    static const char* const names[] = { "free", "request", "headers", "body", "upload",
                                         "download", "stream", "ws", "done" };
    for (int i = 0; i < WEB_PEERS; i++) {
        const WebPeer& p = peers[i];
        if (!p.live()) {
            stream->printf("web %d: free\n", i);
            continue;
        }
        stream->printf("web %d: %u.%u.%u.%u:%u %s %s in %lu out %lu queued %lu dropped %lu\n",
                       i, p.who.ip[0], p.who.ip[1], p.who.ip[2], p.who.ip[3], p.who.port,
                       names[p.state], p.path, (unsigned long)p.rx_bytes,
                       (unsigned long)p.tx_bytes, (unsigned long)p.tx.queued,
                       (unsigned long)p.tx.dropped);
    }
}
