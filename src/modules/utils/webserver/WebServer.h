#ifndef WEBSERVER_H
#define WEBSERVER_H

#include "libs/Module.h"
#include "libs/StreamOutput.h"
#include "modules/utils/wifi/WifiPeer.h"
#include "modules/utils/wifi/WifiLink.h"
#include "modules/utils/wifi/M8266WIFIDrv.h"
#include "WebFile.h"
#include "DirHandle.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <atomic>
#include <cstdint>

#define WEB_PEERS 5                      // connections at once: up to 3 websockets/streams plus
                                         // concurrent file/asset requests
#define WEB_STREAMS 3                    // simultaneous /ws or /events listeners
#define WEB_PATH_MAX 96                  // a request target, decoded, path and query
#define WEB_LINE_MAX 128                 // a header line, or a POST's body; longer header lines
                                         // are skipped, a longer body is 413
#define WEB_RING 192                     // a reply's head, and a body piece: one frame in
                                         // the link's ring; bodies go out as sources or in pieces
#define WEB_RECORD 512                   // an event record, one frame in the link's ring

class WifiProvider;
class SharedBuffer;
class WebServer;

// One HTTP connection: a request, its reply, then the client's close; or the event stream / WS.
struct WebPeer : WifiPeer {
    enum State : uint8_t { FREE, REQUEST, HEADERS, BODY, UPLOAD, DOWNLOAD, STREAM, WS, DONE };
    enum Method : uint8_t { NONE, GET, POST, PUT, DELETE_, OTHER };

    State state = FREE;
    Method method = NONE;
    bool have_length = false;
    bool expect_continue = false;
    bool line_over = false;
    bool attached = false;               // an upload's sink is on the link
    bool fresh = false;                  // seen since the last reap
    uint8_t line_len = 0;
    uint8_t query = 0;                   // the query's offset in path, after its NUL; 0: none
    uint8_t ws_stage = 0;                // RFC 6455 RX frame parser state
    uint8_t ws_opcode = 0;
    uint8_t ws_mask[4] = {};
    uint16_t ws_len = 0;
    uint16_t ws_got = 0;
    uint32_t content_length = 0;
    uint32_t seen = 0;                   // an upload's bytes when since was set
    uint32_t dropped_seen = 0;           // tx.dropped when the request came
    uint8_t gen_seen = 0;                // tx.gen when the request came
    TickType_t since = 0;
    int fd = -1;
    char path[WEB_PATH_MAX];
    char line[WEB_LINE_MAX];
    FdSource file;
    MemSource mem;
    WebUpload up;
};

// A stream the shell writes to: puts() is handed encoded Makera frames by Gather and the
// broadcast pool and unwraps them into send(), where the derived stream formats the type and
// payload its own way.
class FrameStream : public StreamOutput {
public:
    int puts(const char* s, int size = 0) override;
};

// The console the page's commands run on, one for all of them, heard by the event-stream
// peer: every typed frame becomes an SSE record there, whole or not at all.
class WebConsole : public FrameStream {
public:
    void attach(WebServer* owner);
    void send(uint8_t type, const void* payload, size_t len) override { write(type, payload, len, false); }
    void send_wait(uint8_t type, const void* payload, size_t len) { write(type, payload, len, true); }
    void acquire() { xSemaphoreTake(lock, portMAX_DELAY); }
    void release_lock() { xSemaphoreGive(lock); }

private:
    void write(uint8_t type, const void* payload, size_t len, bool wait);
    WebServer* owner = nullptr;
    StaticSemaphore_t lock_store;
    SemaphoreHandle_t lock = nullptr;    // held while a record's pieces go out
    std::atomic<uint32_t> lost{0};       // info records skipped for want of room, or for a
                                         // record under way from another task
    uint16_t probe_seq = 0;
    uint8_t record[WEB_RECORD];
};

// HTTP on the wifi module's second TCP server. Files: the VFS under /fs (GET /fs/<dir>/
// lists, GET and PUT /fs/<file> move it, DELETE /fs/<file> removes it). The shell: GET
// /events is the event stream, POST /cmd runs a console line on the web console, POST
// /cmd/<name> runs a table command and answers with its output, GET /cmd/<name>?<args> the
// same for a command the table marks as a query. Settings: GET, PUT and DELETE /config/<key>
// read, write and reset one, GET /config/?prefix=<p> lists them.
// Requests are parsed on the main loop out of the link's buffers; replies go through the
// link like a console's. Nothing here is allocated: an upload gathers a receive in the shared
// transfer buffer while it is free and writes each piece as it comes otherwise. The shell's
// own line handling allocates as for any console.
class WebServer : public Module {
public:
    WebServer(WifiProvider* wifi);
    void on_module_loaded() override;

    // the provider's: the link and this server's link number
    void attach(WifiLink* link, uint8_t link_no);
    // a received buffer of this server's link; false: it waits at the head for the upload it
    // starts, whose sink takes the rest from service()
    bool take(WifiRxBuf& b);
    void service();
    void reap(const ClientInfo* listed, u8 count);
    void list(StreamOutput* stream);

    // the web console's: how many WS/SSE stream peers are connected
    int stream_count() const;
    WebPeer* peer(int i) { return &peers[i]; }
    WifiLink* wifi_link() { return link; }

private:
    WebPeer* peer_for(const uint8_t ip[4], uint16_t port);
    void release(WebPeer* p);
    void on_line(WebPeer* p);
    void on_body(WebPeer* p);
    bool parse_request(WebPeer* p);
    void dispatch(WebPeer* p);
    void dispatch_fs(WebPeer* p);
    void dispatch_config(WebPeer* p);
    void dispatch_api(WebPeer* p);
    void api_keepout(WebPeer* p);
    void api_temp(WebPeer* p);
    void api_level(WebPeer* p);
    void api_rack(WebPeer* p);
    void begin_stream(WebPeer* p);
    void begin_ws(WebPeer* p);
    void take_ws(WebPeer* p, uint8_t c);
    bool get_asset(WebPeer* p);
    void want_body(WebPeer* p);
    void run_command(WebPeer* p, const char* name, const char* args);
    void get_file(WebPeer* p);
    void put_file(WebPeer* p);
    void attach_upload(WebPeer* p);
    void finish_upload(WebPeer* p, bool ok);
    void list_dir(WebPeer* p);
    void delete_file(WebPeer* p);
    bool path_busy(const WebPeer* self, const char* path) const;
    bool head(WebPeer* p, int code, const char* type, long length, const char* extra);
    void fail(WebPeer* p, int code, const char* why = nullptr);
    // a file call's errno as the status; creating: a PUT, where a missing parent is 409
    void fail_errno(WebPeer* p, int err, bool creating);
    void done(WebPeer* p);
    SharedBuffer& shared();

    // Blocking-on-room stream for POST /cmd replies (runs on Main/Player, never broadcasts)
    struct CmdConsole : FrameStream {
        WebConsole* dst;
        explicit CmdConsole(WebConsole* d) : dst(d) {}
        void send(uint8_t type, const void* payload, size_t len) override
        {
            dst->send_wait(type, payload, len);
        }
    };

    WifiProvider* wifi;
    WifiLink* link = nullptr;
    uint8_t link_no = 0;
    WebPeer peers[WEB_PEERS];
    WebConsole console;
    CmdConsole cmd_console{&console};
};

#endif
