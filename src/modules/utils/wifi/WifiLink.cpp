#include "WifiLink.h"

#include "libs/DeferredWake.h"
#include "libs/MainWake.h"

#include "semphr.h"
#include "InterruptIn.h"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cstring>

namespace {
    StaticSemaphore_t module_lock_store;
    SemaphoreHandle_t module_lock = xSemaphoreCreateMutexStatic(&module_lock_store);

    // given whenever a client took something: a writer waiting for room looks again
    StaticSemaphore_t tx_room_store;
    SemaphoreHandle_t tx_room = xSemaphoreCreateBinaryStatic(&tx_room_store);

    // leaf lock for TxRing counters (gen, queued, dropped) and tx_peers[]; never masks IRQs
    StaticSemaphore_t tx_lock_store;
    SemaphoreHandle_t tx_lock = xSemaphoreCreateMutexStatic(&tx_lock_store);
    struct TxLock {
        TxLock() { xSemaphoreTake(tx_lock, portMAX_DELAY); }
        ~TxLock() { xSemaphoreGive(tx_lock); }
    };

    // The one ring every client's frames wait in, each behind a header naming the client.
    struct Entry {
        uint8_t slot, gen;
        uint16_t len;
    };
    volatile uint32_t ring_head = 0;     // bytes written in all
    volatile uint32_t ring_tail = 0;     // bytes sent or dropped in all, the task only
    uint32_t ring_sent = 0;              // of the frame at the tail, the task only
    volatile uint32_t ring_moved_at = 0; // a tick: when the task last took a frame out
    std::atomic<bool> tx_writing{false}; // one writer in the ring at a time

    // One write at a time, from any task.
    void tx_claim()
    {
        while (tx_writing.exchange(true, std::memory_order_acquire))
            vTaskDelay(1);
    }

    void tx_release()
    {
        tx_writing.store(false, std::memory_order_release);
    }

    // Worst case, from the image's call graph: a download's frame read as it goes out between
    // two receives, 464 bytes to the read of its chunk (run -> receive -> send_requested ->
    // send_peer -> send_locked -> the driver's send -> DownloadFrame::read), then 632 through
    // newlib's read, FATFileHandle::read, f_read and FatFS's chain lookups to
    // SDFileSystem::disk_write (488 alone), the calls through function pointers and virtuals
    // added up by hand; an upload's sink writing its frame comes to 972. + 32 for an interrupt's
    // frame, + 32 for a context switch, + 16 for the overflow check's pattern = 1176, with 232
    // bytes on top. The task never calls printk: its depth is open-ended.
    const uint16_t k_stack_words = 352;
    StackType_t task_stack[k_stack_words];
    StaticTask_t task_store;
    WifiRxBuf rx_buf;
    uint8_t tx_ring[WIFI_TX_RING];

    void ring_put(uint32_t at, const void* data, size_t n)
    {
        at %= WIFI_TX_RING;
        size_t first = std::min<size_t>(n, WIFI_TX_RING - at);
        memcpy(tx_ring + at, data, first);
        memcpy(tx_ring, (const uint8_t*)data + first, n - first);
    }

    void ring_get(uint32_t at, void* out, size_t n)
    {
        at %= WIFI_TX_RING;
        size_t first = std::min<size_t>(n, WIFI_TX_RING - at);
        memcpy(out, tx_ring + at, first);
        memcpy((uint8_t*)out + first, tx_ring, n - first);
    }

    // The buffer's contents and rx_ready pass between the task and the main loop: neither
    // side's accesses to the one may move past its write of the other.
    inline void ordered()
    {
        __asm volatile("" ::: "memory");
    }

    void ip_text(char out[16], const u8 ip[4])
    {
        snprintf(out, 16, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    }
}

ModuleLock::ModuleLock()
{
    xSemaphoreTake(module_lock, portMAX_DELAY);
}

ModuleLock::~ModuleLock()
{
    xSemaphoreGive(module_lock);
}

void WifiLink::start(uint8_t console_link, mbed::InterruptIn* pin)
{
    this->console_link = console_link;
    this->pin = pin;
    if (pin != nullptr)
        pin->rise(this, &WifiLink::on_pin_rise);

    // the main loop's priority: it never spins long, so neither waits on the other
    task = xTaskCreateStatic(task_entry, "Wifi", k_stack_words, this, 1, task_stack, &task_store);
    defer_wake_to(WAKE_WIFI, task, 0);
}

// EINT3 runs above the syscall priority (the spindle's edges share it), so the wake goes
// through the RIT
void WifiLink::on_pin_rise()
{
    defer_wake(WAKE_WIFI);
}

void WifiLink::task_entry(void* self)
{
    static_cast<WifiLink*>(self)->run();
}

// Replies first, then what arrived. The pin wakes it when data arrives; it also looks every
// WIFI_POLL_MS for a module whose pin is not wired, and after a tick when a send found the
// module busy.
void WifiLink::run()
{
    for (;;) {
        {
            TickType_t before = xTaskGetTickCount();
            ulTaskNotifyTake(pdTRUE, tx_retry ? 1 : pdMS_TO_TICKS(WIFI_POLL_MS));
            // a wake already pending returns at once: that was no rest
            if (xTaskGetTickCount() != before)
                rested_at = xTaskGetTickCount();
        }
        rest_if_due();
        send_requested();
        receive();
    }
}

// Reads while the module has data and a buffer is free; with none free it leaves the data in
// the module and says so, and the main loop wakes it when it hands one back.
void WifiLink::receive()
{
    for (;;) {
        // the pin stays high while the module holds data; the status register is asked only
        // when it is low, for a module whose pin is not wired
        bool pending = pin != nullptr && pin->read();
        if (!pending) {
            ModuleLock lock;
            pending = M8266WIFI_SPI_Has_DataReceived();
        }
        if (!pending)
            return;

        // the sender is known only once a receive is under way: whoever it is, the shared
        // buffer must be free for it
        if (rx_ready) {
            rx_starved = true;
            return;
        }

        WifiRxBuf& b = rx_buf;
        u8 link = 0xFF;
        u16 status = 0;
        bool kept, sunk;
        {
            ModuleLock lock;
            // With a sink attached, ask past the shared buffer's size: the module then hands
            // over several segments at once. The sender is known only once the receive is
            // under way: other clients send command frames of at most 128 bytes, so more than
            // the shared buffer holds from one of them is rare, and dropped.
            u16 max = WIFI_DATA_MAX_SIZE;
            for (auto& s : sinks) {
                if (s.sink != nullptr)
                    max = WIFI_RX_SINK_MAX;
            }

            rx_landing = b.data;
            rx_sink = nullptr;
            rx_peer = nullptr;
            rx_spill = false;
            b.len = M8266WIFI_SPI_RecvData_to(pick_rx, take_rx, this, max, WIFI_DATA_TIMEOUT_MS,
                                              &link, b.ip, &b.port, &status);
            sunk = rx_sink != nullptr;
            if (sunk)
                answer_sink(b, link);


            // handed over before the lock goes: attach must see a peer's bytes once read
            kept = !sunk && !rx_spill && link != 0xFF && b.len != 0;
            if (kept) {
                b.link = link;
                b.off = 0;
                ordered();
                rx_ready = true;
                wake_main();
            }
        }
        if (kept || (sunk && b.len != 0)) {
            // an upload can keep the module busy for long: the others' output goes out between
            send_requested();
            rest_if_due();
            continue;
        }

        return;
    }
}

void WifiLink::rest_if_due()
{
    if (xTaskGetTickCount() - rested_at < pdMS_TO_TICKS(WIFI_REST_MS))
        return;

    vTaskDelay(1);
    rested_at = xTaskGetTickCount();
}

// The ring's oldest frame, then every client's download frame whose turn has come, until
// nothing moves: one the module is busy for waits for the next look.
void WifiLink::send_requested()
{
    tx_retry = false;
    for (bool moved = true; moved;) {
        moved = send_tail();
        for (WifiPeer* p : tx_peers) {
            if (p != nullptr && send_source(p))
                moved = true;
        }
    }
}

// a send the module refused: the client keeps its turn for a while, then loses its queue
void WifiLink::refused(WifiPeer* p, u16 status, TickType_t now)
{
    u8 err = status & 0xff;
    bool busy = err == 0x11 || err == 0x12;
    if (busy && now - p->tx.moved_at < pdMS_TO_TICKS(WIFI_TX_STALE_MS))
        tx_retry = true;
    else
        discard(p);
}

// The frame at the tail, a piece at a time. One for a client that is gone, discarded, or has
// taken nothing for WIFI_TX_STUCK_MS is dropped: it would hold every other client's frames.
// Under the lock, so forget() finds no send under way. true: the ring moved.
bool WifiLink::send_tail()
{
    if (ring_head == ring_tail)
        return false;

    ModuleLock lock;
    Entry e;
    ring_get(ring_tail, &e, sizeof(e));
    WifiPeer* p = e.slot < WIFI_TX_PEERS ? tx_peers[e.slot] : nullptr;
    TickType_t now = xTaskGetTickCount();
    bool ours = p != nullptr && p->tx.gen == e.gen;
    if (!ours || !p->live()) {
        ring_tail = ring_tail + sizeof(e) + e.len;
        ring_sent = 0;
        ring_moved_at = now;
        xSemaphoreGive(tx_room);
        return true;
    }
    char ip_str[16];
    ip_text(ip_str, p->who.ip);
    u16 status = 0;
    uint32_t at = (ring_tail + sizeof(e) + ring_sent) % WIFI_TX_RING;
    size_t len = std::min<size_t>(std::min<size_t>(e.len - ring_sent, WIFI_TX_RING - at),
                                  WIFI_DATA_MAX_SIZE);
    size_t n = send_locked(ip_str, p->who.port, p->link, tx_ring, nullptr, at, len, &status);
    ring_sent += n;
    p->tx_bytes += n;
    if (n != 0)
        p->tx.moved_at = now;

    if (ring_sent == e.len) {
        {
            TxLock tx_guard;
            if (p->tx.gen == e.gen && p->tx.queued >= e.len)
                p->tx.queued = p->tx.queued - e.len;
        }
        ring_tail = ring_tail + sizeof(e) + e.len;
        ring_sent = 0;
        ring_moved_at = now;
        xSemaphoreGive(tx_room);
    } else if (n < len) {
        refused(p, status, now);
        if (p->tx.gen != e.gen) {
            ring_tail = ring_tail + sizeof(e) + e.len;
            ring_sent = 0;
            ring_moved_at = now;
            xSemaphoreGive(tx_room);
            return true;
        }
        // Only drop an unsent frame after the module actually refuses it for WIFI_TX_STUCK_MS.
        // A partially-sent (e.g. ring-wrapped) frame keeps retrying until WIFI_TX_STALE_MS.
        if (ring_sent == 0 && now - p->tx.moved_at >= pdMS_TO_TICKS(WIFI_TX_STUCK_MS)) {
            {
                TxLock tx_guard;
                if (p->tx.gen == e.gen && p->tx.queued >= e.len)
                    p->tx.queued = p->tx.queued - e.len;
                p->tx.dropped = p->tx.dropped + 1;
            }
            ring_tail = ring_tail + sizeof(e) + e.len;
            ring_sent = 0;
            ring_moved_at = now;
            xSemaphoreGive(tx_room);
            return true;
        }
    }

    return n != 0;
}

// The client's download frame, once the bytes written before it have gone out.
bool WifiLink::send_source(WifiPeer* p)
{
    TxRing& q = p->tx;
    if (q.source == nullptr || (int32_t)(ring_tail - q.source_at) < 0)
        return false;

    ModuleLock lock;
    TxSource* src = q.source;
    ordered();
    if (src == nullptr || !p->live() || (int32_t)(ring_tail - q.source_at) < 0)
        return false;

    char ip_str[16];
    ip_text(ip_str, p->who.ip);
    u16 status = 0;
    size_t len = std::min<size_t>(src->size() - q.source_sent, WIFI_DATA_MAX_SIZE);
    size_t n = send_locked(ip_str, p->who.port, p->link, nullptr, src, q.source_sent, len, &status);
    q.source_sent += n;
    p->tx_bytes += n;
    TickType_t now = xTaskGetTickCount();
    if (n != 0)
        q.moved_at = now;

    if (q.source_sent == src->size()) {
        q.source = nullptr;
        src->busy = false;
        // a download waits for its frame to have gone
        wake_main();
    }
    if (n < len)
        refused(p, status, now);

    return n != 0;
}

// What waits for the client, gone: a client that is gone, or takes nothing. Its frames stay in
// the ring until the tail passes them, from a generation the task no longer sends.
void WifiLink::discard(WifiPeer* p)
{
    TxRing& q = p->tx;
    {
        TxLock tx_guard;
        if (q.queued != 0 || q.source != nullptr)
            q.dropped = q.dropped + 1;

        q.gen++;
        q.queued = 0;
    }
    q.moved_at = xTaskGetTickCount();
    if (TxSource* src = q.source) {
        q.source = nullptr;
        src->busy = false;
        wake_main();
    }
    xSemaphoreGive(tx_room);
}

void WifiLink::forget(WifiPeer* p)
{
    ModuleLock lock;
    discard(p);
}

// A client the task serves: its place, on its first write. false: no slot.
bool WifiLink::serve(WifiPeer* p)
{
    TxLock tx_guard;
    int free_slot = -1;
    bool known = false;
    for (uint8_t i = 0; i < WIFI_TX_PEERS; i++) {
        if (tx_peers[i] == p)
            known = true;
        else if (tx_peers[i] == nullptr && free_slot < 0)
            free_slot = i;
    }
    if (!known && free_slot >= 0) {
        tx_peers[free_slot] = p;
        p->tx.slot = free_slot;
    }
    return known || free_slot >= 0;
}

WifiRxBuf* WifiLink::rx_head()
{
    if (!rx_ready)
        return nullptr;

    ordered();
    return &rx_buf;
}

void WifiLink::rx_release()
{
    if (!rx_ready)
        return;

    ordered();
    rx_ready = false;
    wake_starved();
}

void WifiLink::wake_starved()
{
    if (rx_starved) {
        rx_starved = false;
        xTaskNotifyGive(task);
    }
}

// Under the lock no receive is under way. The peer's bytes still in the shared buffer came
// first: the sink takes them now, and what the task receives for it after.
bool WifiLink::attach(WifiPeer* p, RxSink* sink)
{
    if (task == nullptr)
        return false;

    ModuleLock lock;
    // the peer's slot, else a free one
    decltype(&sinks[0]) slot = nullptr;
    for (auto& s : sinks) {
        if (s.peer == p) {
            slot = &s;
            break;
        }
        if (slot == nullptr && s.sink == nullptr)
            slot = &s;
    }
    if (slot == nullptr)
        return false;

    slot->peer = p;
    slot->sink = sink;
    if (WifiRxBuf* h = rx_head()) {
        WifiRxBuf& b = *h;
        if (b.link == p->link && p->is(b.ip, b.port)) {
            if (b.off < b.len) {
                p->rx_bytes += b.len - b.off;
                sink->take(b.data + b.off, b.len - b.off);
                sink->settle();
                b.off = b.len;
            }
            rx_release();
        }
    }
    return true;
}

// Under the lock no receive is under way: nothing reaches the sink after this.
void WifiLink::detach(WifiPeer* p)
{
    ModuleLock lock;
    for (auto& s : sinks) {
        if (s.peer == p) {
            s.peer = nullptr;
            s.sink = nullptr;
        }
    }
}

bool WifiLink::has_sink(const WifiPeer* p) const
{
    for (auto& s : sinks) {
        if (s.peer == p && s.sink != nullptr)
            return true;
    }
    return false;
}

u8* WifiLink::pick_rx(void* self, u8 link, const u8 ip[4], u16 port, u16 n)
{
    WifiLink* w = static_cast<WifiLink*>(self);
    for (auto& s : w->sinks) {
        if (s.sink != nullptr && s.peer->link == link && s.peer->is(ip, port)) {
            w->rx_sink = s.sink;
            w->rx_peer = s.peer;
            s.peer->rx_bytes += n;
            return nullptr;
        }
    }
    // asked past the shared buffer for a sink, and another client had more than it holds
    w->rx_spill = n > WIFI_DATA_MAX_SIZE;
    return w->rx_spill ? nullptr : w->rx_landing;
}

void WifiLink::take_rx(void* self, const u8* chunk, u16 n)
{
    WifiLink* w = static_cast<WifiLink*>(self);
    if (w->rx_sink != nullptr)
        w->rx_sink->take(chunk, n);
}

// A writer waits for room only while the ring moves: a stuck client at the tail is dropped by
// the task within WIFI_TX_STUCK_MS, so the wait is bounded by that.
int WifiLink::write(WifiPeer* s, const uint8_t* data, size_t len)
{
    if (task == nullptr || xTaskGetCurrentTaskHandle() == task || len == 0)
        return 0;

    TxRing& q = s->tx;
    tx_claim();
    bool queued = false;
    size_t need = sizeof(Entry) + len;
    if (need <= WIFI_TX_RING && serve(s)) {
        if (q.queued == 0)
            q.moved_at = xTaskGetTickCount();

        for (;;) {
            uint32_t head = ring_head, used = head - ring_tail;
            if (used == 0)
                ring_moved_at = xTaskGetTickCount();

            if (WIFI_TX_RING - used >= need) {
                Entry e;
                {
                    TxLock tx_guard;
                    e = Entry{q.slot, q.gen, (uint16_t)len};
                    q.queued = q.queued + len;
                }
                ring_put(head, &e, sizeof(e));
                ring_put(head + sizeof(e), data, len);
                ordered();
                ring_head = head + need;
                queued = true;
                break;
            }
            if (xTaskGetTickCount() - ring_moved_at >= pdMS_TO_TICKS(WIFI_TX_STUCK_MS))
                break;

            // the timeout covers a give the task made before this writer began to wait
            xTaskNotifyGive(task);
            xSemaphoreTake(tx_room, pdMS_TO_TICKS(10));
        }
    }
    if (!queued) {
        TxLock tx_guard;
        q.dropped = q.dropped + 1;
    }

    tx_release();
    xTaskNotifyGive(task);
    return queued ? (int)len : 0;
}

bool WifiLink::write_source(WifiPeer* s, TxSource* src)
{
    if (task == nullptr || xTaskGetCurrentTaskHandle() == task)
        return false;

    TxRing& q = s->tx;
    tx_claim();
    bool queued = q.source == nullptr && serve(s);
    if (queued) {
        q.source_at = ring_head;
        q.source_sent = 0;
        src->busy = true;
        ordered();
        q.source = src;
    }
    tx_release();
    xTaskNotifyGive(task);
    return queued;
}

size_t WifiLink::room() const
{
    uint32_t used = ring_head - ring_tail;
    return used + sizeof(Entry) >= WIFI_TX_RING ? 0 : WIFI_TX_RING - used - sizeof(Entry);
}

// Under the receive's lock, so the sink is not detached meanwhile: its reply goes out at once,
// past what is queued for the peer, then the sink's slow part.
void WifiLink::answer_sink(const WifiRxBuf& b, u8 link)
{
    uint8_t out[16];
    size_t n = rx_sink->reply(out, sizeof(out));
    if (n != 0) {
        char ip_str[16];
        ip_text(ip_str, b.ip);
        u16 status = 0;
        rx_peer->tx_bytes += send_locked(ip_str, b.port, link, out, nullptr, 0, n, &status);
    }
    rx_sink->settle();
}

namespace {
    struct Reading {
        TxSource* src;
        size_t at;
    };
}

void WifiLink::give(void* from, u16 at, u8* piece, u8 n)
{
    Reading* r = (Reading*)from;
    r->src->read(r->at + at, piece, n);
}

// One send of at most WIFI_DATA_MAX_SIZE, ModuleLock held.
u16 WifiLink::send_locked(const char* ip_str, u16 port, u8 link, const u8* data, TxSource* src,
                          size_t at, u16 len, u16* status)
{
    char* addr = const_cast<char*>(ip_str);
    if (src == nullptr)
        return M8266WIFI_SPI_Send_Data_to_TcpClient(const_cast<u8*>(data + at), len, link, addr, port,
                                                    status);

    Reading from = { src, at };
    return M8266WIFI_SPI_Send_to_TcpClient_from(give, &from, len, link, addr, port, status);
}
