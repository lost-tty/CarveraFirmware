#include "Persist.h"

#include "I2C.h"
#include "wait_api.h"
#include "Logging.h"
#include "SimpleShell.h"
#include "StreamOutput.h"
#include "utils.h"
#include "task.h"

#include <cstring>
#include <cmath>

static constexpr uint8_t  PAGE_SIZE = 32;
static constexpr uint16_t RECORD_ADDR = 1 * PAGE_SIZE; // page 1

Persist persist;

struct Lock {
    SemaphoreHandle_t m;
    explicit Lock(SemaphoreHandle_t h) : m(nullptr) {
        if(h != nullptr && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
            xSemaphoreTake(h, portMAX_DELAY);
            m = h;
        }
    }
    ~Lock() { if(m != nullptr) xSemaphoreGive(m); }
};

static void write_wait()
{
    // AT24C64 max t_WR is 5 ms; yield once the scheduler is running.
    if(xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        vTaskDelay(pdMS_TO_TICKS(10));
    else
        wait(0.01);
}

static SimpleShell::RegisteredTable shell_table;

static void eeprom_cmd(void *self, const char *, std::string parameters, StreamOutput *stream)
{
    auto *p = static_cast<Persist *>(self);
    std::string sub = shift_parameter(parameters);
    if (sub.empty()) {
        stream->printf("tool: %d\r\n", p->tool());
        stream->printf("tool length offset: %1.3f\r\n", p->tool_length());
        stream->printf("reference tool Z: %1.3f, current tool Z: %1.3f\r\n", p->reference_z(), p->tool_z());
        static const char *const wcs_name[Persist::k_work_offsets] = {
            "G54", "G55", "G56", "G57", "G58", "G59", "G59.1", "G59.2", "G59.3"
        };
        for (uint8_t n = 0; n < Persist::k_work_offsets; n++) {
            stream->printf("%s: %1.3f, %1.3f, %1.3f\r\n", wcs_name[n],
                           p->work_offset(n, 0), p->work_offset(n, 1), p->work_offset(n, 2));
        }
        for (uint8_t i = 0; i < Persist::k_user_vars; i++) {
            if (!std::isnan(p->user_var(i)))
                stream->printf("#%u: %1.4f\r\n", 501 + i, p->user_var(i));
        }
    } else if (sub == "clear") {
        if (shift_parameter(parameters) != "yes") {
            stream->printf("error:this loses the tool number, the tool length, every work offset and #501-#520; say: eeprom clear yes\r\n");
            return;
        }
        if (!p->erase()) {
            stream->printf("error:erase failed\r\n");
            return;
        }
        stream->printf("erased\r\nok\r\n");
    } else {
        stream->printf("eeprom  - the saved tool, offsets and #501-520\r\n");
        stream->printf("eeprom clear - wipe them, needs the word yes\r\n");
    }
}

void Persist::init(mbed::I2C *bus)
{
    static_assert(RECORD_ADDR + sizeof(Record) <= k_grid_addr, "Record overlaps k_grid_addr");
    if(lock == nullptr) lock = xSemaphoreCreateMutexStatic(&lock_buf);
    Lock g(lock);
    i2c = bus;
    read_raw(RECORD_ADDR, &record, sizeof(Record));

    static const SimpleShell::Command k_cmds[] = {
        { "eeprom", eeprom_cmd, "eeprom [clear] - show the saved tool, offsets and #501-520; clear wipes them", SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_table, k_cmds, this);
}

// a chip written before this field existed reads as NaN there, which is no offset at all
float Persist::work_offset(uint8_t wcs, uint8_t axis) const
{
    if(wcs >= k_work_offsets || axis > 2) return 0;
    float v = wcs == 0 ? record.work_offset[axis] : record.more_work_offsets[wcs - 1][axis];
    return std::isnan(v) ? 0 : v;
}

float Persist::work_rotation(uint8_t wcs) const
{
    if(wcs >= k_work_offsets) return 0;
    float v = record.work_rotation[wcs];
    return std::isnan(v) ? 0 : v;
}

float Persist::g92_offset(uint8_t axis) const
{
    if(axis > 2) return 0;
    float v = record.g92_offset[axis];
    return std::isnan(v) ? 0 : v;
}

float Persist::user_var(uint8_t n) const
{
    return n < k_user_vars ? record.user_vars[n] : NAN;
}

template<typename T>
void Persist::set_field(T &dst, T val)
{
    Lock g(lock);
    if(memcmp(&dst, &val, sizeof(T)) == 0) return;
    dst = val;
    save_slice(&dst, sizeof(T));
}

template void Persist::set_field<int>(int &, int);
template void Persist::set_field<float>(float &, float);

void Persist::set_vec3(float dst[3], float x, float y, float z)
{
    Lock g(lock);
    float v[3] = { x, y, z };
    if(memcmp(dst, v, sizeof(v)) == 0) return;
    memcpy(dst, v, sizeof(v));
    save_slice(dst, sizeof(v));
}

void Persist::set_work_offset(uint8_t wcs, float x, float y, float z)
{
    if(wcs < k_work_offsets)
        set_vec3(wcs == 0 ? record.work_offset : record.more_work_offsets[wcs - 1], x, y, z);
}

void Persist::set_work_rotation(uint8_t wcs, float deg)
{
    if(wcs < k_work_offsets) set_field(record.work_rotation[wcs], deg);
}

void Persist::set_g92_offset(float x, float y, float z)
{
    set_vec3(record.g92_offset, x, y, z);
}

void Persist::set_user_var(uint8_t n, float v)
{
    if(n < k_user_vars) set_field(record.user_vars[n], v);
}

bool Persist::erase()
{
    Lock g(lock);
    record = Record{};
    bool ok = write_pages(RECORD_ADDR, &record, sizeof(Record));
    uint8_t zero[PAGE_SIZE]{};
    return write_pages(k_grid_addr, zero, sizeof(zero)) && ok;
}

bool Persist::read_blob(uint16_t addr, void *dst, unsigned len) const
{
    Lock g(lock);
    return read_raw(addr, dst, len);
}

bool Persist::write_blob(uint16_t addr, const void *src, unsigned len)
{
    if(addr < k_grid_addr) return false;
    Lock g(lock);
    return write_pages(addr, src, len);
}

bool Persist::save_slice(const void *field, unsigned len)
{
    const uint8_t *base = (const uint8_t *)&record;
    unsigned off = (const uint8_t *)field - base;
    unsigned start = (off / PAGE_SIZE) * PAGE_SIZE;
    unsigned end = ((off + len + PAGE_SIZE - 1) / PAGE_SIZE) * PAGE_SIZE;
    if(end > sizeof(Record)) end = sizeof(Record);
    return write_pages(RECORD_ADDR + start, base + start, end - start);
}

bool Persist::read_raw(uint16_t addr, void *dst, unsigned len) const
{
    if(i2c == nullptr || len == 0 || (uint32_t)addr + len > k_eeprom_size) return false;
    uint8_t *out = (uint8_t *)dst;
    i2c->start();
    bool ok = i2c->write(0xA0) == 1
           && i2c->write((unsigned char)(addr >> 8)) == 1
           && i2c->write((unsigned char)(addr & 0xff)) == 1;
    if(ok) {
        i2c->start();
        ok = i2c->write(0xA1) == 1;
        for (unsigned i = 0; ok && i < len; i++) out[i] = i2c->read(i + 1 < len ? 1 : 0);
    }
    i2c->stop();
    return ok;
}

// Writes page-aligned chunks, skipping any 32-byte page whose EEPROM contents already match.
bool Persist::write_pages(uint16_t addr, const void *src, unsigned len)
{
    if(i2c == nullptr || len == 0 || (addr % PAGE_SIZE) != 0 ||
       (uint32_t)addr + len > k_eeprom_size)
        return false;
    const uint8_t *p = (const uint8_t *)src;
    uint8_t cur[PAGE_SIZE];
    for (unsigned done = 0; done < len; ) {
        uint8_t n = (len - done) >= PAGE_SIZE ? PAGE_SIZE : (uint8_t)(len - done);
        uint16_t a = addr + done;
        if(!read_raw(a, cur, n) || memcmp(cur, p + done, n) != 0) {
            uint8_t page = (uint8_t)(a / PAGE_SIZE);
            if(!page_write(page, n, p + done)) {
                printk("ALARM: EEPROM write failed at page %u\n", (unsigned)page);
                return false;
            }
            write_wait();
        }
        done += n;
    }
    return true;
}

// true when the chip acknowledged every byte
bool Persist::page_write(uint8_t page, uint8_t len, const uint8_t *from)
{
    unsigned int address = (unsigned int)page << 5;
    i2c->start();
    bool ok = i2c->write(0xA0) == 1
           && i2c->write((unsigned char)(address >> 8)) == 1
           && i2c->write((unsigned char)address) == 1;
    for (uint8_t i = 0; ok && i < len; i++) ok = i2c->write(from[i]) == 1;
    i2c->stop();
    return ok;
}
