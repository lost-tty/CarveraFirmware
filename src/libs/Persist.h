#pragma once

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

namespace mbed { class I2C; }

// What survives a power cycle. The layout is on the chip, so fields are only ever appended.
class Persist {
public:
    void init(mbed::I2C *bus);

    int   tool() const { return record.tool; }
    float tool_length() const { return record.tool_length; }
    float tool_z() const { return record.tool_z; }
    float reference_z() const { return record.reference_z; }
    float work_offset(uint8_t wcs, uint8_t axis) const;
    float work_rotation(uint8_t wcs) const;
    float g92_offset(uint8_t axis) const;
    float user_var(uint8_t n) const;

    void set_tool(int t) { set_field(record.tool, t); }
    void set_tool_length(float mm) { set_field(record.tool_length, mm); }
    void set_tool_z(float mz) { set_field(record.tool_z, mz); }
    void set_reference_z(float mz) { set_field(record.reference_z, mz); }
    void set_work_offset(uint8_t wcs, float x, float y, float z);
    void set_work_rotation(uint8_t wcs, float deg);
    void set_g92_offset(float x, float y, float z);
    void set_user_var(uint8_t n, float v);

    static const uint8_t k_user_vars = 20;      // #501 to #520
    static const uint8_t k_work_offsets = 9;    // G54 to G59.3
    static const uint16_t k_eeprom_size = 8192; // 24C64
    static const uint16_t k_grid_addr = 1024;   // page 32..255 (7 KiB)

    bool read_blob(uint16_t addr, void *dst, unsigned len) const;
    bool write_blob(uint16_t addr, const void *src, unsigned len);
    bool erase();

private:
    struct Record {
        float tool_length;
        float work_offset[3];
        float reference_z;
        float tool_z;
        float unused;
        int   tool;
        float user_vars[k_user_vars];
        float more_work_offsets[k_work_offsets - 1][3];
        float work_rotation[k_work_offsets];
        float g92_offset[3];
    };

    template<typename T> void set_field(T &dst, T val);
    void set_vec3(float dst[3], float x, float y, float z);
    bool save_slice(const void *field, unsigned len);
    bool read_raw(uint16_t addr, void *dst, unsigned len) const;
    bool write_pages(uint16_t addr, const void *src, unsigned len);
    bool page_write(uint8_t page, uint8_t len, const uint8_t *from);

    mbed::I2C *i2c{nullptr};
    StaticSemaphore_t lock_buf{};
    mutable SemaphoreHandle_t lock{nullptr};
    Record record{};
};

extern Persist persist;
