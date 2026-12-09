/*
    Rectangular bed-leveling grid compensation strategy.
    Probing is performed by the auto_level macro using:
      M371 X<x0> Y<y0> A<w> B<d> I<nx> J<ny>  begin a new grid
      M372 I<ix> J<iy> Z<delta>               store one probed grid point
      M373 [S0|S1]                            enable (default/S1) or pause (S0) compensation
      M370 / M561                             clear grid and disable compensation
      M374 / M374.1                           save / erase grid in EEPROM
      M375 / M375.1                           load from EEPROM / print grid
      level                                   SimpleShell query for active grid
*/

#include "CartGridStrategy.h"

#include "FreeRTOS.h"
#include "task.h"
#include "Kernel.h"
#include "Persist.h"
#include "Robot.h"
#include "MachineTask.h"
#include "Logging.h"
#include "StreamOutput.h"
#include "Gcode.h"
#include "ZProbeConfig.h"
#include "nuts_bolts.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>

CONFIG_KEYS(cartgrid_config_keys, CartGridConfigT, CART_GRID_CONFIG);
CONFIG_GROUPS(cart_grid_strategy_config_groups,
    CFG_GROUP("leveling-strategy.rectangular-grid", cartgrid_config_keys, CartGridConfigT,
              nullptr));

CartGridStrategy::CartGridStrategy(ZProbe *zprobe) : LevelingStrategy(zprobe) {}

bool CartGridStrategy::handleConfig()
{
    const CartGridConfigT &cfg = cartgrid_cfg();
    height_limit = cfg.height_limit;
    dampening_start = cfg.dampening_start;
    damping_interval = (!std::isnan(height_limit) && !std::isnan(dampening_start))
        ? (height_limit - dampening_start) : NAN;

    x_start = y_start = x_size = y_size = 0.0f;
    reset_bed_level();

    bool was_enabled = false;
    if(load_grid(&was_enabled) && was_enabled) {
        setAdjustFunction(true);
    }
    return true;
}

struct GridHeader {
    uint32_t magic;
    uint8_t nx, ny;
    uint8_t enabled;
    uint8_t pad;
    float x_start, y_start, x_size, y_size, max_delta;
    uint32_t checksum;
};
static_assert(sizeof(GridHeader) == 32, "GridHeader fits in one EEPROM page");
static constexpr uint32_t GRID_MAGIC = 0x43475233u; // "CGR3"

static uint32_t grid_checksum(const GridHeader &hdr, const float *data, size_t count)
{
    uint32_t h = 2166136261u;
    auto mix = [&](const void *src, size_t n) {
        const uint8_t *p = (const uint8_t *)src;
        for(size_t i = 0; i < n; i++) {
            h ^= p[i];
            h *= 16777619u;
        }
    };
    mix(&hdr, offsetof(GridHeader, checksum));
    mix(data, count * sizeof(float));
    return h;
}

bool CartGridStrategy::grid_valid() const
{
    if(current_grid_x_size < 2 || current_grid_y_size < 2) return false;
    size_t count = (size_t)current_grid_x_size * current_grid_y_size;
    if(count > MAX_CELLS) return false;
    for(size_t i = 0; i < count; i++) {
        if(!std::isfinite(grid[i])) return false;
    }
    return true;
}

void CartGridStrategy::erase_grid()
{
    GridHeader zero{};
    persist.write_blob(Persist::k_grid_addr, &zero, sizeof(zero));
}

void CartGridStrategy::save_grid(bool enabled)
{
    if(!grid_valid()) {
        printk("error:No grid to save\n");
        return;
    }
    size_t count = (size_t)current_grid_x_size * current_grid_y_size;
    GridHeader hdr{
        GRID_MAGIC, current_grid_x_size, current_grid_y_size,
        (uint8_t)(enabled ? 1 : 0), 0,
        x_start, y_start, x_size, y_size, THEROBOT.get_max_delta(), 0
    };
    hdr.checksum = grid_checksum(hdr, grid, count);
    bool ok = persist.write_blob(Persist::k_grid_addr + sizeof(GridHeader), grid, count * sizeof(float)) &&
              persist.write_blob(Persist::k_grid_addr, &hdr, sizeof(hdr));
    if(!ok) {
        printk("error:Failed to save grid to EEPROM\n");
        return;
    }
    printk("grid saved to EEPROM (%dx%d, %s)\n", current_grid_x_size, current_grid_y_size,
           enabled ? "on" : "paused");
}

bool CartGridStrategy::load_grid(bool *enabled_out)
{
    GridHeader hdr{};
    if(!persist.read_blob(Persist::k_grid_addr, &hdr, sizeof(hdr)) || hdr.magic != GRID_MAGIC) {
        return false;
    }
    size_t count = (size_t)hdr.nx * hdr.ny;
    if(hdr.nx < 2 || hdr.ny < 2 || count > MAX_CELLS ||
       !std::isfinite(hdr.x_start) || !std::isfinite(hdr.y_start) ||
       !std::isfinite(hdr.x_size) || !std::isfinite(hdr.y_size) ||
       !std::isfinite(hdr.max_delta) || hdr.x_size == 0.0f || hdr.y_size == 0.0f) {
        return false;
    }

    setAdjustFunction(false);
    reset_bed_level();
    if(!persist.read_blob(Persist::k_grid_addr + sizeof(GridHeader), grid, count * sizeof(float)) ||
       grid_checksum(hdr, grid, count) != hdr.checksum) {
        reset_bed_level();
        return false;
    }
    for(size_t i = 0; i < count; i++) {
        if(!std::isfinite(grid[i])) {
            reset_bed_level();
            return false;
        }
    }

    current_grid_x_size = hdr.nx;
    current_grid_y_size = hdr.ny;
    x_start = hdr.x_start;
    y_start = hdr.y_start;
    x_size = hdr.x_size;
    y_size = hdr.y_size;
    THEROBOT.set_max_delta(hdr.max_delta);
    if(enabled_out != nullptr) *enabled_out = (hdr.enabled != 0);
    printk("grid loaded from EEPROM: %dx%d at (%.2f, %.2f) size (%.2f, %.2f) [%s]\n",
           hdr.nx, hdr.ny, x_start, y_start, x_size, y_size, hdr.enabled ? "on" : "paused");
    return true;
}

void CartGridStrategy::register_mcodes()
{
    ADD_MCODE(m370, 370, BARRIER, CartGridStrategy::clear_bed);
    ADD_MCODE(m371, 371, BARRIER, CartGridStrategy::grid_begin_gcode);
    ADD_MCODE(m372, 372, BARRIER, CartGridStrategy::grid_point_gcode);
    ADD_MCODE(m373, 373, BARRIER, CartGridStrategy::grid_apply_gcode);
    ADD_MCODE(m561, 561, BARRIER, CartGridStrategy::clear_bed);
    ADD_MCODE(m374, 374, BARRIER, CartGridStrategy::save_grid_gcode);
    ADD_MCODE(m375, 375, BARRIER, CartGridStrategy::load_grid_gcode);
    static const SimpleShell::Command k_cmds[] = {
        { "level", level_command, "level - show active bed-leveling grid", SimpleShell::QUERY },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(level_cmd, k_cmds, this);
}

void CartGridStrategy::level_command(void *self, const char *, std::string, StreamOutput *stream)
{
    auto *s = static_cast<CartGridStrategy *>(self);
    uint8_t nx, ny;
    float xs, ys, xsz, ysz, md;
    bool valid = false, active = false;
    {
        vTaskSuspendAll();
        nx = s->current_grid_x_size;
        ny = s->current_grid_y_size;
        if(s->grid_valid()) {
            valid = true;
            active = THEROBOT.is_compensating();
            xs = s->x_start; ys = s->y_start;
            xsz = s->x_size; ysz = s->y_size;
            md = THEROBOT.get_max_delta();
        }
        xTaskResumeAll();
    }
    if(!valid) {
        stream->printf("off\n");
        return;
    }
    stream->printf("%s %u %u %.3f %.3f %.3f %.3f %.3f\n",
                   active ? "on" : "paused", nx, ny, xs, ys, xsz, ysz, md);
    for (uint8_t y = 0; y < ny; y++) {
        for (uint8_t x0 = 0; x0 < nx; x0 += 8) {
            float chunk[8];
            uint8_t n = (nx - x0) < 8 ? (nx - x0) : 8;
            vTaskSuspendAll();
            if(s->current_grid_x_size == nx && s->current_grid_y_size == ny) {
                for(uint8_t i = 0; i < n; i++) {
                    float v = s->grid[x0 + i + (size_t)nx * y];
                    if(!std::isfinite(v)) { valid = false; break; }
                    chunk[i] = v;
                }
            } else {
                valid = false;
            }
            xTaskResumeAll();
            if(!valid) {
                if(x0 > 0) stream->printf("\n");
                return;
            }
            for(uint8_t i = 0; i < n; i++) {
                stream->printf((x0 + i) ? " %.4f" : "%.4f", chunk[i]);
            }
        }
        stream->printf("\n");
    }
}

// M370, M561: clear the bed and erase saved EEPROM grid
void CartGridStrategy::clear_bed(Gcode *)
{
    setAdjustFunction(false);
    reset_bed_level();
    erase_grid();
    printk("grid cleared and disabled\n");
}

// M371 X<x0> Y<y0> A<w> B<d> I<nx> J<ny>: start a macro-probed grid
void CartGridStrategy::grid_begin_gcode(Gcode *gc)
{
    setAdjustFunction(false);
    reset_bed_level();

    if(!gc->has_letter('X') || !gc->has_letter('Y') ||
       !gc->has_letter('A') || !gc->has_letter('B') ||
       !gc->has_letter('I') || !gc->has_letter('J')) {
        printk("M371 requires X Y A B I J\n");
        machine_task.halt(PROBE_FAIL, "invalid grid");
        return;
    }
    float xs = gc->get_value('X');
    float ys = gc->get_value('Y');
    float w = gc->get_value('A');
    float d = gc->get_value('B');
    int nx = gc->get_int('I');
    int ny = gc->get_int('J');
    if(!std::isfinite(xs) || !std::isfinite(ys) ||
       !std::isfinite(w) || !std::isfinite(d) || w == 0.0f || d == 0.0f ||
       nx < 2 || ny < 2 || nx > 255 || ny > 255 || (size_t)nx * ny > MAX_CELLS) {
        printk("M371 invalid grid (%dx%d, max %u cells)\n", nx, ny, (unsigned)MAX_CELLS);
        machine_task.halt(PROBE_FAIL, "invalid grid");
        return;
    }
    x_start = xs;
    y_start = ys;
    x_size = w;
    y_size = d;
    current_grid_x_size = (uint8_t)nx;
    current_grid_y_size = (uint8_t)ny;
    reset_bed_level();
}

// M372 I<ix> J<iy> Z<delta>: store one probed grid point
void CartGridStrategy::grid_point_gcode(Gcode *gc)
{
    if(!gc->has_letter('I') || !gc->has_letter('J') || !gc->has_letter('Z')) return;
    int ix = gc->get_int('I');
    int iy = gc->get_int('J');
    float z = gc->get_value('Z');
    if(ix < 0 || ix >= current_grid_x_size || iy < 0 || iy >= current_grid_y_size || !std::isfinite(z)) return;
    grid[ix + (size_t)current_grid_x_size * iy] = z;
}

// M373 [S0|S1]: enable (default/S1) or pause (S0) compensation without clearing the grid
void CartGridStrategy::grid_apply_gcode(Gcode *gc)
{
    if(gc->has_letter('S') && gc->get_int('S') == 0) {
        setAdjustFunction(false);
        if(grid_valid()) save_grid(false);
        printk("leveling paused (grid retained)\n");
        return;
    }
    if(!grid_valid()) {
        printk("M373: grid incomplete\n");
        return;
    }
    size_t count = (size_t)current_grid_x_size * current_grid_y_size;
    float z_min = grid[0], z_max = grid[0];
    for(size_t i = 1; i < count; i++) {
        if(grid[i] < z_min) z_min = grid[i];
        if(grid[i] > z_max) z_max = grid[i];
    }
    THEROBOT.set_max_delta(z_max - z_min);
    setAdjustFunction(true);
    save_grid(true);
    print_bed_level();
}

// M374: save the grid to EEPROM, M374.1: erase the saved grid
void CartGridStrategy::save_grid_gcode(Gcode *gcode)
{
    if(gcode->subcode() == 1) {
        erase_grid();
        printk("saved grid erased from EEPROM\n");
        return;
    }
    save_grid(THEROBOT.is_compensating());
}

// M375: load the grid from EEPROM and enable, M375.1: print current grid
void CartGridStrategy::load_grid_gcode(Gcode *gcode)
{
    if(gcode->subcode() == 1) {
        print_bed_level();
        return;
    }
    bool was_enabled = false;
    if(load_grid(&was_enabled)) {
        setAdjustFunction(true);
        if(!was_enabled) save_grid(true);
    }
}

bool CartGridStrategy::handleGcode(Gcode *)
{
    return false;
}

static CartGridStrategy *active_cart_grid = nullptr;

void CartGridStrategy::setAdjustFunction(bool on)
{
    if(on) {
        active_cart_grid = this;
        THEROBOT.set_compensation([](float *target, bool inverse, bool debug) {
            active_cart_grid->doCompensation(target, inverse, debug);
        });
    } else {
        THEROBOT.clear_compensation();
    }
}

void CartGridStrategy::doCompensation(float *target, bool inverse, bool debug)
{
    float scale = 1.0f;
    if (!std::isnan(damping_interval)) {
        if(target[Z_AXIS] <= height_limit) {
            if(target[Z_AXIS] >= dampening_start) {
                scale = 1.0f - ((target[Z_AXIS] - dampening_start) / damping_interval);
            }
        } else {
            return;
        }
    }

    float min_x = std::min(x_start, x_start + x_size);
    float max_x = std::max(x_start, x_start + x_size);
    float min_y = std::min(y_start, y_start + y_size);
    float max_y = std::max(y_start, y_start + y_size);

    float x_target = target[X_AXIS];
    float y_target = target[Y_AXIS];

    if (x_target < min_x - 0.001f || x_target > max_x + 0.001f ||
        y_target < min_y - 0.001f || y_target > max_y + 0.001f) {
        return;
    }

    float grid_x = std::max(0.001f, std::min(current_grid_x_size - 1.001f,
        (x_target - x_start) / (x_size / (current_grid_x_size - 1))));
    float grid_y = std::max(0.001f, std::min(current_grid_y_size - 1.001f,
        (y_target - y_start) / (y_size / (current_grid_y_size - 1))));
    int floor_x = floorf(grid_x);
    int floor_y = floorf(grid_y);
    float ratio_x = grid_x - floor_x;
    float ratio_y = grid_y - floor_y;
    float z1 = grid[floor_x + floor_y * current_grid_x_size];
    float z2 = grid[floor_x + (floor_y + 1) * current_grid_x_size];
    float z3 = grid[(floor_x + 1) + floor_y * current_grid_x_size];
    float z4 = grid[(floor_x + 1) + (floor_y + 1) * current_grid_x_size];
    float left = (1.0f - ratio_y) * z1 + ratio_y * z2;
    float right = (1.0f - ratio_y) * z3 + ratio_y * z4;
    float offset = (1.0f - ratio_x) * left + ratio_x * right;

    if(std::isnan(offset)) return;

    if (inverse) {
        target[Z_AXIS] -= offset * scale;
    } else {
        target[Z_AXIS] += offset * scale;
    }

    if(debug) {
        printk("//DEBUG: grid_x=%f grid_y=%f offset=%f scale=%f\n", grid_x, grid_y, offset, scale);
    }
}

void CartGridStrategy::print_bed_level()
{
    for (int y = 0; y < current_grid_y_size; y++) {
        for (int x = 0; x < current_grid_x_size; x++) {
            printk("%1.4f ", grid[x + (current_grid_x_size * y)]);
        }
        printk("\n");
    }
}

void CartGridStrategy::reset_bed_level()
{
    for (uint16_t i = 0; i < MAX_CELLS; i++) grid[i] = NAN;
    THEROBOT.set_max_delta(0.0f);
}
