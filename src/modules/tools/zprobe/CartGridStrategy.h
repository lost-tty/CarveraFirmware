#pragma once

#include "LevelingStrategy.h"
#include "libs/McodeRegistry.h"

#include <cstdint>

namespace MachineTelemetry { struct LevelGridInfo; }
class Gcode;

class CartGridStrategy : public LevelingStrategy
{
public:
    static constexpr uint16_t MAX_CELLS = 225; // up to 15x15 (or e.g. 25x9)

    CartGridStrategy(ZProbe *zprobe);
    ~CartGridStrategy() override;
    bool handleGcode(Gcode *gcode) override;
    bool handleConfig() override;
    void register_mcodes() override;

    void clear_bed(Gcode *);
    void grid_begin_gcode(Gcode *);
    void grid_point_gcode(Gcode *);
    void grid_apply_gcode(Gcode *);
    void save_grid_gcode(Gcode *);
    void load_grid_gcode(Gcode *);
    static void get_info(MachineTelemetry::LevelGridInfo &out);
    static bool get_chunk(uint8_t nx, uint8_t ny, uint8_t y, uint8_t x0, float *out, uint8_t n);

private:
    McodeRegistry::Mcode m370, m371, m372, m373, m374, m375, m561;
    static CartGridStrategy *instance;

    void setAdjustFunction(bool on);
    void print_bed_level();
    void doCompensation(float *target, bool inverse, bool debug);
    void reset_bed_level();
    bool grid_valid() const;
    void save_grid(bool enabled);
    void erase_grid();
    bool load_grid(bool *enabled_out = nullptr);

    float damping_interval;
    float height_limit, dampening_start;

    float x_start, y_start;
    float x_size, y_size;
    uint8_t current_grid_x_size{0};
    uint8_t current_grid_y_size{0};
    float grid[MAX_CELLS];
};
