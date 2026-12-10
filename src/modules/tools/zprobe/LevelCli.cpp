#include "modules/utils/simpleshell/SimpleShell.h"
#include "libs/MachineTelemetry.h"
#include "libs/StreamOutput.h"

#include <cstdint>
#include <string>

static void level_cmd(void *, const char *, std::string, StreamOutput *stream)
{
    MachineTelemetry::LevelGridInfo g;
    MachineTelemetry::get_level_info(g);
    if (!g.valid) {
        stream->printf("off\n");
        return;
    }
    stream->printf("%s %u %u %.3f %.3f %.3f %.3f %.3f\n",
                   g.active ? "on" : "paused", g.nx, g.ny, g.x_start, g.y_start, g.x_size, g.y_size, g.max_delta);
    for (uint8_t y = 0; y < g.ny; ++y) {
        for (uint8_t x0 = 0; x0 < g.nx; x0 += 8) {
            float chunk[8];
            uint8_t n = (g.nx - x0) < 8 ? (g.nx - x0) : 8;
            if (!MachineTelemetry::get_level_chunk(g.nx, g.ny, y, x0, chunk, n)) {
                if (x0 > 0) stream->printf("\n");
                return;
            }
            for (uint8_t i = 0; i < n; ++i)
                stream->printf((x0 + i) ? " %.4f" : "%.4f", chunk[i]);
        }
        stream->printf("\n");
    }
}

static const SimpleShell::Command k_cmds[] = {
    { "level", level_cmd, "level - show active bed-leveling grid", SimpleShell::QUERY },
    { nullptr, nullptr, nullptr, SimpleShell::ACTION },
};
static SimpleShell::AutoTable k_reg(k_cmds);
