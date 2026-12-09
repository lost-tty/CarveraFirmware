#pragma once

#include <cstdint>

// Execution-side view of job playback state, published by the player (in-process
// via Program today, over UART from a host MCU on a two-MCU split).
enum JobFlag : uint8_t {
    JOB_PLAYING = 1 << 0, // job file active (loaded, running, or paused)
    JOB_RUNNING = 1 << 1, // job or script actively executing (not frozen)
    JOB_WAIT    = 1 << 2, // player waiting on motion drain or fence
    JOB_CONSOLE = 1 << 3, // console / manual moves allowed (Program::takes_console())
};

inline uint8_t pack_job_flags(bool playing, bool running,
                              bool waits_for_blocks, bool takes_console)
{
    uint8_t flags = 0;
    if (playing)                flags |= JOB_PLAYING;
    if (running)                flags |= JOB_RUNNING;
    if (waits_for_blocks)       flags |= JOB_WAIT;
    if (takes_console)          flags |= JOB_CONSOLE;
    return flags;
}

inline bool job_flags_takes_console(uint8_t flags)
{
    return (flags & JOB_CONSOLE) != 0;
}
