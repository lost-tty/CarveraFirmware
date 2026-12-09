// Host test: c++ -std=c++11 -I../src/libs jobflags_test.cpp
#include "JobFlags.h"

#include <cstdio>

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

// Mirrors Program's predicates to verify packed JobFlags never disagree with Program::takes_console().
struct ProgramModel {
    bool playing = false;
    bool loaded = false;
    bool in_sub = false;
    bool ending = false;
    bool waits = false;
    enum Pause { NONE, JOB, ALL } pause = NONE;

    bool suspended() const { return pause != NONE; }
    bool busy() const { return ending || playing || in_sub; }
    bool frozen() const { return pause == ALL || (pause == JOB && !in_sub); }
    bool running() const { return busy() && !frozen(); }
    bool takes_console() const { return !playing || pause != NONE; }

    uint8_t flags() const {
        return pack_job_flags(playing, running(), suspended(), loaded, waits, takes_console());
    }
};

int main() {
    // Default boot state before Program publishes: console/manual moves allowed
    CHECK(job_flags_takes_console(JOB_CONSOLE));

    // 1. Idle (no job, no sub)
    {
        ProgramModel p;
        uint8_t f = p.flags();
        CHECK(job_flags_takes_console(f) == p.takes_console());
        CHECK(job_flags_takes_console(f));
    }

    // 2. Job freshly loaded (waiting for resume)
    {
        ProgramModel p;
        p.playing = true; p.loaded = true; p.pause = ProgramModel::JOB;
        uint8_t f = p.flags();
        CHECK(job_flags_takes_console(f) == p.takes_console());
        CHECK(job_flags_takes_console(f));
    }

    // 3. Job actively running
    {
        ProgramModel p;
        p.playing = true; p.pause = ProgramModel::NONE;
        uint8_t f = p.flags();
        CHECK(job_flags_takes_console(f) == p.takes_console());
        CHECK(!job_flags_takes_console(f));
    }

    // 4. Job paused, no subroutine running
    {
        ProgramModel p;
        p.playing = true; p.pause = ProgramModel::JOB;
        uint8_t f = p.flags();
        CHECK(job_flags_takes_console(f) == p.takes_console());
        CHECK(job_flags_takes_console(f));
    }

    // 5. Regression: main job paused (pause == JOB) while a subroutine executes (in_sub == true).
    // running() is true inside the sub, yet Program::takes_console() is true; MachineTask::post_move()
    // must agree and allow manual moves.
    {
        ProgramModel p;
        p.playing = true; p.pause = ProgramModel::JOB; p.in_sub = true;
        uint8_t f = p.flags();
        CHECK((f & JOB_PLAYING) != 0);
        CHECK((f & JOB_RUNNING) != 0);
        CHECK((f & JOB_PAUSED) != 0);
        CHECK(p.takes_console());
        CHECK(job_flags_takes_console(f) == p.takes_console());
        CHECK(job_flags_takes_console(f));
    }

    // 6. Job freshly loaded while a console subroutine executes
    {
        ProgramModel p;
        p.playing = true; p.loaded = true; p.pause = ProgramModel::JOB; p.in_sub = true;
        uint8_t f = p.flags();
        CHECK(p.takes_console());
        CHECK(job_flags_takes_console(f) == p.takes_console());
        CHECK(job_flags_takes_console(f));
    }

    // 7. Standalone subroutine (no job playing)
    {
        ProgramModel p;
        p.in_sub = true;
        uint8_t f = p.flags();
        CHECK(job_flags_takes_console(f) == p.takes_console());
        CHECK(job_flags_takes_console(f));
    }

    printf(failures ? "%d failures\n" : "all passed\n", failures);
    return failures != 0;
}
