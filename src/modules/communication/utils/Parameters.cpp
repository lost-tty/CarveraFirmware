#include "Parameters.h"

#include "libs/MachineExec.h"
#include "libs/StreamOutput.h"
#include "Player.h"
#include "Program.h"

#include <cstring>

bool Parameters::has(int n) const
{
    if (n >= 101 && n <= 120) return true;
    if (n >= 151 && n <= 156) return true;
    if (n == 3033) return true;
    return machine_exec.has_param(n);
}

bool Parameters::get(int n, float &v) const
{
    if (n >= 101 && n <= 120) {
        v = local[n - 101];
        return true;
    }
    if (n >= 151 && n <= 156) {
        v = probe[n - 151];
        return true;
    }
    if (n == 3033) {
        v = player.m1_stops_program();
        return true;
    }

    ParamResult r = machine_exec.read_param(n, v);
    if (r == ParamResult::WAIT)
        behind_ = true;
    return r == ParamResult::OK;
}

bool Parameters::has_named(const char *name) const
{
    if (strcmp(name, "_playing") == 0 || strcmp(name, "_cycle_initial") == 0
        || strcmp(name, "_motion_mode") == 0)
        return true;
    return machine_exec.has_named_param(name);
}

bool Parameters::get_named(const char *name, float &v) const
{
    if (strcmp(name, "_playing") == 0) {
        v = (float)program.playing();
        return true;
    }
    if (strcmp(name, "_cycle_initial") == 0) {
        v = program.get_cycle_initial();
        return true;
    }
    if (strcmp(name, "_motion_mode") == 0) {
        v = program.get_modal_command();
        return true;
    }

    ParamResult r = machine_exec.read_named_param(name, v);
    if (r == ParamResult::WAIT)
        behind_ = true;
    return r == ParamResult::OK;
}

bool Parameters::set_named(const char *name, float v, std::string &err)
{
    if (strcmp(name, "_motion_mode") != 0)
        return false;

    if (!program.set_modal_command(unsigned(v))) {
        err = "bad value for #<_motion_mode>";
        return false;
    }
    return true;
}

void Parameters::list_named(StreamOutput *stream)
{
    stream->printf("%-22s %.4f\n", "_playing", (float)program.playing());
    stream->printf("%-22s %.4f\n", "_cycle_initial", program.get_cycle_initial());
    stream->printf("%-22s %.4f\n", "_motion_mode", (float)program.get_modal_command());
    char name[gcode::MAX_PARAM_NAME];
    float value = 0.0f;
    for (unsigned i = 0; machine_exec.read_named_param_at(i, name, sizeof(name), value); i++)
        stream->printf("%-22s %.4f\n", name, value);
}

bool Parameters::set(int n, float v)
{
    if (n >= 101 && n <= 120) {
        local[n - 101] = v;
        return true;
    }
    if (n >= 151 && n <= 156) {
        probe[n - 151] = v;
        return true;
    }
    return machine_exec.write_param(n, v);
}
