#include "libs/StatusSummary.h"
#include "libs/MachineExec.h"
#include "libs/StreamOutput.h"
#include "modules/utils/player/Player.h"

#include <cstdio>

namespace {

constexpr size_t k_report_size = 384;
constexpr size_t k_end = 3; // closing pair + NUL
char report[k_report_size];

const char *finish(size_t n, const char *close, size_t &len)
{
    while (*close)
        report[n++] = *close++;
    report[n] = '\0';
    len = n;
    return report;
}

} // namespace

const char *status_query_string(size_t &len)
{
    uint8_t state = status_merge_state(machine_exec.progress().state, player.host_state());
    size_t cap = k_report_size - k_end;
    int w = snprintf(report, cap, "<%s", state_name(state));
    size_t n = w > 0 ? ((size_t)w < cap ? (size_t)w : cap - 1) : 0;
    n += machine_exec.status_fields(report + n, cap - n);
    n += player.status_fields(report + n, cap - n);
    return finish(n, ">\n", len);
}

void status_send_query(StreamOutput *to, uint8_t type)
{
    size_t n;
    const char *s = status_query_string(n);
    to->send(type, s, n);
}

void status_send_diagnose(StreamOutput *to, uint8_t type)
{
    size_t cap = k_report_size - k_end;
    report[0] = '{';
    size_t n = 1 + machine_exec.diagnose_fields(report + 1, cap - 1);
    size_t len;
    const char *s = finish(n, "}\n", len);
    to->send(type, s, len);
}
