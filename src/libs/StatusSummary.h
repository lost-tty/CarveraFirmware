#pragma once

#include <cstdint>

// Status summary monoid: MachineSummary ⊕ HostSummary -> combined GRBL status.
// State forms a join-semilattice with identity IDLE (0):
//   IDLE < RUN < SUSPEND < JOG < HOLD < HOME < ALARM < SLEEP
// Fields form a free monoid under concatenation of "|TAG:val" fragments (identity "").
inline uint8_t status_state_rank(uint8_t s)
{
    static const uint8_t rank[] = {
        /* IDLE    = 0 */ 0,
        /* RUN     = 1 */ 1,
        /* HOLD    = 2 */ 4,
        /* HOME    = 3 */ 5,
        /* ALARM   = 4 */ 6,
        /* SLEEP   = 5 */ 7,
        /* SUSPEND = 6 */ 2,
        /* WAIT    = 7 */ 1,
        /* JOG     = 8 */ 3,
    };
    return s < sizeof(rank) ? rank[s] : 0;
}

inline uint8_t status_merge_state(uint8_t a, uint8_t b)
{
    return status_state_rank(b) > status_state_rank(a) ? b : a;
}
