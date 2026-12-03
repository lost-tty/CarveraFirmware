#pragma once

#include "Curve.h"

#include <math.h>
#include <stdint.h>

// Two-stage O(1) G64 path smoother with provable worst-case Hausdorff deviation <= P:
//   1. Triangle-inequality chord merger (budget 0.25*P): merges dense micro-segments.
//   2. Closed-form 4-point C2 uniform cubic B-spline (budget 0.75*P): emits true 3D C2
//      cubic spans (continuous position, velocity, and curvature) inside the convex hull
//      of control points, with phantom-point clamping at endpoints and exact vertex flush
//      whenever a sharp corner or length mismatch would exceed the tolerance budget.
// Sink callable signature: sink(const float to[3], const Curve *c, float rate, uint32_t mark)
// where c == nullptr indicates a straight line.
class PathSmoother {
public:
    static constexpr float k_max_chord = 2.0F;      // mm: keeps cubic spans well under k_cubic_steps
    static constexpr float k_chord_share = 0.25F;   // fraction of P for Stage 1 chord merge
    static constexpr float k_spline_share = 0.75F;  // fraction of P for Stage 2 C2 B-spline
    static constexpr float k_min_cos = 0.5F;        // cos(60 deg): turns sharper than this stay exact

    bool pending() const { return c_open || q_open; }
    bool busy() const { return in_flight; }
    uint32_t since() const { return opened_us; }

    void drop()
    {
        c_open = false;
        c_err = 0.0F;
        q_open = false;
        drop_gen++;
    }

    template <typename Sink>
    void offer(const float from[3], const float to[3], float rate_in, float tol_in,
               uint32_t mark, uint32_t now_us, Sink &sink)
    {
        Guard g(in_flight);
        if (pending() && (rate_in != rate || tol_in != tol)) {
            uint8_t gen = drop_gen;
            flush_inner(sink);
            if (drop_gen != gen)
                return;
        }
        if (!pending()) {
            rate = rate_in;
            tol = tol_in;
            opened_us = now_us;
        }

        if (!c_open) {
            copy3(c_start, from);
            copy3(c_end, to);
            c_err = 0.0F;
            c_mark = mark;
            c_open = true;
            return;
        }

        // Stage 1: O(1) triangle-inequality chord merge (budget k_chord_share * tol)
        float ac[3], ab[3], bc[3];
        for (uint8_t i = 0; i < 3; i++) {
            ac[i] = to[i] - c_start[i];
            ab[i] = c_end[i] - c_start[i];
            bc[i] = to[i] - c_end[i];
        }
        float ac2 = dot3(ac, ac);
        float ab_ac = dot3(ab, ac);
        float rem = k_chord_share * tol - c_err;

        if (ac2 >= 1e-10F && ac2 <= k_max_chord * k_max_chord &&
            ab_ac >= 0.0F && ab_ac <= ac2 && rem >= 0.0F &&
            gentle_turn(ab, bc, dot3(ab, ab), dot3(bc, bc))) {
            // |ab x ac|^2 / ac2 avoids catastrophic cancellation for nearly collinear segments
            float cx = ab[1] * ac[2] - ab[2] * ac[1];
            float cy = ab[2] * ac[0] - ab[0] * ac[2];
            float cz = ab[0] * ac[1] - ab[1] * ac[0];
            float db2 = (cx * cx + cy * cy + cz * cz) / ac2;
            if (db2 <= rem * rem) {
                copy3(c_end, to);
                c_err += sqrtf(db2);
                c_mark = mark;
                return;
            }
        }

        float done_start[3], done_end[3];
        copy3(done_start, c_start);
        copy3(done_end, c_end);
        uint32_t done_mark = c_mark;

        copy3(c_start, c_end);
        copy3(c_end, to);
        c_err = 0.0F;
        c_mark = mark;

        push_chord(done_start, done_end, done_mark, sink);
    }

    template <typename Sink>
    void flush(Sink &sink)
    {
        if (in_flight || !pending())
            return;
        Guard g(in_flight);
        flush_inner(sink);
    }

private:
    struct Guard {
        bool &flag;
        explicit Guard(bool &f) : flag(f) { flag = true; }
        ~Guard() { flag = false; }
    };

    static void copy3(float dst[3], const float src[3])
    {
        dst[0] = src[0];
        dst[1] = src[1];
        dst[2] = src[2];
    }

    static float dist2(const float a[3], const float b[3])
    {
        float dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
        return dx * dx + dy * dy + dz * dz;
    }

    static bool gentle_turn(const float v1[3], const float v2[3], float l1, float l2)
    {
        float d = dot3(v1, v2);
        return d > 0.0F && d * d >= (k_min_cos * k_min_cos) * l1 * l2;
    }

    // Check vertex deviation |a - 2b + c| / 6 <= k_spline_share * tol, turn <= 60 deg,
    // chord lengths <= k_max_chord, and length ratio within 2:1 (uniform B-spline condition)
    bool smooth_corner(const float a[3], const float b[3], const float c[3]) const
    {
        float v1[3], v2[3], d2[3];
        for (uint8_t i = 0; i < 3; i++) {
            v1[i] = b[i] - a[i];
            v2[i] = c[i] - b[i];
            d2[i] = v2[i] - v1[i];
        }
        float lim = 6.0F * k_spline_share * tol;
        if (dot3(d2, d2) > lim * lim)
            return false;
        float l1 = dot3(v1, v1), l2 = dot3(v2, v2);
        float max2 = k_max_chord * k_max_chord;
        if (l1 > max2 || l2 > max2 || l1 > 4.0F * l2 || l2 > 4.0F * l1)
            return false;
        return gentle_turn(v1, v2, l1, l2);
    }

    template <typename Sink>
    void flush_inner(Sink &sink)
    {
        uint8_t gen = drop_gen;
        if (c_open) {
            c_open = false;
            c_err = 0.0F;
            push_chord(c_start, c_end, c_mark, sink);
            if (drop_gen != gen)
                return;
        }
        flush_spline(sink);
    }

    // Emit one uniform cubic B-spline span defined by (p0, p1, p2, p3), split at axis reversals
    template <typename Sink>
    void emit_span(const float p0[3], const float p1[3], const float p2[3], const float p3[3],
                   uint32_t mark, Sink &sink)
    {
        float start[3], end[3];
        Curve c;
        for (uint8_t i = 0; i < 3; i++) {
            start[i] = (p0[i] + 4.0F * p1[i] + p2[i]) * (1.0F / 6.0F);
            end[i]   = (p1[i] + 4.0F * p2[i] + p3[i]) * (1.0F / 6.0F);
            c.b[i]   = 0.5F * (p2[i] - p0[i]);
            c.c[i]   = 0.5F * (p0[i] - 2.0F * p1[i] + p2[i]);
            c.d[i]   = (-p0[i] + 3.0F * p1[i] - 3.0F * p2[i] + p3[i]) * (1.0F / 6.0F);
        }

        // Practically straight (1e-8F absorbs 1-ULP rounding of 2*p0 - p1 at ~300 mm): line fast path
        if (dot3(c.c, c.c) < 1e-8F && dot3(c.d, c.d) < 1e-8F) {
            if (dist2(start, end) >= 1e-10F)
                sink(end, nullptr, rate, mark);
            return;
        }

        c.measure();
        if (c.length < 1e-5F)
            return;

        float cuts[6];
        uint8_t n = c.reversals(cuts);
        if (n == 0) {
            sink(end, &c, rate, mark);
            return;
        }

        uint8_t gen = drop_gen;
        float u0 = 0.0F;
        for (uint8_t i = 0; i <= n; i++) {
            float u1 = (i < n) ? cuts[i] : 1.0F;
            Curve sub = c.piece(u0, u1);
            if (sub.length < 1e-5F && i < n)
                continue;
            float s1[3];
            if (i < n) c.at(start, u1, s1);
            else copy3(s1, end);
            if (sub.length >= 1e-5F) {
                sink(s1, &sub, rate, mark);
                u0 = u1;
                if (drop_gen != gen)
                    return;
            }
        }
    }

    template <typename Sink>
    void flush_spline(Sink &sink)
    {
        if (!q_open)
            return;
        float p0[3], p1[3], p2[3], p_end[3];
        copy3(p0, q[0]);
        copy3(p1, q[1]);
        copy3(p2, q[2]);
        uint32_t m = q_mark;
        q_open = false;
        for (uint8_t i = 0; i < 3; i++)
            p_end[i] = 2.0F * p2[i] - p1[i];
        emit_span(p0, p1, p2, p_end, m, sink);
    }

    template <typename Sink>
    void push_chord(const float p0[3], const float p1[3], uint32_t mark, Sink &sink)
    {
        if (dist2(p0, p1) < 1e-10F)
            return;

        if (q_open && smooth_corner(q[1], q[2], p1)) {
            // Update state BEFORE emitting so drop() during a blocking sink call cannot resurrect stale q[]
            float s0[3], s1[3], s2[3];
            copy3(s0, q[0]);
            copy3(s1, q[1]);
            copy3(s2, q[2]);
            uint32_t m = q_mark;
            copy3(q[0], s1);
            copy3(q[1], s2);
            copy3(q[2], p1);
            q_mark = mark;
            emit_span(s0, s1, s2, p1, m, sink);
            return;
        }

        uint8_t gen = drop_gen;
        flush_spline(sink);
        if (drop_gen != gen)
            return;

        // Initialize new spline with phantom start q[0] = 2*p0 - p1 so it starts at p0 with k = 0
        for (uint8_t i = 0; i < 3; i++)
            q[0][i] = 2.0F * p0[i] - p1[i];
        copy3(q[1], p0);
        copy3(q[2], p1);
        q_mark = mark;
        q_open = true;
    }

    // Stage 1: O(1) chord merger
    float c_start[3]{};
    float c_end[3]{};
    float c_err{0.0F};
    uint32_t c_mark{0};
    bool c_open{false};

    // Stage 2: 4-point C2 cubic B-spline window (q[0..2] stored; incoming p1 is q[3])
    float q[3][3]{};
    uint32_t q_mark{0};
    bool q_open{false};
    bool in_flight{false};
    uint8_t drop_gen{0};

    // Modal state
    float rate{0.0F};
    float tol{0.0F};
    uint32_t opened_us{0};
};
