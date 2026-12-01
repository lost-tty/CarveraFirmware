/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "StepCompress.h"
#include "StepStream.h"

float StepCompress::timer_hz_= 25000000.0F;
float StepCompress::tolerance_= 0.002F;

void StepCompress::configure(float timer_hz, float tolerance)
{
    timer_hz_= timer_hz;
    tolerance_= tolerance;
}

namespace {

struct Point {
    float v{0.0F};
    float a{0.0F};
    float j{0.0F};
};

// v(t) = v0 + a0 t + j0 t^2/2 + c3 t^3 + c4 t^4 + c5 t^5: v1 at D, acceleration and jerk 0
// at its ends. The distance is kept as a polynomial in tau = t / T, in units of D, in fixed
// point: a point on the leg, the shift of the polynomial to it and the solve for the time to
// a distance are integer work. A leg whose coefficients do not fit the ranges runs in float.
struct Leg {
    bool valid{false};
    float v0, a0, j0, v1, D, T, c3, c4, c5;
    double t;   // a float loses the last step
    double s;
    static const int kQ= 27;       // distance in D, time in T, both Q27 in int64
    static const int kS= 4;        // S holds 4 bits more: the shift sums it with binomials
    int64_t S[7];                  // the distance: sum of S[k] tau^k, k 1..6, Q31
    int64_t V[6], A[5], J[4];      // its first three derivatives in tau, lowest power first
    int64_t L[7];                  // located: the distance from here in x = tau - tauf
    bool qleg;                     // S fits: the fixed-point paths are open
    bool qok;                      // L fits: the solve too
    float over_T, over_D, unit_v;  // 1 / T, 1 / D, D / T
    float v, a, j, s4, s5, s6;     // at the located point
    float tf, left;
    float taylor[6];               // the float solve's distance from here, highest power first
    bool have_taylor;
    bool located;
    float hint;

    static constexpr float k_one= 134217728.0F;   // 2^27

    // c[0] + c[1] tau + ... with tau Q27, the partial sums below 2^35 by the ranges checked
    static int64_t horner(const int64_t *c, uint8_t n, int64_t tau)
    {
        int64_t p= c[n - 1];
        for (int k = n - 2; k >= 0; k--)
            p= ((p * tau) >> kQ) + c[k];

        return p;
    }
    int64_t tau_of(float tt) const
    {
        float tau= tt * over_T;
        if(!(tau > 0.0F))
            return 0;

        if(tau >= 1.0F)
            return (int64_t)1 << kQ;

        return (int64_t)(tau * k_one);
    }
    float v_at(float tt) const
    {
        if(qleg)
            return (float)horner(V, 6, tau_of(tt)) * (unit_v / k_one);

        return v0 + (a0 + (0.5F * j0 + (c3 + (c4 + c5 * tt) * tt) * tt) * tt) * tt;
    }
    float a_at(float tt) const
    {
        if(qleg)
            return (float)horner(A, 5, tau_of(tt)) * (unit_v * over_T * (4.0F / k_one));

        return a0 + (j0 + (3.0F * c3 + (4.0F * c4 + 5.0F * c5 * tt) * tt) * tt) * tt;
    }
    float j_at(float tt) const
    {
        if(qleg)
            return (float)horner(J, 4, tau_of(tt)) * (unit_v * over_T * over_T * (8.0F / k_one));

        return j0 + (6.0F * c3 + (12.0F * c4 + 20.0F * c5 * tt) * tt) * tt;
    }
    float s4_at(float tt) const
    {
        return 6.0F * c3 + (24.0F * c4 + 60.0F * c5 * tt) * tt;
    }
    bool at_end() const { return s >= D - 1e-6; }

    // T from D = T (v0 + v1) / 2 + a0 T^2 / 10 + j0 T^3 / 120
    void derive(const Point &p, const StepCompress::Target &tg)
    {
        v0= p.v;
        a0= p.a;
        j0= p.j;
        v1= tg.v1;
        D= tg.d;
        float B= 0.5F * (v0 + v1);
        if(B < 1e-3F) B= 1e-3F;
        T= D / B;
        bool ok= false;
        for (uint8_t i = 0; i < 8 && T > 0.0F; i++) {
            float f= (B + (a0 / 10.0F + j0 / 120.0F * T) * T) * T - D;
            float df= B + (a0 / 5.0F + j0 / 40.0F * T) * T;
            if(df <= 0.0F) break;
            T-= f / df;
            ok= fabsf(f) <= 1e-6F * D;
            if(ok) break;
        }
        if(!ok || T <= 0.0F) {
            // no real T with this jerk: drop it, and if the acceleration alone leaves none
            // either, bend the start to the limit
            j0= 0.0F;
            float disc= B * B + 0.4F * a0 * D;
            if(disc < 0.0F) {
                disc= 0.0F;
                a0= -2.5F * B * B / D;
            }
            T= 2.0F * D / (B + sqrtf(disc));
        }
        float dv= v1 - v0;
        float T2= T * T, T3= T2 * T;
        c3= (10.0F * dv - 6.0F * a0 * T - 1.5F * j0 * T2) / T3;
        c4= (-15.0F * dv + 8.0F * a0 * T + 1.5F * j0 * T2) / (T3 * T);
        c5= (6.0F * dv - 3.0F * a0 * T - 0.5F * j0 * T2) / (T3 * T2);

        over_T= 1.0F / T;
        over_D= D > 1e-9F ? 1.0F / D : 0.0F;
        unit_v= D * over_T;
        float T4= T3 * T;
        float cs[7]= {0.0F, v0 * T * over_D, 0.5F * a0 * T2 * over_D, j0 * T3 * over_D / 6.0F,
                      0.25F * c3 * T4 * over_D, 0.2F * c4 * T4 * T * over_D,
                      c5 * T4 * T2 * over_D / 6.0F};
        qleg= over_D != 0.0F;
        for (uint8_t k = 1; k < 7 && qleg; k++)
            qleg= fabsf(cs[k]) < 15.0F;

        if(qleg) {
            for (uint8_t k = 1; k < 7; k++) {
                float scaled= cs[k] * (k_one * (1 << kS));
                S[k]= (int64_t)(scaled + (scaled < 0.0F ? -0.5F : 0.5F));
            }
            for (uint8_t k = 1; k < 7; k++)
                V[k - 1]= (k * S[k]) >> kS;

            for (uint8_t k = 2; k < 7; k++)
                A[k - 2]= (k * (k - 1) * S[k]) >> (kS + 2);

            for (uint8_t k = 3; k < 7; k++)
                J[k - 3]= (k * (k - 1) * (k - 2) * S[k]) >> (kS + 3);
        }
        t= 0.0;
        s= 0.0;
        hint= 0.0F;
        located= false;
        valid= true;
    }

    // L from S: the Taylor shift by tauf, with the binomials
    void shift(int64_t tau)
    {
        static const int8_t binom[7][7]= {
            {1, 0, 0, 0, 0, 0, 0},  {1, 1, 0, 0, 0, 0, 0},   {1, 2, 1, 0, 0, 0, 0},
            {1, 3, 3, 1, 0, 0, 0},  {1, 4, 6, 4, 1, 0, 0},   {1, 5, 10, 10, 5, 1, 0},
            {1, 6, 15, 20, 15, 6, 1}};
        int64_t sum= 0;
        for (uint8_t k = 1; k < 7; k++) {
            int64_t p= 0;
            for (int m = 6; m >= (int)k; m--)
                p= (((p >> kS) * tau) >> (kQ - kS)) + binom[m][k] * S[m];

            L[k]= p >> kS;
            sum+= (int64_t)k * (L[k] < 0 ? -L[k] : L[k]);
        }
        qok= sum < ((int64_t)1 << (kQ + 8));
    }

    void locate()
    {
        if(located)
            return;

        float tt= (float)t;
        tf= tt;
        left= (float)(D - s);
        have_taylor= false;
        qok= false;
        if(qleg) {
            shift(tau_of(tt));
            float du= unit_v / k_one, dt= over_T;
            v= (float)L[1] * du;
            a= 2.0F * (float)L[2] * du * dt;
            j= 6.0F * (float)L[3] * du * dt * dt;
            s4= 24.0F * (float)L[4] * du * dt * dt * dt;
            s5= 120.0F * (float)L[5] * du * dt * dt * dt * dt;
            s6= 720.0F * (float)L[6] * du * dt * dt * dt * dt * dt;
        } else {
            v= v_at(tt);
            a= a_at(tt);
            j= j_at(tt);
            s4= 6.0F * c3 + (24.0F * c4 + 60.0F * c5 * tt) * tt;
            s5= 24.0F * c4 + 120.0F * c5 * tt;
            s6= 120.0F * c5;
        }
        if(v < 0.0F)
            v= 0.0F;

        located= true;
    }

    void expand()
    {
        if(have_taylor)
            return;

        taylor[0]= s6 * (1.0F / 720.0F);
        taylor[1]= s5 * (1.0F / 120.0F);
        taylor[2]= s4 * (1.0F / 24.0F);
        taylor[3]= j * (1.0F / 6.0F);
        taylor[4]= 0.5F * a;
        taylor[5]= v;
        have_taylor= true;
    }

    // The interval of a step of length L ending at leg time tt, where the speed is ve: the
    // series inverse of the distance, good while the step is short against the speed's change
    bool step_before(float len, float tt, float ve, float &dt) const
    {
        if(ve < 1e-3F)
            return false;

        float d0= len / ve;
        float r= a_at(tt) * d0 / ve;
        float q= j_at(tt) * d0 * d0 / (6.0F * ve);
        float w= s4_at(tt) * d0 * d0 * d0 / (24.0F * ve);
        if(fabsf(r) > 0.02F || fabsf(q) > 2e-3F || fabsf(w) > 1e-4F)
            return false;

        dt= d0 * (1.0F + 0.5F * r + 0.5F * r * r - q);
        return true;
    }
    // the interval of a step of length len starting here: the same series, forward
    bool step_after(float len, float &dt) const
    {
        if(v < 1e-3F)
            return false;

        float d0= len / v;
        float r= a * d0 / v;
        float q= j * d0 * d0 / (6.0F * v);
        float w= s4 * d0 * d0 * d0 / (24.0F * v);
        if(fabsf(r) > 0.02F || fabsf(q) > 2e-3F || fabsf(w) > 1e-4F)
            return false;

        dt= d0 * (1.0F - 0.5F * r + 0.5F * r * r - q);
        return true;
    }

    // Newton on the shifted polynomial from u; false when it leaves the leg
    bool solve_q(float d, float &u, float &speed) const
    {
        if(!qok)
            return false;

        float uq= u * over_T;
        float dq= d * over_D;
        if(!(uq > 0.0F) || uq > 1.0F || !(dq > 0.0F) || dq > 1.0F)
            return false;

        int64_t x= (int64_t)(uq * k_one);
        int64_t most= ((int64_t)1 << kQ) - tau_of(tf);
        int64_t Dq= (int64_t)(dq * k_one + 0.5F);
        if(x <= 0 || x > most || Dq < 1024)
            return false;

        int64_t q= 0;
        bool done= false;
        for (uint8_t i = 0; i < 8; i++) {
            int64_t p= L[6];
            q= L[6];
            for (int k = 5; k >= 1; k--) {
                p= ((p * x) >> kQ) + L[k];
                q= ((q * x) >> kQ) + p;
            }
            int64_t g= ((p * x) >> kQ) - Dq;
            if(q <= 0)
                return false;

            int64_t move= g * ((int64_t)1 << kQ) / q;
            x-= move;
            if(x <= 0 || x > most)
                return false;

            if((move < 0 ? -move : move) <= (x >> 21)) {
                done= true;
                break;
            }
        }
        if(!done)
            return false;

        speed= (float)q * (unit_v / k_one);
        u= (float)x * (T / k_one);
        return true;
    }

    __attribute__((noinline)) float time_to(float d, float step, float seed, float &speed)
    {
        if(v1 < 1e-3F && d + 0.5F * step >= left) {
            // to rest: the last step is what is left of T, no solve at v = 0
            float rest= T - tf;
            speed= 0.0F;
            return rest > 0.0F ? rest : d / 1e-3F;
        }

        float u= seed;
        if(u <= 0.0F) {
            float r= v * v + 2.0F * a * d;
            u= r > 0.0F ? 2.0F * d / (v + sqrtf(r)) : v > 1e-3F ? d / v : 1.0F;
            if(j > 0.0F && v * u < 0.5F * d) {
                float uj= cbrtf(6.0F * d / j);
                if(uj < u)
                    u= uj;
            }
            if(s4 > 0.0F && v * u < 0.5F * d) {
                float us= sqrtf(sqrtf(24.0F * d / s4));
                if(us < u)
                    u= us;
            }
        }
        // a near-zero speed with no acceleration seeds d / v, far beyond the leg
        if(u > T - tf && T > tf)
            u= T - tf;
        speed= v;
        if(solve_q(d, u, speed))
            return u;

        expand();
        for (uint8_t i = 0; i < 8; i++) {
            // p the distance, q its derivative
            float p= taylor[0], q= taylor[0];
            for (uint8_t k = 1; k < 6; k++) {
                p= p * u + taylor[k];
                q= q * u + p;
            }
            float g= p * u - d, dg= q;
            if(dg <= 0.0F)
                break;

            speed= dg;
            float move= g / dg;
            u-= move;
            if(fabsf(move) <= 4e-7F * u)
                break;
        }
        if(u > T - tf && T > tf)
            u= T - tf;
        return u > 0.0F ? u : d / (v > 1e-3F ? v : 1e-3F);
    }

    float interval_at(float d, float step, float before, float to, float speed)
    {
        float unused;
        float seed= speed > 1e-3F ? to - step / speed : 0.0F;
        return to - time_to(d - step, before, seed, unused);
    }

    uint32_t reach(float step, float tol, uint32_t most) const
    {
        if(most <= 2 || v < 1e-3F)
            return most < 2 ? most : 2;

        float bend= fabsf(3.0F * a * a - j * v);
        float n= v * v * sqrtf(4.0F * tol / (step * step * (bend + 1e-9F)));
        if(n > (float)most)
            n= (float)most;

        float tt= tf + n * step / v;
        if(tt > T)
            tt= T;

        float ve= v_at(tt), ae= a_at(tt), je= j_at(tt);
        if(ve < 1e-3F)
            return 2;

        float slow= ve < v ? ve : v;
        float bend_e= fabsf(3.0F * ae * ae - je * ve);
        if(bend_e > bend)
            bend= bend_e;

        n= slow * slow * sqrtf(4.0F * tol / (step * step * (bend + 1e-9F)));
        if(n > (float)most)
            return most;

        return n < 2.0F ? 2 : (uint32_t)n;
    }

    void advance(float d, float seconds, float last)
    {
        t+= seconds;
        s+= d;
        hint= last;
        located= false;
    }

    Point point() const
    {
        Point p;
        if(at_end()) {
            p.v= v1;
            p.a= 0.0F;
            p.j= 0.0F;
        } else {
            p.v= v_at((float)t);
            p.a= a_at((float)t);
            p.j= j_at((float)t);
        }
        return p;
    }
};

Point point;
Leg leg;

}

void StepCompress::rewind()
{
    point= Point();
    leg.valid= false;
}

float StepCompress::profile_v() { return leg.valid ? leg.point().v : point.v; }
float StepCompress::profile_a() { return leg.valid ? leg.point().a : point.a; }

static bool within(float played, float exact, float tolerance)
{
    float allow= exact * tolerance;
    if(allow < 1.0F)
        allow= 1.0F;

    return fabsf(played - exact) <= allow;
}

uint32_t StepCompress::plateau(StepStream &out, float v, const Span &s, uint32_t offset,
                               uint32_t steps)
{
    if(v < 1e-3F) {
        v= 1e-3F;
    }
    point.v= v;
    point.a= 0.0F;
    point.j= 0.0F;
    leg.valid= false;

    if(steps == 0 || out.full()) {
        return 0;
    }
    float per_mm= timer_hz_ / v;
    if(!s.curved()) {
        uint32_t interval= (uint32_t)(per_mm * s.ds + 0.5F);
        if(interval < 1)
            interval= 1;
        out.push(interval, steps, 0);
        return steps;
    }

    // a curved span's steps change length: runs whose middle stays within the tolerance
    const float half= 0.5F * tolerance_;
    uint32_t done= 0;
    while(done < steps && !out.full()) {
        uint32_t k= offset + done;
        uint32_t n= steps - done;
        if(n > 0xFFFFU)
            n= 0xFFFFU;
        float first= per_mm * s.step(k);
        uint32_t ticks= (uint32_t)(first + 0.5F);
        if(ticks < 1)
            ticks= 1;
        int32_t add= 0;
        for (;;) {
            float slope= n > 1 ? (per_mm * s.step(k + n - 1) - first) / (float)(n - 1) : 0.0F;
            float scaled= slope * (1 << StepStream::k_add_shift);
            add= (int32_t)(scaled < 0 ? scaled - 0.5F : scaled + 0.5F);
            if(n <= 2)
                break;

            float qslope= (float)add / (float)(1 << StepStream::k_add_shift);
            uint32_t m= n / 2;
            float played_mid= (float)ticks + (float)(m - 1) * qslope;
            float played_end= (float)ticks + (float)(n - 1) * qslope;
            if(within(played_mid, per_mm * s.step(k + m - 1), half) &&
               within(played_end, per_mm * s.step(k + n - 1), half))
                break;

            n= n * 5 / 8;
        }
        out.push(ticks, n, add);
        done+= n;
    }
    return done;
}

// the chain, ended at the first junction a leg from `from` would pass above its limit
static const StepCompress::Target &cut_at_junction(const StepCompress::Target &in,
                                                    const Point &from, float step)
{
    static StepCompress::Target t;
    static Leg trial;
    t= in;
    uint8_t k= 0;
    while(k < t.n) {
        if(k == 0) {
            trial.derive(from, t);
            trial.locate();
        }
        float speed;
        trial.time_to(t.at[k], step, 0.0F, speed);
        if(speed <= t.limit[k]) {
            k++;
            continue;
        }
        t.v1= t.v[k];
        t.d= t.at[k];
        t.n= k;
        k= 0;
    }
    return t;
}

// the running leg ends at v1 after d more mm
static bool runs_to(float v1, float d, float step)
{
    return leg.valid && fabsf(leg.v1 - v1) <= 1e-3F * (v1 + 1.0F)
           && fabs((leg.D - leg.s) - d) <= 0.5 * step + 1e-4;
}

uint32_t StepCompress::ramp(StepStream &out, const Target &chain, const Span &s, uint32_t offset,
                            uint32_t steps, uint32_t done)
{
    // the running leg goes on if it ends where the chain does or at one of its junctions.
    // A new leg starts from where the profile stands, so speed and acceleration stay continuous
    bool same= runs_to(chain.v1, chain.d, s.ds);
    for (uint8_t k = 0; k < chain.n && !same; k++)
        same= runs_to(chain.v[k], chain.at[k], s.ds);
    if(!same) {
        if(leg.valid) point= leg.point();
        leg.derive(point, cut_at_junction(chain, point, s.ds));
    }
    const float hz= timer_hz_;

    uint32_t i= done;
    while(i < steps) {
        if(out.full()) {
            break;
        }
        leg.locate();

        uint32_t at= offset + i;
        float step= s.step(at);
        float speed, first;
        if(!leg.step_after(step, first))
            first= leg.time_to(step, step, leg.hint, speed);

        const uint32_t first_ticks= (uint32_t)(first * hz + 0.5F);
        uint32_t ticks= first_ticks;

        uint32_t most= steps - i;
        if(most > 0xFFFFU)
            most= 0xFFFFU;
        if(most < 2) {
            out.push(ticks, 1, 0);
            leg.advance(step, first, first);
            i++;
            continue;
        }

        const float half= 0.5F * tolerance_;
        uint32_t n= leg.reach(step, tolerance_, most);
        float d, total, last;
        float total_seed= 0.0F;
        int32_t add;
        for (;;) {
            d= s.dist(at, at + n);
            float last_step= s.step(at + n - 1);
            total= leg.time_to(d, last_step, total_seed, speed);
            last= total - first;
            float mean= total / (float)n * hz;
            if(n > 2) {
                // the end's speed from the solve, the last interval from the series there
                if(!leg.step_before(last_step, leg.tf + total, speed, last))
                    last= leg.interval_at(d, last_step, s.step(at + n - 2), total, speed);

                float t0= mean - 0.5F * (last - first) * hz + 0.5F;
                ticks= t0 > 1.0F ? (uint32_t)t0 : 1;
            } else {
                ticks= first_ticks;
            }
            float fit= 2.0F * (mean - (float)ticks) / (float)(n - 1);
            float scaled= fit * (1 << StepStream::k_add_shift);
            add= (int32_t)(scaled < 0 ? scaled - 0.5F : scaled + 0.5F);
            if(n == 2)
                break;

            // the line misses the first and the last interval by the same amount; a cubic
            // error peaks at 0.21 of the run
            float slope= (float)add / (1 << StepStream::k_add_shift);
            float e= fabsf(mean - 0.5F * (first + last) * hz);
            e+= 0.5F * (float)(n - 1) / (1 << StepStream::k_add_shift);
            bool ok= e <= fmaxf(1.0F, half * hz * fminf(first, last));
            if(ok && n > 8) {
                uint32_t m= (uint32_t)(0.211F * (float)n) + 1;
                float dm= s.dist(at, at + m);
                float mid_step= s.step(at + m - 1);
                // the line's time of step m seeds the solve: within tolerance it is a round away
                float seed= ((float)ticks * (float)m + 0.5F * slope * (float)m * (float)(m - 1))
                            / hz;
                float to= leg.time_to(dm, mid_step, seed, speed);
                float mid;
                if(!leg.step_before(mid_step, leg.tf + to, speed, mid))
                    mid= leg.interval_at(dm, mid_step, mid_step, to, speed);

                ok= within((float)ticks + (float)(m - 1) * slope, mid * hz, half);
            }
            if(ok)
                break;

            uint32_t shorter= n * 5 / 8;
            if(shorter < 2)
                shorter= 2;

            total_seed= total * (float)shorter / (float)n;
            n= shorter;
        }

        out.push(ticks, n, add);
        leg.advance(d, total, last);
        i+= n;
    }
    return i;
}
