#pragma once

#include <math.h>
#include <stdint.h>

inline float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// r(u) = start + b u + c u^2 + d u^3, u in [0, 1], mm
struct Curve {
    float b[3];
    float c[3];
    float d[3]{0.0F, 0.0F, 0.0F};
    float length;

    bool cubic() const { return d[0] != 0.0F || d[1] != 0.0F || d[2] != 0.0F; }

    void tangent(float u, float t[3]) const
    {
        for (uint8_t i = 0; i < 3; i++)
            t[i]= b[i] + (2.0F * c[i] + 3.0F * d[i] * u) * u;
    }

    void direction(float u, float t[3]) const
    {
        tangent(u, t);
        float inv= 1.0F / sqrtf(dot3(t, t));
        for (uint8_t i = 0; i < 3; i++)
            t[i]*= inv;
    }

    float speed(float u) const
    {
        float t[3];
        tangent(u, t);
        return sqrtf(dot3(t, t));
    }

    void at(const float start[3], float u, float out[3]) const
    {
        for (uint8_t i = 0; i < 3; i++)
            out[i]= start[i] + (b[i] + (c[i] + d[i] * u) * u) * u;
    }

    static Curve through(const float start[3], const float x[3], const float end[3])
    {
        Curve s;
        for (uint8_t i = 0; i < 3; i++) {
            s.b[i]= 2.0F * (x[i] - start[i]);
            s.c[i]= start[i] - 2.0F * x[i] + end[i];
        }
        s.measure();
        return s;
    }

    // sub-curve of a cubic over [u0, u1]
    Curve piece(float u0, float u1) const
    {
        Curve s;
        float w= u1 - u0, w2= w * w, w3= w2 * w;
        tangent(u0, s.b);
        for (uint8_t i = 0; i < 3; i++) {
            s.b[i]*= w;
            s.c[i]= (c[i] + 3.0F * d[i] * u0) * w2;
            s.d[i]= d[i] * w3;
        }
        s.measure();
        return s;
    }

    // interior axis reversals u in (0, 1) of a cubic, sorted and deduplicated
    uint8_t reversals(float cuts[6]) const
    {
        uint8_t n= 0;
        auto add = [&](float u) {
            if(u <= 1e-3F || u >= 1.0F - 1e-3F)
                return;
            uint8_t j= 0;
            while(j < n && cuts[j] < u)
                j++;
            if((j > 0 && u - cuts[j - 1] <= 1e-3F) || (j < n && cuts[j] - u <= 1e-3F))
                return;
            for (uint8_t i = n; i > j; i--)
                cuts[i]= cuts[i - 1];
            cuts[j]= u;
            n++;
        };
        for (uint8_t k = 0; k < 3; k++) {
            if(fabsf(b[k]) + fabsf(c[k]) + fabsf(d[k]) < 1e-5F)
                continue;
            float A= 3.0F * d[k];
            float B= 2.0F * c[k];
            float C= b[k];
            if(fabsf(A) <= 1e-7F) {
                if(fabsf(B) > 1e-9F)
                    add(-C / B);
                continue;
            }
            float disc= B * B - 4.0F * A * C;
            if(disc < 0.0F)
                continue;
            float r= sqrtf(disc);
            // Citardauq form avoids catastrophic cancellation when |A| is small
            float q= -0.5F * (B + (B >= 0.0F ? r : -r));
            if(fabsf(q) > 1e-12F) {
                add(q / A);
                add(C / q);
            }
        }
        return n;
    }

    void curvature(float u, float k[3]) const
    {
        float t[3], r2[3];
        tangent(u, t);
        for (uint8_t i = 0; i < 3; i++)
            r2[i]= 2.0F * c[i] + 6.0F * d[i] * u;
        float inv= 1.0F / dot3(t, t);
        float along= dot3(r2, t) * inv;
        for (uint8_t i = 0; i < 3; i++)
            k[i]= (r2[i] - along * t[i]) * inv;
    }

    float vertex() const
    {
        float cc= dot3(c, c);
        if(cc == 0.0F)
            return 0.0F;

        float u= -dot3(b, c) / (2.0F * cc);
        return u < 0.0F ? 0.0F : u > 1.0F ? 1.0F : u;
    }
    // a cubic's curvature has no closed peak: it is taken at this many points
    static const uint8_t k_samples= 9;

    float max_curvature() const
    {
        float k[3];
        if(!cubic()) {
            curvature(vertex(), k);
            return sqrtf(dot3(k, k));
        }
        float most= 0.0F;
        for (uint8_t j = 0; j < k_samples; j++) {
            curvature((float)j / (k_samples - 1), k);
            most= fmaxf(most, dot3(k, k));
        }
        return sqrtf(most);
    }

    // the squared speed at which no axis needs more than its acceleration to bend by k
    static float speed2(const float k[3], const float accel[3])
    {
        float v2= INFINITY;
        for (uint8_t i = 0; i < 3; i++) {
            if(k[i] == 0.0F)
                continue;

            float q= accel[i] / fabsf(k[i]);
            if(q < v2)
                v2= q;
        }
        return v2;
    }

    // an axis whose share of the direction is under this turns around there
    static constexpr float k_turning= 0.01F;

    // an axis turning around gets at most `reversal`
    float bend_limit(const float accel[3], float reversal= INFINITY) const
    {
        float v2= INFINITY;
        const float at[3]= {0.0F, vertex(), 1.0F};
        uint8_t n= cubic() ? k_samples : 3;
        for (uint8_t j = 0; j < n; j++) {
            float u= cubic() ? (float)j / (k_samples - 1) : at[j];
            float k[3], t[3], a[3];
            curvature(u, k);
            direction(u, t);
            for (uint8_t i = 0; i < 3; i++)
                a[i]= fabsf(t[i]) < k_turning && reversal < accel[i] ? reversal : accel[i];
            float q= speed2(k, a);
            if(q < v2)
                v2= q;
        }
        return sqrtf(v2);
    }

    void measure()
    {
        float sum= speed(0.0F) + speed(1.0F);
        for (uint8_t i = 1; i < 8; i++)
            sum+= 2.0F * speed(i / 8.0F);
        for (uint8_t i = 0; i < 8; i++)
            sum+= 4.0F * speed((i + 0.5F) / 8.0F);
        length= sum / 48.0F;
    }

    // the largest angle one span holds within `error` of the circle: it sits r phi^4 / 128
    // outside at its middle; 116 covers the next term up to a radian
    static float span_angle(float error, float r)
    {
        float phi= sqrtf(sqrtf(116.0F * error / r));
        return phi < 1.0F ? phi : 1.0F;
    }

    static Curve arc_span(const float start[3], const float end[3], const float centre[2],
                          float a, float bb, uint8_t p0, uint8_t p1, uint8_t p2)
    {
        float s= sinf(0.5F * (bb - a));
        float k= -(s * s) / (1.0F - s * s);
        Curve q{};
        q.c[p0]= k * ((start[p0] - centre[0]) + (end[p0] - centre[0]));
        q.c[p1]= k * ((start[p1] - centre[1]) + (end[p1] - centre[1]));
        q.b[p0]= (end[p0] - start[p0]) - q.c[p0];
        q.b[p1]= (end[p1] - start[p1]) - q.c[p1];
        q.b[p2]= end[p2] - start[p2];
        q.measure();
        return q;
    }
};

struct ArcCut {
    static constexpr float quarter= 1.57079632679F;
    float theta1, phi, margin, cross, begin, per;
    int q;
    bool ccw;
    uint32_t spans, i;

    void start(float theta0, float travel, float most, float eps= 1e-4F)
    {
        theta1= theta0 + travel;
        phi= most;
        margin= eps;
        ccw= travel > 0.0F;
        q= ccw ? (int)floorf((theta0 + margin) / quarter) + 1
               : (int)ceilf((theta0 - margin) / quarter) - 1;
        cross= (float)q * quarter;
        begin= theta0;
        piece();
    }

    bool last_piece() const { return ccw ? cross >= theta1 - margin : cross <= theta1 + margin; }
    float finish() const { return last_piece() ? theta1 : cross; }

    void piece()
    {
        spans= (uint32_t)(fabsf(finish() - begin) / phi) + 1;
        per= (finish() - begin) / (float)spans;
        i= 0;
    }

    bool next(float &a, float &b, int &axis, bool &final)
    {
        if(i == spans) {
            if(last_piece())
                return false;

            begin= cross;
            q+= ccw ? 1 : -1;
            cross= (float)q * quarter;
            piece();
        }
        a= begin + per * (float)i;
        ++i;
        bool ends_piece= i == spans;
        b= ends_piece ? finish() : begin + per * (float)i;
        final= ends_piece && last_piece();
        axis= ends_piece && !last_piece() ? q & 3 : -1;
        return true;
    }
};
