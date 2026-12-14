#include "profile4.h"
#include <float.h>
#include <string.h>

/* Mu et al., China Mechanical Engineering 18(19), 2007, ss. 2-3.
 * Solve directly on the sample grid instead of rounding polynomial roots. */
static const uint8_t duration_id[15] = {0,1,0,2,0,1,0,3,0,1,0,2,0,1,0};
static const int8_t sign_d[15] = {1,0,-1,0,-1,0,1,0,-1,0,1,0,1,0,-1};

static double smaller(double x, double y) { return x < y ? x : y; }

/* Unit-snap peaks for this symmetric shape:
 * J=p, A=p(p+q), V=A(2p+q+r), S=V(4p+2q+r+s).
 * Include only constraints that vary with the current duration.
 * Previously fixed limits remain enforced by the running snap cap. */
static double capacity(const Profile4 *m, const Profile4Limits *l,
                       unsigned stage, uint32_t candidate)
{
    double p = (stage == 0 ? candidate : m->ticks[0]) * m->period;
    double q = (stage == 1 ? candidate : m->ticks[1]) * m->period;
    double r = (stage == 2 ? candidate : m->ticks[2]) * m->period;
    double s = (stage == 3 ? candidate : m->ticks[3]) * m->period;
    double a = p * (p + q);
    double v = a * (2*p + q + r);
    double cap = m->distance / (v * (4*p + 2*q + r + s));
    if (stage <= 2) cap = smaller(cap, l->velocity / v);
    if (stage <= 1) cap = smaller(cap, l->acceleration / a);
    if (stage == 0) cap = smaller(cap, l->jerk / p);
    return cap;
}

/* Evaluate eq. (1) from a segment boundary, never integrate rounded counts. */
static void evaluate(const Profile4State *b, double d, double t, Profile4State *y)
{
    y->position = b->position + t*(b->velocity + t*(b->acceleration/2.0
                + t*(b->jerk/6.0 + t*d/24.0)));
    y->velocity = b->velocity + t*(b->acceleration + t*(b->jerk/2.0 + t*d/6.0));
    y->acceleration = b->acceleration + t*(b->jerk + t*d/2.0);
    y->jerk = b->jerk + t*d;
}

static int positive(double x) { return x > 0.0 && x <= DBL_MAX; }

int Profile4_Plan(Profile4 *m, double distance, double period,
                  const Profile4Limits *l)
{
    static const uint8_t repeats[4] = {8,4,2,1};
    unsigned i;
    double d;
    if (!m || !l) return 0;
    memset(m, 0, sizeof(*m));
    if (!(distance >= -DBL_MAX && distance <= DBL_MAX) ||
        !positive(period) || !positive(l->velocity) ||
        !positive(l->acceleration) || !positive(l->jerk) ||
        !positive(l->snap)) return 0;
    m->period = period;
    if (distance == 0.0) return 1;
    m->distance = distance < 0 ? -distance : distance;
    d = l->snap;

    /* First integer tick at which one active limit is met or exceeded.
     * Round up, then reduce snap before solving the next stage.
     * Exponential bracketing and binary search: bounded, no cubic solver. */
    for (i = 0; i < 4; ++i)
    {
        uint32_t limit = (UINT32_MAX - m->total_ticks) / repeats[i];
        uint32_t lo = 0, hi = 1;
        double threshold = d * (1.0 + 16.0 * DBL_EPSILON);
        if (i && capacity(m,l,i,0) <= threshold) continue;
        /* Table 2 uses 13 rather than 12 ticks for tj at the exact
         * acceleration boundary (48 ms / 4 ms). For nonzero plateaus
         * tj, ta require headroom at the next derivative limit.
         * Never extend an absent plateau or an exact distance fit. */
        if (!limit) return 0;
        while (capacity(m,l,i,hi) > threshold)
        {
            if (hi == limit) return 0;
            lo = hi;
            hi = hi > limit/2 ? limit : hi*2;
        }
        while (hi - lo > 1)
        {
            uint32_t mid = lo + (hi - lo)/2;
            if (capacity(m,l,i,mid) > threshold) lo = mid;
            else hi = mid;
        }
        if ((i == 1 || i == 2) && hi < limit)
        {
            double cap = capacity(m,l,i,hi);
            double p = m->ticks[0] * period;
            double q = (i == 1 ? hi : m->ticks[1]) * period;
            double a = d*p*(p+q);
            double ratio = i == 1 ? a/l->acceleration :
                           a*(2*p+q+hi*period)/l->velocity;
            double span = 4*p + 2*q + (i == 2 ? hi*period : 0.0);
            double travel = a*(span-2*p-q)*span;
            if (cap >= d*(1.0-16.0*DBL_EPSILON) &&
                ratio >= 1.0-16.0*DBL_EPSILON &&
                travel < m->distance*(1.0-16.0*DBL_EPSILON))
                ++hi;
        }
        m->ticks[i] = hi;
        m->total_ticks += hi * repeats[i];
        d = smaller(d, capacity(m,l,i,hi));
        if (!positive(d)) return 0;
    }
    /* Refit distance with all four quantized durations fixed. */
    d = capacity(m,l,3,m->ticks[3]);
    if (!positive(d) || d > l->snap*(1.0 + 1e-12)) return 0;
    m->distance = distance;
    m->snap = distance < 0 ? -d : d;
    for (i = 0; i < 14; ++i)
        evaluate(&m->edge[i], sign_d[i]*m->snap,
                 m->ticks[duration_id[i]]*period, &m->edge[i+1]);
    return 1;
}

unsigned Profile4_Sample(const Profile4 *m, uint32_t tick, Profile4State *out)
{
    unsigned i;
    if (tick < m->total_ticks)
    {
        for (i = 0; i < 15; ++i)
        {
            uint32_t n = m->ticks[duration_id[i]];
            if (tick < n)
            {
                evaluate(&m->edge[i], sign_d[i]*m->snap, tick*m->period, out);
                return i+1;
            }
            tick -= n;
        }
    }
    out->position = m->distance;
    out->velocity = out->acceleration = out->jerk = 0.0;
    return 0;
}

