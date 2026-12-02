#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include "TrajectoryGenerator.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>

// deterministic random numbers, the same on every platform (rand() is not)
static uint64_t test_rng_state = 88172645463325252ull;

static void TestSeed(uint64_t seed)
{
    test_rng_state = (seed * 2685821657736338717ull) | 1ull;
}

static double TestUniform(void)        // [0, 1)
{
    test_rng_state ^= test_rng_state >> 12;
    test_rng_state ^= test_rng_state << 25;
    test_rng_state ^= test_rng_state >> 27;
    return (double)((test_rng_state * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0);
}

static double TestLogUniform(double lo, double hi)       // spread evenly over the decades
{
    return lo * pow(hi / lo, TestUniform());
}

static double TestSign(void)
{
    return (TestUniform() < 0.5) ? -1.0 : 1.0;
}

// motion parameters drawn independently: velocity ramp v/a and jerk ramp a/j each between the bounds (s)
static void TestRandomParameters(MotionLimits *p, double ramp_v_lo, double ramp_v_hi, double ramp_j_lo, double ramp_j_hi)
{
    MotionLimitsInit(p);
    p->MaxVelocity = TestLogUniform(1.0, 1000.0);
    p->MaxAcceleration = p->MaxVelocity / TestLogUniform(ramp_v_lo, ramp_v_hi);
    p->MaxDeceleration = p->MaxVelocity / TestLogUniform(ramp_v_lo, ramp_v_hi);
    p->Jerk = fmax(p->MaxAcceleration, p->MaxDeceleration) / TestLogUniform(ramp_j_lo, ramp_j_hi);
}

// the in position window has to be wider than what one scan of full jerk moves, or the axis hunts
static void TestWindowFor(MotionLimits *p, double dt)
{
    p->InPositionWindow = fmax(1e-4, 10.0 * p->Jerk * dt * dt * dt);
}

// which jerk the optimal brake applies in a state: null an acceleration that speeds the axis up,
// release once the velocity would land on zero, come back to max_dec from beyond it, hold it, or
// raise the deceleration towards it
enum { BRAKE_NULL, BRAKE_RELEASE, BRAKE_BACK, BRAKE_HOLD, BRAKE_RAISE };

static int TestBrakePhase(double v, double a, double max_dec, double jerk)
{
    const double band = 1e-12 * max_dec;        // what "sitting on max_dec" means after a refined step

    if (a > 0.0)                            return BRAKE_NULL;
    if (v <= ((a * a) / (2.0 * jerk)))      return BRAKE_RELEASE;
    if (a < (-max_dec - band))              return BRAKE_BACK;
    if (a <= (-max_dec + band))             return BRAKE_HOLD;
    return BRAKE_RAISE;
}

// the same for the velocity window: one scan of full jerk changes the velocity by jerk*dt^2/2
static void TestVelocityWindowFor(MotionLimits *p, double dt)
{
    p->InVelocityWindow = fmax(1e-3, 10.0 * p->Jerk * dt * dt);
}

// the optimal brake integrated numerically, the independent reference for BrakeDistance. inside a
// phase the jerk is constant, so each step's polynomial is exact; the only error is a phase change
// falling inside a step, so the step is halved until the change lands on a step boundary
static double TestReferenceBrake(double v, double a, double max_dec, double jerk, double steps)
{
    if ((v < 0.0) || ((v == 0.0) && (a < 0.0)))
    {
        v = -v;
        a = -a;
    }

    const double t_total = (v / max_dec) + (2.0 * (fabs(a) + max_dec) / jerk) + 1e-6;
    const double h_full = t_total / steps;
    const double h_min = h_full * 1e-9;
    double x = 0.0;

    for (long n = 0; n < (long)(100.0 * steps); n++)
    {
        const int phase = TestBrakePhase(v, a, max_dec, jerk);
        double j_now = 0.0;
        if ((phase == BRAKE_NULL) || (phase == BRAKE_RAISE)) j_now = -jerk;
        if ((phase == BRAKE_RELEASE) || (phase == BRAKE_BACK)) j_now = jerk;

        double h = h_full;
        double a_next, v_next, x_step;
        for (;;)
        {
            a_next = a + (j_now * h);
            v_next = v + (a * h) + (0.5 * j_now * h * h);
            x_step = (v * h) + (0.5 * a * h * h) + (j_now * h * h * h / 6.0);
            const int crossed = (v_next <= 0.0) || (TestBrakePhase(v_next, a_next, max_dec, jerk) != phase);
            if (!crossed || (h <= h_min)) break;
            h *= 0.5;          // the phase changes inside this step: take a shorter one
        }

        if (phase == BRAKE_HOLD) a_next = -max_dec;
        if ((phase == BRAKE_RAISE) && (a_next <= -max_dec)) a_next = -max_dec;     // land on it, not a hair past
        if ((phase == BRAKE_BACK) && (a_next >= -max_dec)) a_next = -max_dec;
        if (v_next <= 0.0)
        {
            x += v * (h * v / (v - v_next));       // the last sliver, h is down to h_min here
            break;
        }

        x += x_step;
        v = v_next;
        a = a_next;
    }

    return x;
}

// rules every scan has to keep, against the motion parameters in force on that scan
typedef struct
{
    long scans;
    long jerk_over;             // |jerk| above the jerk parameter
    long acc_over;              // acceleration above its parameter and not coming back
    long acc_slow_return;       // above its parameter, coming back, but slower than full jerk
    long zero_crossings;        // known open item: counted, not judged
    double worst_jerk;          // relative excess
    double worst_acc;
} TestRules;

static void TestCheckScan(TestRules *r, const MotionLimits *p, MotionState s0, MotionState s1, double jerk, double dt)
{
    r->scans++;

    const double ej = (fabs(jerk) / p->Jerk) - 1.0;
    if (ej > 1e-9)
    {
        r->jerk_over++;
        if (ej > r->worst_jerk) r->worst_jerk = ej;
    }

    if ((s0.Velocity * s1.Velocity) < 0.0)
    {
        r->zero_crossings++;        // the speed shrinks then grows inside one scan, which limit applies is ambiguous
        return;
    }

    const double lim = (((s1.Acceleration * s0.Velocity) > 0.0) || (s0.Velocity == 0.0)) ? p->MaxAcceleration : p->MaxDeceleration;
    const double a0 = fabs(s0.Acceleration);
    const double a1 = fabs(s1.Acceleration);

    if (a1 > (lim * (1.0 + 1e-9)))
    {
        if (a1 > (a0 * (1.0 + 1e-12)))
        {
            r->acc_over++;
            if (((a1 / lim) - 1.0) > r->worst_acc) r->worst_acc = (a1 / lim) - 1.0;
        }
        else if (a1 > ((fmax(lim, a0 - (p->Jerk * dt)) * (1.0 + 1e-9)) + 1e-12))
        {
            r->acc_slow_return++;
        }
    }
}

static int test_failures = 0;

#define TEST_EXPECT(cond, ...) \
    do { if (!(cond)) { test_failures++; printf("  FAIL  "); printf(__VA_ARGS__); printf("\n"); } \
         else { printf("  ok    "); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define TEST_INFO(...) \
    do { printf("  info  "); printf(__VA_ARGS__); printf("\n"); } while (0)

static int TestDone(const char *name)
{
    printf("%s: %s\n", name, (test_failures == 0) ? "PASSED" : "FAILED");
    return (test_failures == 0) ? 0 : 1;
}

#endif
