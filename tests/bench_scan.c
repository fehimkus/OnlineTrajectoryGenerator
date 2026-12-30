// the cost of one scan, wall clock - a measurement, not a test: it depends on the machine and its
// load, so it never fails. what a controller cares about is the worst scan, not the mean: the jerk
// search is fixed, but J_applicable's bisection, the top-of-interval try and the fallback only run on
// some scans. each scenario reports mean, median, 99.9th percentile and max per scan
#define _POSIX_C_SOURCE 199309L
#include "test_util.h"

#include <time.h>

#define SCANS 1000000

static double ns[SCANS];

static int Compare(const void *a, const void *b)
{
    const double x = *(const double *)a, y = *(const double *)b;
    return (x < y) ? -1 : ((x > y) ? 1 : 0);
}

static double Now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return ((double)t.tv_sec * 1e9) + (double)t.tv_nsec;
}

// kind 0: plain moves back and forth; 1: parameters redrawn x0.01 .. x100 every few scans, new
// targets, limits on; 2: a jog bouncing between the limits
static void Scenario(const char *name, int kind)
{
    const double dt = 1e-3;
    MotionConstraints base;
    TestSeed(900 + (uint64_t)kind);
    TestRandomParameters(&base, 0.1, 1.0, 0.1, 1.0);
    TestWindowFor(&base, dt);
    TestVelocityWindowFor(&base, dt);
    MotionConstraints p = base;
    if (kind != 0)
    {
        p.PositiveLimit = 5.0 * base.MaxVelocity;
        p.NegativeLimit = -5.0 * base.MaxVelocity;
    }
    MotionCommand cmd = { (kind == 2) ? MOTION_COMMAND_VELOCITY : MOTION_COMMAND_POSITION, (kind == 2) ? base.MaxVelocity : 3.0 * base.MaxVelocity };
    MotionState st = { 0.0, 0.0, 0.0, 0.0 };
    double sink = 0.0;

    for (long n = 0; n < SCANS; n++)
    {
        if ((kind == 0) && ((n % 3000) == 0)) cmd.Target = -cmd.Target;
        if ((kind == 1) && ((n % 7) == 0))
        {
            p.MaxVelocity = base.MaxVelocity * TestLogUniform(0.01, 100.0);
            p.MaxAcceleration = base.MaxAcceleration * TestLogUniform(0.01, 100.0);
            p.MaxDeceleration = base.MaxDeceleration * TestLogUniform(0.01, 100.0);
            p.Jerk = base.Jerk * TestLogUniform(0.01, 100.0);
            if (TestUniform() < 0.1) cmd.Target = TestSign() * TestUniform() * 8.0 * base.MaxVelocity;
        }
        if ((kind == 2) && ((n % 4000) == 0)) cmd.Target = -cmd.Target;

        const double t0 = Now();
        const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
        ns[n] = Now() - t0;
        st = step.State;
        sink += st.Position;
    }

    double mean = 0.0;
    for (long n = 0; n < SCANS; n++) mean += ns[n];
    mean /= (double)SCANS;
    qsort(ns, SCANS, sizeof ns[0], Compare);
    printf("  %-44s mean %6.0f ns  median %6.0f ns  99.9 %% %6.0f ns  max %7.0f ns   (%g)\n",
           name, mean, ns[SCANS / 2], ns[(SCANS * 999) / 1000], ns[SCANS - 1], sink * 0.0);
}

int main(void)
{
    printf("cost of a scan, wall clock, %d scans each (includes ~20 ns of clock reading)\n", SCANS);
    Scenario("plain moves back and forth", 0);
    Scenario("parameter storm, new targets, limits", 1);
    Scenario("jog bouncing between the limits", 2);
    return 0;
}
