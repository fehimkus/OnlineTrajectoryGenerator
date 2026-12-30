// time optimality: a move from rest to rest must take no longer than the shortest jerk-limited move
// allows, and not shorter either (shorter means a parameter was broken). every other test checks the
// core stays inside its parameters; this one checks it uses them - a core that brakes early or
// creeps passes everything else.
// the shortest move, closed form: speeding up from 0 to v on MaxAcceleration and Jerk takes
// T = v/A + A/J when A is reached (v >= A^2/J), else 2*sqrt(v/J), and covers v*T/2 (the jerk phases
// are symmetric); braking from v to 0 the same on MaxDeceleration. with room to reach MaxVelocity it
// cruises the rest; without, the peak velocity is the one whose two phases cover the distance.
// measured: the core converges on it as the scan shrinks (1.00000 .. 1.00002 at 0.01 ms), so a miss
// is rerun at a tenth of the scan, and one that is gone there is granularity, counted apart
#include "test_util.h"

static void Phase(double v, double a, double j, double *t, double *x)
{
    *t = (v >= ((a * a) / j)) ? ((v / a) + (a / j)) : (2.0 * sqrt(v / j));
    *x = 0.5 * v * (*t);
}

static double ShortestTime(const MotionConstraints *p, double dist)
{
    double ta, xa, td, xd;
    Phase(p->MaxVelocity, p->MaxAcceleration, p->Jerk, &ta, &xa);
    Phase(p->MaxVelocity, p->MaxDeceleration, p->Jerk, &td, &xd);
    if ((xa + xd) <= dist) return ta + td + ((dist - xa - xd) / p->MaxVelocity);       // cruises

    double lo = 0.0, hi = p->MaxVelocity;
    for (int i = 0; i < 200; i++)       // the peak velocity whose two phases cover the distance
    {
        const double v = 0.5 * (lo + hi);
        Phase(v, p->MaxAcceleration, p->Jerk, &ta, &xa);
        Phase(v, p->MaxDeceleration, p->Jerk, &td, &xd);
        if ((xa + xd) > dist) hi = v;
        else lo = v;
    }
    Phase(lo, p->MaxAcceleration, p->Jerk, &ta, &xa);
    Phase(lo, p->MaxDeceleration, p->Jerk, &td, &xd);
    return ta + td;
}

#define SLOW_TOL 0.005          // relative: slower than the shortest move by more than this fails
#define SLOW_SCANS 3.0          // plus this many scans: the move ends on a scan, parking needs one more

// the move on the core: how long until it is in position, 0 if it never is
static double CoreTime(TestRules *rules, const MotionConstraints *base, const MotionCommand *cmd, double dt, double t_best)
{
    MotionConstraints p = *base;
    TestWindowFor(&p, dt);
    MotionState st = { 0.0, 0.0, 0.0, 0.0 };
    const long cap = (long)(((10.0 * t_best) + 5.0) / dt);
    for (long n = 1; n <= cap; n++)
    {
        const TrajectoryStep step = TestStep(rules, &st, &p, cmd, dt);
        if (step.InPosition) return (double)n * dt;
    }
    return 0.0;
}

// how far outside the band around the shortest time: > 0 late, < 0 early, 0 inside
static double Outside(double t_core, double t_best, double dt)
{
    const double late = t_core - (t_best * (1.0 + SLOW_TOL)) - (SLOW_SCANS * dt);
    const double early = (t_best - t_core) - (SLOW_SCANS * dt);        // shorter than physics allows: a parameter was broken
    if (late > 0.0) return late;
    if (early > 0.0) return -early;
    return 0.0;
}

static void Sweep(const char *name, long moves, double dt, double tv_lo, double tv_hi, double tj_lo, double tj_hi)
{
    TestRate rate = { 0 };
    TestRuleRates rules = { 0 };
    TestRules total = { 0 };
    double worst = 1.0, best = 1.0;

    for (long i = 0; i < moves; i++)
    {
        if (!TestCase(0, i)) continue;
        MotionConstraints p;
        TestRandomParameters(&p, tv_lo, tv_hi, tj_lo, tj_hi);
        const double dist = TestLogUniform(1e-2, 30.0) * p.MaxVelocity;
        const MotionCommand cmd = { MOTION_COMMAND_POSITION, TestSign() * dist };
        const double t_best = ShortestTime(&p, dist);
        TestRules mr = { 0 };
        TestNewMove(&mr);
        const double t_core = CoreTime(&mr, &p, &cmd, dt, t_best);
        const int rules_ok = TestRulesJudge(&rules, &mr);
        TestRulesAdd(&total, &mr);
        double out = (t_core > 0.0) ? Outside(t_core, t_best, dt) : INFINITY;
        int passed = (out == 0.0);

        if (t_core > 0.0)
        {
            worst = fmax(worst, t_core / t_best);
            best = fmin(best, t_core / t_best);
        }
        if (!passed && (t_core > 0.0))      // scan scaling: a miss that is gone at a tenth of the scan is granularity
        {
            TestRules fr = { 0 };
            TestNewMove(&fr);
            const double t_fine = CoreTime(&fr, &p, &cmd, 0.1 * dt, t_best);
            if ((t_fine > 0.0) && (Outside(t_fine, t_best, 0.1 * dt) == 0.0))
            {
                rate.known++;
                passed = 1;
            }
        }
        passed = passed && rules_ok;
        TestRateRun(&rate, passed, fabs(out) / t_best);
        if (!passed)
        {
            TestDetail(&rate, "%s move: v %.4g a %.4g d %.4g j %.4g, %.4g mm: %.5f s against the shortest %.5f s, rules %s", name, p.MaxVelocity, p.MaxAcceleration, p.MaxDeceleration, p.Jerk, dist, t_core, t_best, rules_ok ? "ok" : "broken");
        }
    }

    char what[112];
    snprintf(what, sizeof what, "within %.1f %% + %.0f scans of the shortest move (from %.4f x to %.4f x)", 100.0 * SLOW_TOL, SLOW_SCANS, best, worst);
    TestRateReport(name, "moves", what, "of the shortest time", &rate, 1);
    TestRuleRatesReport(name, "moves", &rules, &total);
}

int main(int argc, char **argv)
{
    TestBegin("test_optimal", argc, argv);
    TestTitle("time optimality of rest-to-rest moves against the closed-form shortest move");

    const double total = 300.0 + 600.0 + 150.0 + 600.0;
    if (TestPart()) Sweep("slow axes, 1 ms:", TestShare(300.0, total), 1e-3, 1.0, 10.0, 1.0, 5.0);
    if (TestPart()) Sweep("ordinary axes, 1 ms:", TestShare(600.0, total), 1e-3, 0.1, 1.0, 0.1, 1.0);
    if (TestPart()) Sweep("ordinary axes, 0.1 ms:", TestShare(150.0, total), 1e-4, 0.1, 1.0, 0.1, 1.0);
    if (TestPart()) Sweep("everything, ramps to 2 ms, 1 ms:", TestShare(600.0, total), 1e-3, 0.05, 3.0, 0.02, 2.0);

    return TestDone();
}
