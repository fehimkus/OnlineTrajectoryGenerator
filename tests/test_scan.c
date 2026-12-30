// the scan period. deltaTime is a plain parameter of the core, so it is varied here:
//   scaling  a move that overshoots at 1 ms is run again at 0.1 ms; granularity has to shrink with
//            the scan, at least to half - a residual that does not shrink is a formula error
//   jitter   every scan its own period, mild (0.5 .. 1.5 ms) and harsh (0.1 .. 3 ms)
//   steps    the period jumps mid-move, 1 ms -> 4 ms -> 0.25 ms -> 1 ms
// per move: the jerk, acceleration and velocity rules on every scan (against that scan's period),
// nothing NaN, settled, and never past the target by more than the position window and the
// granularity band (TestGranularity, scan by scan on that scan's period) allow
#include "test_util.h"

enum { DT_FIXED, DT_JITTER_MILD, DT_JITTER_HARSH, DT_STEPS };

static double Period(int mode, double dt, long n)
{
    switch (mode)
    {
    case DT_JITTER_MILD:  return dt * (0.5 + TestUniform());
    case DT_JITTER_HARSH: return dt * TestLogUniform(0.1, 3.0);
    case DT_STEPS:        { const long k = (n / 300) % 4; return dt * ((k == 1) ? 4.0 : ((k == 2) ? 0.25 : 1.0)); }
    default:              return dt;
    }
}

typedef struct
{
    int settled, nan;
    double past;            // mm past the target
    TestRules rules;
} Result;

static Result RunMove(const MotionConstraints *base, double dist, int mode, double dt, double dt_max)
{
    Result r = { 0 };
    MotionConstraints p = *base;
    TestWindowFor(&p, dt_max);      // the windows have to cover the longest scan
    TestVelocityWindowFor(&p, dt_max);
    const MotionCommand cmd = { MOTION_COMMAND_POSITION, dist };
    const double t_move = (dist / p.MaxVelocity) + (2.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration))
                          + (4.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk);
    MotionState st = { 0.0, 0.0, 0.0, 0.0 };
    TestNewMove(&r.rules);
    double t = 0.0;

    for (long n = 0; t < ((3.0 * t_move) + 5.0); n++)
    {
        const double h = Period(mode, dt, n);
        const TrajectoryStep step = TestStep(&r.rules, &st, &p, &cmd, h);
        t += h;
        if (!TestStateFinite(&st)) { r.nan = 1; break; }
        r.past = fmax(r.past, st.Position - dist);
        if (step.InPosition) { r.settled = 1; break; }
    }
    return r;
}

static void Jitter(const char *name, int mode, double dt_max, long moves)
{
    TestRate rate = { 0 };
    TestRuleRates rules = { 0 };
    TestRules total = { 0 };

    for (long i = 0; i < moves; i++)
    {
        if (!TestCase(0, i)) continue;
        MotionConstraints p;
        TestRandomParameters(&p, 0.1, 2.0, 0.1, 1.0);       // ramps of 100 scans and more: granularity is not what is tested here
        const double dist = TestLogUniform(1e-2, 20.0) * p.MaxVelocity;
        const Result r = RunMove(&p, dist, mode, 1e-3, dt_max);
        MotionConstraints pw = p;
        TestWindowFor(&pw, dt_max);
        const int rules_ok = TestRulesJudge(&rules, &r.rules);
        if (r.nan) rules.nan_runs++;
        const double over = r.past - TestPastTol(&pw);
        const double band = TestCaseGranularity();     // on each scan's own period: a longer scan is a coarser one
        const int passed = rules_ok && !r.nan && r.settled && (over <= band);
        if ((over > 0.0) && (over <= band)) rate.known++;
        TestRateRun(&rate, passed, (over > band) ? over : 0.0);
        TestRulesAdd(&total, &r.rules);
        if (!passed)
        {
            TestDetail(&rate, "%s move: v %.4g a %.4g d %.4g j %.4g, %.4g mm: rules %s, NaN %d, settled %d, past the target %.3g mm", name, p.MaxVelocity, p.MaxAcceleration, p.MaxDeceleration, p.Jerk, dist, rules_ok ? "ok" : "broken", r.nan, r.settled, r.past);
        }
    }
    TestRateReport(name, "moves", "settled, not past the target", "mm", &rate, 1);
    TestRuleRatesReport(name, "moves", &rules, &total);
}

int main(int argc, char **argv)
{
    TestBegin("test_scan", argc, argv);
    TestTitle("the scan period: scaling, jitter and steps");
    const double total = 800.0 + (3.0 * 400.0);

    // scaling: every move that overshoots at 1 ms, again at 0.1 ms
    if (TestPart())
    {
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules rtotal = { 0 };
        int over_coarse = 0;
        const long n = TestShare(800.0, total);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            TestRandomParameters(&p, 0.01, 5.0, 0.005, 3.0);       // down to ramps of a few scans, where the overshoot lives
            const double dist = TestLogUniform(1e-2, 30.0) * p.MaxVelocity;
            const Result coarse = RunMove(&p, dist, DT_FIXED, 1e-3, 1e-3);
            TestRulesJudge(&rules, &coarse.rules);
            TestRulesAdd(&rtotal, &coarse.rules);
            if (coarse.nan) rules.nan_runs++;
            MotionConstraints pw = p;
            TestWindowFor(&pw, 1e-3);
            if (coarse.past <= TestPastTol(&pw)) continue;      // nothing to scale
            over_coarse++;
            const Result fine = RunMove(&p, dist, DT_FIXED, 1e-4, 1e-4);
            const double ratio = fine.past / coarse.past;
            const int passed = (ratio <= 0.5);
            TestRateRun(&rate, passed, ratio);
            if (!passed)
            {
                TestDetail(&rate, "v %.4g a %.4g d %.4g j %.4g, %.4g mm: past the target %.4g mm at 1 ms, %.4g mm at 0.1 ms", p.MaxVelocity, p.MaxAcceleration, p.MaxDeceleration, p.Jerk, dist, coarse.past, fine.past);
            }
        }
        TEST_INFO("scaling: %d of %ld moves overshoot at 1 ms", over_coarse, n);
        TestRateReport("scaling 1 ms -> 0.1 ms", "moves", "overshoot at least halved", "of the 1 ms overshoot", &rate, 1);
        TestRuleRatesReport("scaling, the 1 ms moves:", "moves", &rules, &rtotal);
    }

    if (TestPart()) Jitter("jitter 0.5 .. 1.5 ms:", DT_JITTER_MILD, 1.5e-3, TestShare(400.0, total));
    if (TestPart()) Jitter("jitter 0.1 .. 3 ms:", DT_JITTER_HARSH, 3e-3, TestShare(400.0, total));
    if (TestPart()) Jitter("steps 1 -> 4 -> 0.25 -> 1 ms:", DT_STEPS, 4e-3, TestShare(400.0, total));

    return TestDone();
}
