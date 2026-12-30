// magnitudes the other tests never reach:
//   offset  the same move started far from zero (1e3 .. 1e9 mm, both signs): it has to keep its
//           parameters, park inside the window, take no longer than 1 % or 2 scans more, and not pass
//           its target further than it does at zero. how far it drifts from the move at zero is
//           reported: each scan rounds the position by ~1e-16 of the offset, and over thousands of
//           scans that walks (7.5e-4 mm measured at 1e9 mm, 7.5e-13 of it). at 1e12 mm a double
//           carries ~2e-4 mm, more than the default position window - reported, not failed
//   units   every length scaled (1e-6 .. 1e6: nm, um, m, km for an axis written in mm): the move
//           in scaled units has to be the same move, scan by scan, to rounding
#include "test_util.h"

typedef struct
{
    long scans;             // scans until in position, -1 if never
    double past;            // past the target, in the move's own units
    double dev;             // largest |x - offset - x_ref| / scale over the scans both ran
    double miss;            // |x - target| / scale where it parked
    int nan;
    TestRules rules;
} Track;

#define MAX_SCANS 200000

static double ref_x[MAX_SCANS];

// runs the move from offset with every length times scale; with record set it keeps the positions
static Track RunMove(const MotionConstraints *base, double dist, double offset, double scale, double dt, int record, long ref_scans, long max_scans)
{
    Track r = { -1, 0.0, 0.0, 0.0, 0, { 0 } };
    MotionConstraints p = *base;
    p.MaxVelocity *= scale;
    p.MaxAcceleration *= scale;
    p.MaxDeceleration *= scale;
    p.Jerk *= scale;
    p.InPositionWindow *= scale;
    p.InVelocityWindow *= scale;
    const MotionCommand cmd = { MOTION_COMMAND_POSITION, offset + (dist * scale) };
    MotionState st = { offset, 0.0, 0.0, 0.0 };
    TestNewMove(&r.rules);

    for (long n = 0; n < max_scans; n++)
    {
        const TrajectoryStep step = TestStep(&r.rules, &st, &p, &cmd, dt);
        if (!isfinite(st.Position) || !isfinite(st.Velocity)) { r.nan = 1; break; }
        const double x = (st.Position - offset) / scale;
        if (record) ref_x[n] = x;
        else if (n < ref_scans) r.dev = fmax(r.dev, fabs(x - ref_x[n]));
        r.past = fmax(r.past, x - dist);
        if (step.InPosition) { r.scans = n + 1; r.miss = fabs(x - dist); break; }
    }
    return r;
}

// the reference: the move at zero in mm, positions kept. 0 when it never parks (nothing to compare)
static int Reference(MotionConstraints *p, double *dist, Track *ref, double dt)
{
    TestRandomParameters(p, 0.05, 2.0, 0.03, 1.0);
    TestWindowFor(p, dt);
    TestVelocityWindowFor(p, dt);
    *dist = TestSign() * TestLogUniform(1e-2, 20.0) * p->MaxVelocity;
    *ref = RunMove(p, *dist, 0.0, 1.0, dt, 1, 0, MAX_SCANS);
    return (ref->scans >= 0);
}

int main(int argc, char **argv)
{
    TestBegin("test_scale", argc, argv);
    TestTitle("magnitudes: far from zero, and every length scaled");
    const double dt = 1e-3;
    const double OFFSETS[3] = { 1e3, 1e6, 1e9 };
    const double SCALES[] = { 1e-6, 1e-3, 1e3, 1e6 };
    const double total = 11.0;      // runs per move: six offsets, 1e12, four scales

    // far from zero, both signs: rounding at the offset is ~1e-16 of it, so the move may differ by that much
    for (int o = 0; o < 3; o++)
    {
        if (!TestPart()) continue;
        TestRate offset_rate = { 0 }, drift_rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules rtotal = { 0 };
        const long n = (long)fmax(1.0, (double)TestShare(2.0, total) / 2.0);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            double dist;
            Track ref;
            if (!Reference(&p, &dist, &ref, dt)) continue;
            for (int sg = -1; sg <= 1; sg += 2)
            {
                const double offset = sg * OFFSETS[o];
                const Track r = RunMove(&p, dist, offset, 1.0, dt, 0, ref.scans, MAX_SCANS);
                const double win = p.InPositionWindow;
                const int rules_ok = TestRulesJudge(&rules, &r.rules);
                TestRulesAdd(&rtotal, &r.rules);
                if (r.nan) rules.nan_runs++;
                const long late = r.scans - ref.scans - (long)fmax(2.0, 0.01 * (double)ref.scans);
                const double over = r.past - fmax(ref.past, 0.0) - TestPastTol(&p);
                const int passed = rules_ok && !r.nan && (r.scans >= 0) && (late <= 0) && (r.miss <= win) && (over <= 0.0);
                TestRateRun(&offset_rate, passed, fmax(over, r.miss - win));
                TestRateRun(&drift_rate, r.dev <= win, r.dev);
                if (!passed)
                {
                    TestDetail(&offset_rate, "at %+g mm: parked after %ld scans (at zero %ld), %.3g mm from the target, past it %.3g mm (at zero %.3g), rules %s", offset, r.scans, ref.scans, r.miss, r.past, ref.past, rules_ok ? "ok" : "broken");
                }
            }
        }
        char name[64];
        snprintf(name, sizeof name, "far from zero, +-%g mm", OFFSETS[o]);
        TestRateReport(name, "moves", "parked in the window, in time, not past further", "mm", &offset_rate, 1);
        snprintf(name, sizeof name, "far from zero, +-%g mm, drift", OFFSETS[o]);
        TestRateReport(name, "moves", "within the position window of the move at zero", "mm off the move", &drift_rate, 0);
        snprintf(name, sizeof name, "far from zero, +-%g mm:", OFFSETS[o]);
        TestRuleRatesReport(name, "moves", &rules, &rtotal);
    }

    // 1e12 mm: rounding beyond the default window, reported only
    if (TestPart())
    {
        TestRate far_rate = { 0 };
        const long n = TestShare(1.0, total);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            double dist;
            Track ref;
            if (!Reference(&p, &dist, &ref, dt)) continue;
            const Track r = RunMove(&p, dist, 1e12, 1.0, dt, 0, ref.scans, ref.scans + 2);       // parked on the same scan or not at all: no need to watch it hunt
            TestRateRun(&far_rate, (r.scans >= 0) && (labs(r.scans - ref.scans) <= 1), r.dev);
        }
        TestRateReport("1e12 mm (rounding past the window)", "moves", "parked on the same scan", "mm off the move", &far_rate, 0);
    }

    // every length scaled: the same move in other units, the small ones and the large ones a part each
    for (int half = 0; half < 2; half++)
    {
        if (!TestPart()) continue;
        TestRate scale_rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules rtotal = { 0 };
        const long n = (long)fmax(1.0, (double)TestShare(2.0, total) / 2.0);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            double dist;
            Track ref;
            if (!Reference(&p, &dist, &ref, dt)) continue;
            for (int k = 2 * half; k < (2 * half) + 2; k++)
            {
                const Track r = RunMove(&p, dist, 0.0, SCALES[k], dt, 0, ref.scans, MAX_SCANS);
                const double tol = 1e-9 * (1.0 + fabs(dist));
                const int rules_ok = TestRulesJudge(&rules, &r.rules);
                TestRulesAdd(&rtotal, &r.rules);
                if (r.nan) rules.nan_runs++;
                const int passed = rules_ok && !r.nan && (labs(r.scans - ref.scans) <= 1) && (r.dev <= tol);
                TestRateRun(&scale_rate, passed, r.dev / (1.0 + fabs(dist)));
                if (!passed)
                {
                    TestDetail(&scale_rate, "in units x%g: parked after %ld scans (in mm %ld), off the move by %.3g of its length, rules %s", SCALES[k], r.scans, ref.scans, r.dev / (1.0 + fabs(dist)), rules_ok ? "ok" : "broken");
                }
            }
        }
        TestRateReport(half ? "units x1e3, x1e6" : "units x1e-6, x1e-3", "moves", "the same move, parked on the same scan", "of its length", &scale_rate, 1);
        TestRuleRatesReport(half ? "units x1e3, x1e6:" : "units x1e-6, x1e-3:", "moves", &rules, &rtotal);
    }

    return TestDone();
}
