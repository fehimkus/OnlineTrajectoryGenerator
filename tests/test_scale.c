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
static Track RunMove(const MotionLimits *base, double dist, double offset, double scale, double dt, int record, long ref_scans)
{
    Track r = { -1, 0.0, 0.0, 0.0, 0, { 0 } };
    MotionLimits p = *base;
    p.MaxVelocity *= scale;
    p.MaxAcceleration *= scale;
    p.MaxDeceleration *= scale;
    p.Jerk *= scale;
    p.InPositionWindow *= scale;
    p.InVelocityWindow *= scale;
    const MotionCommand cmd = { MOTION_COMMAND_POSITION, offset + (dist * scale) };
    MotionState st = { offset, 0.0, 0.0, 0.0 };
    TestNewMove(&r.rules);

    for (long n = 0; n < MAX_SCANS; n++)
    {
        const MotionState s0 = st;
        const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
        st = step.State;
        TestCheckScan(&r.rules, &p, s0, &step, dt);
        if (!isfinite(st.Position) || !isfinite(st.Velocity)) { r.nan = 1; break; }
        const double x = (st.Position - offset) / scale;
        if (record) ref_x[n] = x;
        else if (n < ref_scans) r.dev = fmax(r.dev, fabs(x - ref_x[n]));
        r.past = fmax(r.past, x - dist);
        if (step.InPosition) { r.scans = n + 1; r.miss = fabs(x - dist); break; }
    }
    return r;
}

int main(void)
{
    TestBegin("test_scale");
    printf("magnitudes: far from zero, and every length scaled\n");
    const double dt = 1e-3;
    const double OFFSETS[] = { 1e3, -1e3, 1e6, -1e6, 1e9, -1e9 };
    const double SCALES[] = { 1e-6, 1e-3, 1e3, 1e6 };
    const int n_off = (int)(sizeof(OFFSETS) / sizeof(OFFSETS[0]));
    const int n_sc = (int)(sizeof(SCALES) / sizeof(SCALES[0]));

    TestRate offset_rate = { 0 }, drift_rate = { 0 }, scale_rate = { 0 }, far_rate = { 0 };
    TestRuleRates rules = { 0 };
    TestRules total = { 0 };
    TestSeed(400);

    for (int i = 0; i < 150; i++)
    {
        MotionLimits p;
        TestRandomParameters(&p, 0.05, 2.0, 0.03, 1.0);
        TestWindowFor(&p, dt);
        TestVelocityWindowFor(&p, dt);
        const double dist = TestSign() * TestLogUniform(1e-2, 20.0) * p.MaxVelocity;
        const Track ref = RunMove(&p, dist, 0.0, 1.0, dt, 1, 0);
        if (ref.scans < 0) continue;

        // far from zero: rounding at the offset is ~1e-16 of it, so the move may differ by that much
        for (int k = 0; k < n_off; k++)
        {
            const Track r = RunMove(&p, dist, OFFSETS[k], 1.0, dt, 0, ref.scans);
            const double win = p.InPositionWindow;
            const int rules_ok = TestRulesJudge(&rules, &r.rules);
            TestRulesAdd(&total, &r.rules);
            if (r.nan) rules.nan_runs++;
            const long late = r.scans - ref.scans - (long)fmax(2.0, 0.01 * (double)ref.scans);
            const double over = r.past - fmax(ref.past, 0.0) - win;
            const int passed = rules_ok && !r.nan && (r.scans >= 0) && (late <= 0) && (r.miss <= win) && (over <= 0.0);
            TestRateRun(&offset_rate, passed, fmax(over, r.miss - win));
            TestRateRun(&drift_rate, r.dev <= win, r.dev);
            if (!passed && TestRateShow(&offset_rate))
            {
                printf("        move %d at %+g mm: parked after %ld scans (at zero %ld), %.3g mm from the target, past it %.3g mm (at zero %.3g), rules %s\n",
                       i, OFFSETS[k], r.scans, ref.scans, r.miss, r.past, ref.past, rules_ok ? "ok" : "broken");
            }
        }

        // 1e12 mm: rounding beyond the default window, reported only
        {
            const Track r = RunMove(&p, dist, 1e12, 1.0, dt, 0, ref.scans);
            TestRateRun(&far_rate, (r.scans >= 0) && (labs(r.scans - ref.scans) <= 1), r.dev);
        }

        // every length scaled: the same move in other units
        for (int k = 0; k < n_sc; k++)
        {
            const Track r = RunMove(&p, dist, 0.0, SCALES[k], dt, 0, ref.scans);
            const double tol = 1e-9 * (1.0 + fabs(dist));
            const int rules_ok = TestRulesJudge(&rules, &r.rules);
            TestRulesAdd(&total, &r.rules);
            if (r.nan) rules.nan_runs++;
            const int passed = rules_ok && !r.nan && (labs(r.scans - ref.scans) <= 1) && (r.dev <= tol);
            TestRateRun(&scale_rate, passed, r.dev / (1.0 + fabs(dist)));
            if (!passed && TestRateShow(&scale_rate))
            {
                printf("        move %d in units x%g: parked after %ld scans (in mm %ld), off the move by %.3g of its length, rules %s\n",
                       i, SCALES[k], r.scans, ref.scans, r.dev / (1.0 + fabs(dist)), rules_ok ? "ok" : "broken");
            }
        }
    }

    TestRateReport("far from zero, up to 1e9 mm", "moves", "parked in the window, in time, not past further", "mm", &offset_rate, 1);
    TestRateReport("far from zero, drift from the move at zero", "moves", "within the position window", "mm off the move", &drift_rate, 0);
    TestRateReport("1e12 mm (rounding past the window)", "moves", "parked on the same scan", "mm off the move", &far_rate, 0);
    TestRateReport("units x1e-6 .. x1e6", "moves", "the same move, parked on the same scan", "of its length", &scale_rate, 1);
    TestRuleRatesReport("far and scaled:", "moves", &rules, &total);

    return TestDone("test_scale");
}
