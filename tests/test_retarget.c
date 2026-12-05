// retarget: motion parameters fixed, only the position target moves - an axis chasing a jittering
// setpoint. a case is a chain: from rest, 10 .. 1000 changes (log-uniform), each one stepping the
// target by 0.001 .. 1 mm (log-uniform, either sign; on a random axis 1e-5 .. 1e-2 of its MaxVelocity)
// from where it was, 1 .. 100 scans apart (uniform), then a wait: the axis has to park. 1 ms. parts:
// the five named axes of test_abuse, and random axes.
// checks per change (the scans up to the next one): the rules and the contract, nothing NaN, not past
// the target further than the hardest stop at the change carried it (with a jerk ramp under 20 scans
// an unforced overshoot is granularity, counted apart); per chain: parked within its budget
#include "test_util.h"

#define N_NAMED 5

typedef struct
{
    TestRate over;              // changes not past their target unless forced; excess in mm
    TestRate park;              // chains that parked in their budget at the end
    TestRuleRates rules;        // per change
    TestRules total;
    long changes, fallback_scans, forced_scans, fallback_unforced;     // warnings, counted per scan
} Tally;

// time it may take to park from here, generous: the way there, and back from a brake still running away
static double Budget(const MotionState *st, const MotionLimits *p, double target)
{
    const double away = fmax(0.0, -TestStopReach(st, p, target));
    return ((fabs(target - st->Position) + (2.0 * away)) / p->MaxVelocity) + (20.0 * p->MaxVelocity / fmin(p->MaxAcceleration, p->MaxDeceleration))
           + (20.0 * fmax(p->MaxAcceleration, p->MaxDeceleration) / p->Jerk) + (20.0 * fabs(st->Acceleration) / p->Jerk) + 5.0;
}

static void Chain(const MotionLimits *p, double step_lo, double step_hi, Tally *tl, const char *name)
{
    const double dt = 1e-3;
    const int short_ramp = (fmin(p->MaxAcceleration, p->MaxDeceleration) / (p->Jerk * dt)) < 20.0;
    const long changes = (long)TestLogUniform(10.0, 1001.0);
    MotionState st = { 0 };
    MotionCommand cmd = { MOTION_COMMAND_POSITION, 0.0 };

    for (long c = 0; c < changes; c++)
    {
        cmd.Target += TestSign() * TestLogUniform(step_lo, step_hi);
        const int settle = (c == (changes - 1));
        const long gap = settle ? (long)(Budget(&st, p, cmd.Target) / dt) : (1 + TestIndex(100));

        const double side0 = st.Position - cmd.Target;
        const double allowed = fmax(0.0, TestStopReach(&st, p, cmd.Target) - fabs(cmd.Target - st.Position));
        double over = 0.0;
        int nan = 0, parked = 0;
        TestRules mr = { 0 };
        TestNewMove(&mr);

        for (long k = 0; k < gap; k++)
        {
            const TrajectoryStep step = TestStep(&mr, &st, p, &cmd, dt);
            if (!TestStateFinite(&st)) { nan = 1; break; }
            if ((side0 * (st.Position - cmd.Target)) < 0.0) over = fmax(over, fabs(st.Position - cmd.Target));
            if ((step.Warnings & MOTION_WARNING_FALLBACK) != 0u) tl->fallback_scans++;
            if ((step.Warnings & MOTION_WARNING_FORCED_OVERSHOOT) != 0u) tl->forced_scans++;
            if ((step.Warnings & (MOTION_WARNING_FALLBACK | MOTION_WARNING_FORCED_OVERSHOOT)) == MOTION_WARNING_FALLBACK) tl->fallback_unforced++;
            if (settle && step.InPosition) { parked = 1; break; }
        }

        const int rules_ok = TestRulesJudge(&tl->rules, &mr);
        if (nan) tl->rules.nan_runs++;
        TestRulesAdd(&tl->total, &mr);
        tl->changes++;

        const double free_over = over - allowed - TestPastTol(p);
        const int over_bad = (free_over > 0.0) && !short_ramp;
        if ((allowed > p->InPositionWindow) && (over > p->InPositionWindow)) TestRateForced(&tl->over);
        if ((free_over > 0.0) && short_ramp) tl->over.known++;
        TestRateRun(&tl->over, !over_bad && !nan, over_bad ? free_over : 0.0);
        if (over_bad)
        {
            TestDetail(&tl->over, "%s, change %ld (gap %ld scans): past the target %.4g mm, the hardest stop carried it %.4g mm", name, c, gap, over, allowed);
        }
        if (!rules_ok)
        {
            TestDetail(&tl->rules.jerk, "%s, change %ld: rules broken (jerk over %ld, acc over %ld, velocity grown %ld, kinematics %ld, status %ld scans)", name, c, mr.jerk_over + mr.raised_beyond + mr.cap_over, mr.acc_over + mr.acc_slow_return, mr.vel_grow, mr.kin_bad, mr.status_bad);
        }

        if (settle)
        {
            TestRateRun(&tl->park, parked, parked ? 0.0 : fabs(cmd.Target - st.Position));
            if (!parked)
            {
                TestDetail(&tl->park, "%s, the wait after change %ld: not parked in %ld scans, %.4g mm from the target, v %.4g mm/s", name, c, gap, cmd.Target - st.Position, st.Velocity);
            }
        }
        if (nan) break;
    }
}

int main(int argc, char **argv)
{
    TestBegin("test_retarget", argc, argv);
    TestTitle("retarget: a new position target every 1-100 scans, steps of 0.001-1 mm, parameters fixed (1 ms)");
    static const char *NAME[N_NAMED + 1] = { "ordinary", "accelerates hard, brakes soft", "accelerates soft, brakes hard", "slow, long ramps",
                                             "fast, 10-scan jerk ramp", "random axes" };
    const double B[N_NAMED][4] =      // MaxVelocity, MaxAcceleration, MaxDeceleration, Jerk
    {
        { 100.0, 1000.0, 1000.0, 10000.0 },
        { 100.0, 5000.0, 200.0, 50000.0 },
        { 100.0, 200.0, 5000.0, 50000.0 },
        { 10.0, 5.0, 5.0, 2.0 },
        { 500.0, 10000.0, 10000.0, 1e6 },
    };

    for (int b = 0; b <= N_NAMED; b++)
    {
        if (!TestPart()) continue;
        Tally tl;
        memset(&tl, 0, sizeof tl);
        const long n = TestShare(1.0, N_NAMED + 1.0);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionLimits p;
            double lo = 1e-3, hi = 1.0;
            if (b < N_NAMED)
            {
                MotionLimitsInit(&p);
                p.MaxVelocity = B[b][0];
                p.MaxAcceleration = B[b][1];
                p.MaxDeceleration = B[b][2];
                p.Jerk = B[b][3];
            }
            else
            {
                TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
                lo = 1e-5 * p.MaxVelocity;
                hi = 1e-2 * p.MaxVelocity;
            }
            TestWindowFor(&p, 1e-3);
            TestVelocityWindowFor(&p, 1e-3);
            Chain(&p, lo, hi, &tl, NAME[b]);
        }

        TEST_INFO("%-40s %ld chains, %ld changes, %ld scans; FALLBACK in %ld scans, FORCED_OVERSHOOT in %ld, FALLBACK without it in %ld",
                  NAME[b], n, tl.changes, tl.total.scans, tl.fallback_scans, tl.forced_scans, tl.fallback_unforced);
        char name[64];
        snprintf(name, sizeof name, "%s: target", NAME[b]);
        TestRateReport(name, "changes", "not past the target unless forced", "mm", &tl.over, 1);
        snprintf(name, sizeof name, "%s: park", NAME[b]);
        TestRateReport(name, "chains", "parked in the window at the end", "mm", &tl.park, 1);
        snprintf(name, sizeof name, "%s:", NAME[b]);
        TestRuleRatesReport(name, "changes", &tl.rules, &tl.total);
    }

    return TestDone();
}
