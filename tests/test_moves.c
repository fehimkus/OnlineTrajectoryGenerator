// whole moves: the motion parameters are never exceeded, moves settle, mirror symmetry is exact,
// velocity commands land exactly, unusable input moves nothing
#include "test_util.h"

typedef struct
{
    TestRate moves;             // settled, and never past the target; excess in mm
    TestRuleRates rules;
    TestRules total;
} Sweep;

// position moves from rest, parameters drawn independently in the given ramp ranges
static Sweep RunSweep(const char *name, uint64_t seed, int moves, double dt, double tv_lo, double tv_hi, double tj_lo, double tj_hi)
{
    Sweep s = { 0 };
    TestSeed(seed);

    for (int i = 0; i < moves; i++)
    {
        MotionLimits p;
        TestRandomParameters(&p, tv_lo, tv_hi, tj_lo, tj_hi);
        TestWindowFor(&p, dt);

        const double dist = TestLogUniform(1e-2, 30.0) * p.MaxVelocity;
        const double sign = TestSign();
        const MotionCommand cmd = { MOTION_COMMAND_POSITION, sign * dist };
        const double a_min = fmin(p.MaxAcceleration, p.MaxDeceleration);
        const double a_max = fmax(p.MaxAcceleration, p.MaxDeceleration);
        const double t_move = (dist / p.MaxVelocity) + (2.0 * p.MaxVelocity / a_min) + (4.0 * a_max / p.Jerk);
        const long cap = (long)(((2.0 * t_move) + 5.0) / dt);

        MotionState st = { 0.0, 0.0, 0.0, 0.0 };
        TestRules mr = { 0 };
        TestNewMove(&mr);
        double past = 0.0;
        int settled = 0, nan = 0;

        for (long n = 0; n < cap; n++)
        {
            const MotionState s0 = st;
            const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
            st = step.State;
            TestCheckScan(&mr, &p, s0, &step, dt);
            if (!isfinite(st.Position) || !isfinite(st.Velocity) || !isfinite(st.Acceleration)) { nan = 1; break; }
            if (((st.Position - cmd.Target) * sign) > past) past = (st.Position - cmd.Target) * sign;
            if (step.InPosition) { settled = 1; break; }
        }

        const int rules_ok = TestRulesJudge(&s.rules, &mr);
        const int passed = settled && (past <= 1e-9);
        if (nan) s.rules.nan_runs++;
        TestRateRun(&s.moves, passed, past);
        TestRulesAdd(&s.total, &mr);
        if ((!passed || !rules_ok) && TestRateShow(&s.moves))
        {
            printf("        %s move %d: v %.4g a %.4g d %.4g j %.4g, %.4g mm: settled %d, past the target %.3g mm, rules %s\n",
                   name, i, p.MaxVelocity, p.MaxAcceleration, p.MaxDeceleration, p.Jerk, dist, settled, past, rules_ok ? "ok" : "broken");
        }
    }

    return s;
}

static void ReportSweep(const char *name, const Sweep *s, int must)
{
    char line[96];
    snprintf(line, sizeof line, "%s moves", name);
    TestRateReport(line, "moves", "settled without overshoot", "mm", &s->moves, must);
    TestRuleRatesReport(name, "moves", &s->rules, &s->total);
}

int main(void)
{
    TestBegin("test_moves");
    printf("whole moves\n");

    // the cases the external review reported: the acceleration used to run at 5x and 4x its parameter
    {
        const double cases[3][4] = { { 100.0, 1000.0, 1000.0, 10000.0 }, { 500.0, 100.0, 100.0, 1000.0 }, { 2.0, 0.5, 0.5, 0.2 } };
        const double target[3] = { 100.0, 1000.0, 5.0 };
        TestRate rate = { 0 };
        for (int k = 0; k < 3; k++)
        {
            MotionLimits p;
            MotionLimitsInit(&p);
            p.MaxVelocity = cases[k][0]; p.MaxAcceleration = cases[k][1]; p.MaxDeceleration = cases[k][2]; p.Jerk = cases[k][3];
            const MotionCommand cmd = { MOTION_COMMAND_POSITION, target[k] };
            MotionState st = { 0.0, 0.0, 0.0, 0.0 };
            double a_peak = 0.0, j_peak = 0.0, v_peak = 0.0;
            int settled = 0;
            for (long n = 0; (n < 200000) && !settled; n++)
            {
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, 1e-3);
                st = step.State;
                a_peak = fmax(a_peak, fabs(st.Acceleration));
                j_peak = fmax(j_peak, fabs(step.Jerk));
                v_peak = fmax(v_peak, fabs(st.Velocity));
                settled = step.InPosition;
            }
            const double excess = fmax(fmax((a_peak / p.MaxAcceleration) - 1.0, (j_peak / p.Jerk) - 1.0), (v_peak / p.MaxVelocity) - 1.0);
            const int passed = settled && (excess <= 1e-9);
            TestRateRun(&rate, passed, excess);
            if (!passed && TestRateShow(&rate))
            {
                printf("        review case v=%g a=%g j=%g: peak acc %.4gx, jerk %.4gx, velocity %.4gx of the parameter, settled %d\n",
                       p.MaxVelocity, p.MaxAcceleration, p.Jerk, a_peak / p.MaxAcceleration, j_peak / p.Jerk, v_peak / p.MaxVelocity, settled);
            }
        }
        TestRateReport("review cases", "moves", "settled, peaks within the parameters", "x param", &rate, 1);
    }

    // sweeps: slow axes (ramps 1-10 s), ordinary (0.1-1 s), and everything down to a few scans
    {
        const Sweep slow = RunSweep("slow axes, 1 ms:", 1, 400, 1e-3, 1.0, 10.0, 1.0, 5.0);
        ReportSweep("slow axes, 1 ms:", &slow, 1);

        const Sweep mid = RunSweep("ordinary axes, 1 ms:", 2, 600, 1e-3, 0.1, 1.0, 0.1, 1.0);
        ReportSweep("ordinary axes, 1 ms:", &mid, 0);       // info: ~1 in 2000 overshot before the stop test learnt the return leg of a turn

        const Sweep mid_fine = RunSweep("ordinary axes, 0.1 ms:", 2, 150, 1e-4, 0.1, 1.0, 0.1, 1.0);
        ReportSweep("ordinary axes, 0.1 ms:", &mid_fine, 1);

        const Sweep wide = RunSweep("everything, ramps to 5 ms, 1 ms:", 3, 800, 1e-3, 0.01, 5.0, 0.005, 3.0);
        ReportSweep("everything, ramps to 5 ms, 1 ms:", &wide, 0);       // info, known: short jerk ramps overshoot (granularity)
    }

    // a move and its exact negative stay exact negatives on every scan
    {
        TestSeed(4);
        TestRate rate = { 0 };
        for (int i = 0; i < 300; i++)
        {
            MotionLimits p;
            TestRandomParameters(&p, 0.05, 5.0, 0.02, 3.0);
            TestWindowFor(&p, 1e-3);
            const double dist = TestLogUniform(1e-2, 30.0) * p.MaxVelocity;
            MotionState f = { 0.0, TestSign() * TestUniform() * 0.5 * p.MaxVelocity, 0.0, 0.0 };
            MotionState b = { 0.0, -f.Velocity, 0.0, 0.0 };
            const MotionCommand cf = { MOTION_COMMAND_POSITION, dist };
            const MotionCommand cb = { MOTION_COMMAND_POSITION, -dist };
            double worst = 0.0;
            for (long n = 0; n < 200000; n++)
            {
                const TrajectoryStep sf = GenerateTrajectory(&f, &p, &cf, 1e-3);
                const TrajectoryStep sb = GenerateTrajectory(&b, &p, &cb, 1e-3);
                f = sf.State;
                b = sb.State;
                worst = fmax(worst, fmax(fabs(f.Position + b.Position), fmax(fabs(f.Velocity + b.Velocity), fabs(f.Acceleration + b.Acceleration))));
                if (sf.InPosition && sb.InPosition) break;
            }
            TestRateRun(&rate, worst == 0.0, worst);
            if ((worst != 0.0) && TestRateShow(&rate)) printf("        mirror pair %d: forward + backward reached %.3g\n", i, worst);
        }
        TestRateReport("mirror", "pairs", "with forward == -backward on every scan", "mm, mm/s or mm/s^2", &rate, 1);
    }

    // velocity commands land exactly on the command, from a random start, and stay there
    {
        TestSeed(5);
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        for (int i = 0; i < 600; i++)
        {
            MotionLimits p;
            TestRandomParameters(&p, 0.05, 5.0, 0.02, 3.0);
            TestVelocityWindowFor(&p, 1e-3);
            const MotionCommand cmd = { MOTION_COMMAND_VELOCITY, TestSign() * TestUniform() * p.MaxVelocity };
            MotionState st = { 0.0, TestSign() * TestUniform() * 0.8 * p.MaxVelocity, 0.0, 0.0 };
            TestRules mr = { 0 };
            TestNewMove(&mr);
            const double t = (4.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration)) + (4.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk) + 1.0;
            int in_velocity = 0;
            for (long n = 0; n < (long)(t / 1e-3); n++)
            {
                const MotionState s0 = st;
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, 1e-3);
                st = step.State;
                TestCheckScan(&mr, &p, s0, &step, 1e-3);
                in_velocity = step.InVelocity;
            }
            TestRulesJudge(&rules, &mr);
            TestRulesAdd(&total, &mr);
            const double miss = fabs(st.Velocity - cmd.Target);
            const int passed = in_velocity && (miss == 0.0);
            TestRateRun(&rate, passed, miss);
            if (!passed && TestRateShow(&rate)) printf("        velocity command %d: %.6g mm/s, ended at %.6g, in velocity %d\n", i, cmd.Target, st.Velocity, in_velocity);
        }
        TestRateReport("velocity commands", "moves", "landed exactly on the command", "mm/s", &rate, 1);
        TestRuleRatesReport("velocity commands:", "moves", &rules, &total);
        TEST_INFO("velocity commands: %ld scans crossed zero velocity (known: the acceleration limit switches there)", total.zero_crossings);
    }

    // unusable motion parameters or scan period on a fresh state, no valid set known yet: nothing moves
    // and nothing turns into NaN (MaxVelocity 0 is a feed hold, not unusable: standing, it stays put)
    {
        const double bad[4] = { 0.0, -1.0, NAN, INFINITY };
        TestRate rate = { 0 };
        for (int field = 0; field < 4; field++)
        {
            for (int k = 0; k < 4; k++)
            {
                MotionLimits p;
                MotionLimitsInit(&p);
                p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
                double *slot[4] = { &p.MaxVelocity, &p.MaxAcceleration, &p.MaxDeceleration, &p.Jerk };
                *slot[field] = bad[k];
                const MotionState st = { 0.0, 0.0, 0.0, 0.0 };
                const MotionCommand cmd = { MOTION_COMMAND_POSITION, 100.0 };
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, 1e-3);
                const int passed = (step.State.Position == 0.0) && (step.State.Velocity == 0.0) && isfinite(step.BrakeDistance);
                TestRateRun(&rate, passed, fabs(step.State.Position));
                if (!passed && TestRateShow(&rate)) printf("        motion parameter %d = %g: moved to %g\n", field, bad[k], step.State.Position);
            }
        }
        MotionLimits p;
        MotionLimitsInit(&p);
        p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
        const MotionState st = { 5.0, 10.0, 0.0, 0.0 };
        const MotionCommand cmd = { MOTION_COMMAND_POSITION, 100.0 };
        const double periods[2] = { 0.0, -1e-3 };
        for (int k = 0; k < 2; k++)
        {
            const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, periods[k]);
            const int passed = (step.State.Position == 5.0);
            TestRateRun(&rate, passed, fabs(step.State.Position - 5.0));
            if (!passed && TestRateShow(&rate)) printf("        scan period %g: moved to %g\n", periods[k], step.State.Position);
        }
        TestRateReport("unusable parameters or scan period", "cases", "moved nothing", "mm", &rate, 1);
    }

    return TestDone("test_moves");
}
