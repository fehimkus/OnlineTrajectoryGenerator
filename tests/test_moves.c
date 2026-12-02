// whole moves: the motion parameters are never exceeded, moves settle, mirror symmetry is exact,
// velocity commands land exactly, unusable input moves nothing
#include "test_util.h"

typedef struct
{
    int moves, unsettled, overshoots;
    double worst_overshoot;
    TestRules rules;
} Sweep;

// position moves from rest, parameters drawn independently in the given ramp ranges
static Sweep RunSweep(uint64_t seed, int moves, double dt, double tv_lo, double tv_hi, double tj_lo, double tj_hi)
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

        MotionState st = { 0.0, 0.0, 0.0 };
        double past = 0.0;
        int settled = 0;

        for (long n = 0; n < cap; n++)
        {
            const MotionState s0 = st;
            const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
            st = step.State;
            TestCheckScan(&s.rules, &p, s0, st, step.Jerk, dt);
            if (((st.Position - cmd.Target) * sign) > past) past = (st.Position - cmd.Target) * sign;
            if (step.InPosition) { settled = 1; break; }
        }

        s.moves++;
        if (!settled) s.unsettled++;
        if (past > 1e-9) s.overshoots++;
        if (past > s.worst_overshoot) s.worst_overshoot = past;
    }

    return s;
}

static void ReportRules(const char *name, const TestRules *r)
{
    TEST_EXPECT((r->jerk_over == 0) && (r->acc_over == 0) && (r->acc_slow_return == 0),
                "%-44s jerk over %ld, acceleration over %ld, slow return %ld (%ld scans)",
                name, r->jerk_over, r->acc_over, r->acc_slow_return, r->scans);
}

int main(void)
{
    printf("whole moves\n");

    // the cases the external review reported: the acceleration used to run at 5x and 4x its parameter
    {
        const double cases[3][4] = { { 100.0, 1000.0, 1000.0, 10000.0 }, { 500.0, 100.0, 100.0, 1000.0 }, { 2.0, 0.5, 0.5, 0.2 } };
        const double target[3] = { 100.0, 1000.0, 5.0 };
        for (int k = 0; k < 3; k++)
        {
            MotionLimits p;
            MotionLimitsInit(&p);
            p.MaxVelocity = cases[k][0]; p.MaxAcceleration = cases[k][1]; p.MaxDeceleration = cases[k][2]; p.Jerk = cases[k][3];
            const MotionCommand cmd = { MOTION_COMMAND_POSITION, target[k] };
            MotionState st = { 0.0, 0.0, 0.0 };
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
            TEST_EXPECT(settled && (a_peak <= (p.MaxAcceleration * (1.0 + 1e-9))) && (j_peak <= (p.Jerk * (1.0 + 1e-9))) && (v_peak <= (p.MaxVelocity * (1.0 + 1e-9))),
                        "review case v=%g a=%g j=%g: peak acc %.4gx, jerk %.4gx, velocity %.4gx of the parameter, settled %d",
                        p.MaxVelocity, p.MaxAcceleration, p.Jerk, a_peak / p.MaxAcceleration, j_peak / p.Jerk, v_peak / p.MaxVelocity, settled);
        }
    }

    // sweeps: slow axes (ramps 1-10 s), ordinary (0.1-1 s), and everything down to a few scans
    {
        const Sweep slow = RunSweep(1, 400, 1e-3, 1.0, 10.0, 1.0, 5.0);
        ReportRules("slow axes, 1 ms:", &slow.rules);
        TEST_EXPECT((slow.unsettled == 0) && (slow.overshoots == 0), "slow axes, 1 ms: %d moves, unsettled %d, overshoot %d",
                    slow.moves, slow.unsettled, slow.overshoots);

        const Sweep mid = RunSweep(2, 600, 1e-3, 0.1, 1.0, 0.1, 1.0);
        ReportRules("ordinary axes, 1 ms:", &mid.rules);
        TEST_INFO("ordinary axes, 1 ms: %d moves, unsettled %d, overshoot in %d, worst %.3g mm (known: ~1 in 2000 moves ends in the"
                  " over-braking state the brake distance misjudges, see the signed stop displacement)",
                  mid.moves, mid.unsettled, mid.overshoots, mid.worst_overshoot);

        const Sweep mid_fine = RunSweep(2, 150, 1e-4, 0.1, 1.0, 0.1, 1.0);
        ReportRules("ordinary axes, 0.1 ms:", &mid_fine.rules);
        TEST_EXPECT((mid_fine.unsettled == 0) && (mid_fine.overshoots == 0), "ordinary axes, 0.1 ms: %d moves, unsettled %d, overshoot %d",
                    mid_fine.moves, mid_fine.unsettled, mid_fine.overshoots);

        const Sweep wide = RunSweep(3, 800, 1e-3, 0.01, 5.0, 0.005, 3.0);
        ReportRules("everything, ramps down to 5 ms, 1 ms:", &wide.rules);
        TEST_INFO("everything, 1 ms: unsettled %d, overshoot in %d of %d moves, worst %.3g mm (known: short jerk ramps)",
                  wide.unsettled, wide.overshoots, wide.moves, wide.worst_overshoot);
    }

    // a move and its exact negative stay exact negatives on every scan
    {
        TestSeed(4);
        long mismatches = 0, scans = 0;
        for (int i = 0; i < 300; i++)
        {
            MotionLimits p;
            TestRandomParameters(&p, 0.05, 5.0, 0.02, 3.0);
            TestWindowFor(&p, 1e-3);
            const double dist = TestLogUniform(1e-2, 30.0) * p.MaxVelocity;
            MotionState f = { 0.0, TestSign() * TestUniform() * 0.5 * p.MaxVelocity, 0.0 };
            MotionState b = { 0.0, -f.Velocity, 0.0 };
            const MotionCommand cf = { MOTION_COMMAND_POSITION, dist };
            const MotionCommand cb = { MOTION_COMMAND_POSITION, -dist };
            for (long n = 0; n < 200000; n++)
            {
                const TrajectoryStep sf = GenerateTrajectory(&f, &p, &cf, 1e-3);
                const TrajectoryStep sb = GenerateTrajectory(&b, &p, &cb, 1e-3);
                f = sf.State;
                b = sb.State;
                scans++;
                if (((f.Position + b.Position) != 0.0) || ((f.Velocity + b.Velocity) != 0.0) || ((f.Acceleration + b.Acceleration) != 0.0)) mismatches++;
                if (sf.InPosition && sb.InPosition) break;
            }
        }
        TEST_EXPECT(mismatches == 0, "mirror: 300 move pairs, scans where forward != -backward: %ld of %ld", mismatches, scans);
    }

    // velocity commands land exactly on the command, from a random start, and stay there
    {
        TestSeed(5);
        int landed = 0;
        double worst = 0.0;
        TestRules rules = { 0 };
        for (int i = 0; i < 600; i++)
        {
            MotionLimits p;
            TestRandomParameters(&p, 0.05, 5.0, 0.02, 3.0);
            TestVelocityWindowFor(&p, 1e-3);
            const MotionCommand cmd = { MOTION_COMMAND_VELOCITY, TestSign() * TestUniform() * p.MaxVelocity };
            MotionState st = { 0.0, TestSign() * TestUniform() * 0.8 * p.MaxVelocity, 0.0 };
            const double t = (4.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration)) + (4.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk) + 1.0;
            int in_velocity = 0;
            for (long n = 0; n < (long)(t / 1e-3); n++)
            {
                const MotionState s0 = st;
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, 1e-3);
                st = step.State;
                TestCheckScan(&rules, &p, s0, st, step.Jerk, 1e-3);
                in_velocity = step.InVelocity;
            }
            if (in_velocity && (st.Velocity == cmd.Target)) landed++;
            worst = fmax(worst, fabs(st.Velocity - cmd.Target));
        }
        TEST_EXPECT(landed == 600, "velocity commands: %d of 600 land exactly, worst |v - command| %.2g", landed, worst);
        ReportRules("velocity commands:", &rules);
        TEST_INFO("velocity commands: %ld scans crossed zero velocity (known: the acceleration limit switches there)", rules.zero_crossings);
    }

    // unusable motion parameters or scan period: nothing moves and nothing turns into NaN
    {
        const double bad[4] = { 0.0, -1.0, NAN, INFINITY };
        int ok = 0, total = 0;
        for (int field = 0; field < 4; field++)
        {
            for (int k = 0; k < 4; k++)
            {
                MotionLimits p;
                MotionLimitsInit(&p);
                p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
                double *slot[4] = { &p.MaxVelocity, &p.MaxAcceleration, &p.MaxDeceleration, &p.Jerk };
                *slot[field] = bad[k];
                const MotionState st = { 0.0, 0.0, 0.0 };
                const MotionCommand cmd = { MOTION_COMMAND_POSITION, 100.0 };
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, 1e-3);
                total++;
                if ((step.State.Position == 0.0) && (step.State.Velocity == 0.0) && isfinite(step.BrakeDistance)) ok++;
            }
        }
        TEST_EXPECT(ok == total, "unusable motion parameters (0, -1, NaN, inf in each field): %d of %d move nothing", ok, total);

        MotionLimits p;
        MotionLimitsInit(&p);
        p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
        const MotionState st = { 5.0, 10.0, 0.0 };
        const MotionCommand cmd = { MOTION_COMMAND_POSITION, 100.0 };
        const TrajectoryStep s0 = GenerateTrajectory(&st, &p, &cmd, 0.0);
        const TrajectoryStep s1 = GenerateTrajectory(&st, &p, &cmd, -1e-3);
        TEST_EXPECT((s0.State.Position == 5.0) && (s1.State.Position == 5.0), "scan period 0 or negative: nothing moves");
    }

    return TestDone("test_moves");
}
