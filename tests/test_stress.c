// stress: moves with 1-10 triggers each at random moments. a trigger scales one or several motion
// parameters by x0.2 .. x5 (up or down) and/or hands in a new command. checks per scan that the
// parameters in force are honoured, and per move that nothing swings around its target for ever:
// a move either settles, or is still on its way back from an overshoot the physics forced
#include "test_util.h"

int main(void)
{
    printf("stress: random parameter changes and new commands mid-move (1 ms)\n");
    const double dt = 1e-3;
    const int moves = 2000;
    TestSeed(1);

    TestRules rules = { 0 };
    long nan_scans = 0, triggers = 0, zc_big = 0;
    int settled = 0, travelling = 0, swinging = 0;

    for (int i = 0; i < moves; i++)
    {
        MotionLimits p;
        TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
        TestWindowFor(&p, dt);
        TestVelocityWindowFor(&p, dt);

        const int vel_mode = (TestUniform() < 0.3);
        MotionCommand cmd;
        cmd.Type = vel_mode ? MOTION_COMMAND_VELOCITY : MOTION_COMMAND_POSITION;
        cmd.Target = vel_mode ? (TestSign() * TestUniform() * p.MaxVelocity) : (TestSign() * TestLogUniform(0.5, 20.0) * p.MaxVelocity);

        const double t_scale = (20.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration)) + 5.0;
        const int n_trig = 1 + (int)(TestUniform() * 10.0);
        double when[10];
        for (int k = 0; k < n_trig; k++) when[k] = TestUniform() * t_scale;

        int fired = 0, done = 0, sign_changes = 0;
        double last_trigger = 0.0, prev_v = 0.0;
        MotionState st = { 0.0, 0.0, 0.0 };

        for (long n = 0; ; n++)
        {
            const double t = (double)n * dt;

            for (int k = 0; k < n_trig; k++)
            {
                if ((when[k] < 0.0) || (t < when[k])) continue;
                when[k] = -1.0;
                fired++;
                triggers++;
                last_trigger = t;

                const int kind = (int)(TestUniform() * 4.0);        // 0: one parameter, 1: several, 2: new command, 3: both
                if (kind != 2)
                {
                    double *slot[4] = { &p.MaxVelocity, &p.MaxAcceleration, &p.MaxDeceleration, &p.Jerk };
                    for (int f = 0; f < 4; f++)
                    {
                        const int change = (kind == 0) ? (f == (int)(TestUniform() * 4.0)) : (TestUniform() < 0.5);
                        if (change) *slot[f] *= TestLogUniform(0.2, 5.0);
                    }
                    TestWindowFor(&p, dt);
                    TestVelocityWindowFor(&p, dt);
                }
                if (kind >= 2)
                {
                    cmd.Target = vel_mode ? (TestSign() * TestUniform() * p.MaxVelocity)
                                          : (st.Position + (TestSign() * TestLogUniform(0.1, 20.0) * p.MaxVelocity));
                }
            }

            const MotionState s0 = st;
            const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
            st = step.State;
            TestCheckScan(&rules, &p, s0, st, step.Jerk, dt);
            if (!isfinite(st.Position) || !isfinite(st.Velocity) || !isfinite(st.Acceleration)) nan_scans++;
            if (((s0.Velocity * st.Velocity) < 0.0) && ((st.Acceleration * st.Velocity) > 0.0) && (fabs(st.Acceleration) > (5.0 * p.MaxAcceleration))) zc_big++;

            if ((fired == n_trig) && (vel_mode ? step.InVelocity : step.InPosition)) { done = 1; break; }

            // after the last trigger, time scaled to the parameters now in force; the last 30 s are watched
            const double budget = (vel_mode ? 0.0 : (fabs(cmd.Target - st.Position) / p.MaxVelocity))
                                  + (20.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration))
                                  + (20.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk) + 20.0;
            const double after = t - last_trigger;
            if ((fired == n_trig) && (after > (budget + 30.0))) break;
            if ((fired == n_trig) && (after > budget) && ((prev_v * st.Velocity) < 0.0)) sign_changes++;
            prev_v = st.Velocity;
        }

        if (done) settled++;
        else if (sign_changes >= 4) swinging++;
        else travelling++;
    }

    TEST_EXPECT((rules.jerk_over == 0) && (rules.acc_over == 0) && (rules.acc_slow_return == 0) && (nan_scans == 0),
                "%d moves, %ld triggers, %ld scans: jerk over %ld, acceleration over %ld, slow return %ld, NaN %ld",
                moves, triggers, rules.scans, rules.jerk_over, rules.acc_over, rules.acc_slow_return, nan_scans);
    TEST_EXPECT(swinging == 0, "swinging around the target for ever: %d of %d (settled %d, still on the way back from a forced overshoot %d)",
                swinging, moves, settled, travelling);
    TEST_INFO("reversals landing above 5x MaxAcceleration: %ld (known: the acceleration limit switches at zero velocity)", zc_big);

    return TestDone("test_stress");
}
