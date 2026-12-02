// motion parameters changed in the middle of a move: on every scan the parameters in force are
// honoured, and a value that is already exceeded is walked back at full jerk
#include "test_util.h"

static const char *SCENARIO[] = { "velocity lowered", "velocity raised", "acceleration lowered while accelerating",
                                  "deceleration lowered while braking", "jerk lowered", "jerk raised",
                                  "all four redrawn", "three random changes per move" };

static void Redraw(MotionLimits *p)
{
    const double neg = p->NegativeLimit, pos = p->PositiveLimit, win = p->InPositionWindow;
    TestRandomParameters(p, 0.05, 3.0, 0.03, 2.0);
    p->NegativeLimit = neg; p->PositiveLimit = pos; p->InPositionWindow = win;
}

int main(void)
{
    printf("motion parameters changed mid-move (1 ms)\n");
    const double dt = 1e-3;

    for (int sc = 0; sc < 8; sc++)
    {
        TestSeed(1000 + (uint64_t)sc);
        TestRules rules = { 0 };
        int unsettled = 0;

        for (int i = 0; i < 250; i++)
        {
            MotionLimits p;
            TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
            TestWindowFor(&p, dt);

            const double dist = TestLogUniform(0.5, 20.0) * p.MaxVelocity;
            const MotionCommand cmd = { MOTION_COMMAND_POSITION, dist };
            const double t_move = (dist / p.MaxVelocity) + (p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration))
                                  + (2.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk);
            const int changes = (sc == 7) ? 3 : 1;
            double when[3];
            int done[3] = { 0, 0, 0 };
            for (int k = 0; k < changes; k++) when[k] = TestUniform() * t_move * 1.1;

            MotionState st = { 0.0, 0.0, 0.0 };
            int settled = 0;
            const long cap = (long)((20.0 * t_move) / dt) + (long)(20.0 / dt);

            for (long n = 0; (n < cap) && !settled; n++)
            {
                for (int k = 0; k < changes; k++)
                {
                    if (done[k]) continue;
                    int fire = ((double)n * dt) >= when[k];
                    if (sc == 2) fire = (st.Acceleration > (0.5 * p.MaxAcceleration)) && (st.Velocity > 0.0);
                    if (sc == 3) fire = (st.Acceleration < (-0.5 * p.MaxDeceleration)) && (st.Velocity > 0.0);
                    if (!fire) continue;
                    done[k] = 1;
                    switch (sc)
                    {
                        case 0: p.MaxVelocity *= 0.2 + (0.7 * TestUniform()); break;
                        case 1: p.MaxVelocity *= 1.2 + (1.8 * TestUniform()); break;
                        case 2: p.MaxAcceleration *= 0.1 + (0.5 * TestUniform()); break;
                        case 3: p.MaxDeceleration *= 0.1 + (0.5 * TestUniform()); break;
                        case 4: p.Jerk *= 0.1 + (0.6 * TestUniform()); break;
                        case 5: p.Jerk *= 1.5 + (3.5 * TestUniform()); break;
                        default: Redraw(&p); break;
                    }
                    TestWindowFor(&p, dt);
                }

                const MotionState s0 = st;
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
                st = step.State;
                TestCheckScan(&rules, &p, s0, st, step.Jerk, dt);
                settled = step.InPosition;
            }
            if (!settled) unsettled++;
        }

        TEST_EXPECT((rules.jerk_over == 0) && (rules.acc_over == 0) && (rules.acc_slow_return == 0),
                    "%-40s jerk over %ld, acceleration over %ld, slow return %ld (%ld scans)",
                    SCENARIO[sc], rules.jerk_over, rules.acc_over, rules.acc_slow_return, rules.scans);
        if (unsettled > 0)
        {
            TEST_INFO("%-40s %d of 250 moves not settled in time (known: signed stop displacement, or a forced overshoot still on its way back)",
                      SCENARIO[sc], unsettled);
        }
    }

    // velocity mode: MaxVelocity cut below the command, then raised above it again
    {
        TestSeed(77);
        int landed = 0;
        TestRules rules = { 0 };
        for (int i = 0; i < 300; i++)
        {
            MotionLimits p;
            TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
            const MotionCommand cmd = { MOTION_COMMAND_VELOCITY, TestSign() * p.MaxVelocity * (0.5 + (0.5 * TestUniform())) };
            const double cut = fabs(cmd.Target) * (0.2 + (0.6 * TestUniform()));
            const double t = (p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration)) + (2.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk);
            const long phase = (long)((10.0 * t) / dt);
            MotionState st = { 0.0, 0.0, 0.0 };
            int hits = 0;
            for (long n = 0; n < (3 * phase); n++)
            {
                if (n == phase) p.MaxVelocity = cut;
                if (n == (2 * phase)) p.MaxVelocity = 2.0 * fabs(cmd.Target);
                const MotionState s0 = st;
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
                st = step.State;
                TestCheckScan(&rules, &p, s0, st, step.Jerk, dt);
                const double want = ((n >= phase) && (n < (2 * phase))) ? copysign(cut, cmd.Target) : cmd.Target;
                if (((n == (phase - 1)) || (n == ((2 * phase) - 1)) || (n == ((3 * phase) - 1))) && (st.Velocity == want)) hits++;
            }
            if (hits == 3) landed++;
        }
        TEST_EXPECT(landed == 300, "velocity mode, MaxVelocity cut and raised: %d of 300 land exactly on all three speeds", landed);
        TEST_EXPECT((rules.jerk_over == 0) && (rules.acc_over == 0) && (rules.acc_slow_return == 0),
                    "velocity mode, MaxVelocity cut and raised: jerk over %ld, acceleration over %ld, slow return %ld",
                    rules.jerk_over, rules.acc_over, rules.acc_slow_return);
    }

    return TestDone("test_params");
}
