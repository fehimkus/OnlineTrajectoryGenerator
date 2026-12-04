// motion parameters changed in the middle of a move: on every scan the parameters in force are
// honoured, a value that is already exceeded is walked back at full jerk, and the move stops on its
// target - past it only as far as the hardest stop at the change already carried it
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
    TestBegin("test_params");
    printf("motion parameters changed mid-move (1 ms)\n");
    const double dt = 1e-3;

    for (int sc = 0; sc < 8; sc++)
    {
        TestSeed(1000 + (uint64_t)sc);
        TestRate moves = { 0 };
        TestRate settle = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };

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

            MotionState st = { 0.0, 0.0, 0.0, 0.0 };
            TestRules mr = { 0 };
            TestNewMove(&mr);
            int settled = 0, nan = 0;
            double past = 0.0, allowed = 0.0;
            int short_ramp = (fmin(p.MaxAcceleration, p.MaxDeceleration) / (p.Jerk * dt)) < 20.0;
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
                    short_ramp = short_ramp || ((fmin(p.MaxAcceleration, p.MaxDeceleration) / (p.Jerk * dt)) < 20.0);
                    allowed = fmax(allowed, TestStopReach(&st, &p, cmd.Target) - (cmd.Target - st.Position));       // past the target the hardest stop already goes
                }

                const MotionState s0 = st;
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
                st = step.State;
                TestCheckScan(&mr, &p, s0, &step, dt);
                if (!isfinite(st.Position) || !isfinite(st.Velocity) || !isfinite(st.Acceleration)) { nan = 1; break; }
                past = fmax(past, st.Position - cmd.Target);
                settled = step.InPosition;
            }

            const int rules_ok = TestRulesJudge(&rules, &mr);
            const double free_over = past - allowed - p.InPositionWindow;      // overshoot no physics forced
            const int over_bad = (free_over > 0.0) && !short_ramp;
            const int passed = rules_ok && !nan && !over_bad;
            if (nan) rules.nan_runs++;
            if ((allowed > p.InPositionWindow) && (past > p.InPositionWindow)) TestRateForced(&moves);
            if ((free_over > 0.0) && short_ramp) moves.known++;
            TestRateRun(&moves, passed, over_bad ? free_over : 0.0);
            TestRateRun(&settle, settled, 0.0);
            TestRulesAdd(&total, &mr);
            if (!passed && TestRateShow(&moves))
            {
                printf("        %s, move %d: v %.4g a %.4g d %.4g j %.4g (after the change) | rules %s, NaN %d, past the target %.4g mm (forced %.4g)\n",
                       SCENARIO[sc], i, p.MaxVelocity, p.MaxAcceleration, p.MaxDeceleration, p.Jerk, rules_ok ? "ok" : "broken", nan, past, allowed);
            }
        }

        TestRateReport(SCENARIO[sc], "moves", "", "mm past the target", &moves, 1);
        TestRuleRatesReport(SCENARIO[sc], "moves", &rules, &total);
        TestRateReport(SCENARIO[sc], "moves", "settled in time (a forced overshoot can still be on its way back)", "", &settle, 0);
    }

    // velocity mode: MaxVelocity cut below the command, then raised above it again
    {
        TestSeed(77);
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        for (int i = 0; i < 300; i++)
        {
            MotionLimits p;
            TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
            const MotionCommand cmd = { MOTION_COMMAND_VELOCITY, TestSign() * p.MaxVelocity * (0.5 + (0.5 * TestUniform())) };
            const double cut = fabs(cmd.Target) * (0.2 + (0.6 * TestUniform()));
            const double t = (p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration)) + (2.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk);
            const long phase = (long)((10.0 * t) / dt);
            MotionState st = { 0.0, 0.0, 0.0, 0.0 };
            TestRules mr = { 0 };
            TestNewMove(&mr);
            int hits = 0;
            double miss = 0.0;
            for (long n = 0; n < (3 * phase); n++)
            {
                if (n == phase) p.MaxVelocity = cut;
                if (n == (2 * phase)) p.MaxVelocity = 2.0 * fabs(cmd.Target);
                const MotionState s0 = st;
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
                st = step.State;
                TestCheckScan(&mr, &p, s0, &step, dt);
                const double want = ((n >= phase) && (n < (2 * phase))) ? copysign(cut, cmd.Target) : cmd.Target;
                if ((n == (phase - 1)) || (n == ((2 * phase) - 1)) || (n == ((3 * phase) - 1)))
                {
                    if (st.Velocity == want) hits++;
                    miss = fmax(miss, fabs(st.Velocity - want));
                }
            }
            TestRulesJudge(&rules, &mr);
            TestRulesAdd(&total, &mr);
            TestRateRun(&rate, hits == 3, miss);
            if ((hits != 3) && TestRateShow(&rate)) printf("        velocity mode, move %d: missed one of the three speeds by %.3g mm/s\n", i, miss);
        }
        TestRateReport("velocity mode, MaxVelocity cut and raised", "moves", "landed exactly on all three speeds", "mm/s", &rate, 1);
        TestRuleRatesReport("velocity mode, MaxVelocity cut and raised", "moves", &rules, &total);
    }

    return TestDone("test_params");
}
