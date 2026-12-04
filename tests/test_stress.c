// stress: moves with 1-10 triggers each at random moments. a trigger scales one or several motion
// parameters by x0.2 .. x5 (up or down) and/or hands in a new command. checks per scan that the
// parameters in force are honoured, and per move that nothing swings around its target for ever (a
// move either settles, or is still on its way back from an overshoot the physics forced) and that a
// position move goes past its target no further than the hardest stop at the last trigger carried it
#include "test_util.h"

int main(void)
{
    TestBegin("test_stress");
    printf("stress: random parameter changes and new commands mid-move (1 ms)\n");
    const double dt = 1e-3;
    const int moves = 2000;
    TestSeed(1);

    TestRate rate = { 0 };
    TestRuleRates rules = { 0 };
    TestRules total = { 0 };
    long triggers = 0, zc_big = 0;
    int settled_n = 0, travelling = 0;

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

        int fired = 0, done = 0, sign_changes = 0, nan = 0;
        double last_trigger = 0.0, prev_v = 0.0;
        MotionState st = { 0.0, 0.0, 0.0, 0.0 };
        TestRules mr = { 0 };
        TestNewMove(&mr);
        double side0 = st.Position - cmd.Target, over = 0.0, allowed = 0.0;
        int short_ramp = (fmin(p.MaxAcceleration, p.MaxDeceleration) / (p.Jerk * dt)) < 20.0;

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
                    short_ramp = short_ramp || ((fmin(p.MaxAcceleration, p.MaxDeceleration) / (p.Jerk * dt)) < 20.0);
                }
                if (kind >= 2)
                {
                    cmd.Target = vel_mode ? (TestSign() * TestUniform() * p.MaxVelocity)
                                          : (st.Position + (TestSign() * TestLogUniform(0.1, 20.0) * p.MaxVelocity));
                    side0 = st.Position - cmd.Target;      // a new target: the overshoot is measured again
                    over = 0.0;
                    allowed = 0.0;
                }
                if (!vel_mode) allowed = fmax(allowed, TestStopReach(&st, &p, cmd.Target) - fabs(cmd.Target - st.Position));
            }

            const MotionState s0 = st;
            const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, dt);
            st = step.State;
            TestCheckScan(&mr, &p, s0, &step, dt);
            if (!isfinite(st.Position) || !isfinite(st.Velocity) || !isfinite(st.Acceleration)) { nan = 1; break; }
            if (((s0.Velocity * st.Velocity) < 0.0) && ((st.Acceleration * st.Velocity) > 0.0) && (fabs(st.Acceleration) > (5.0 * p.MaxAcceleration))) zc_big++;
            if (!vel_mode && ((side0 * (st.Position - cmd.Target)) < 0.0)) over = fmax(over, fabs(st.Position - cmd.Target));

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

        const int swinging = !done && (sign_changes >= 4);
        const int rules_ok = TestRulesJudge(&rules, &mr);
        const double free_over = over - allowed - p.InPositionWindow;
        const int over_bad = (free_over > 0.0) && !short_ramp;
        const int passed = rules_ok && !nan && !swinging && !over_bad;
        if (nan) rules.nan_runs++;
        if (done) settled_n++;
        else if (!swinging) travelling++;
        if ((allowed > p.InPositionWindow) && (over > p.InPositionWindow)) TestRateForced(&rate);
        if ((free_over > 0.0) && short_ramp) rate.known++;
        TestRateRun(&rate, passed, over_bad ? free_over : 0.0);
        TestRulesAdd(&total, &mr);
        if (!passed && TestRateShow(&rate))
        {
            printf("        move %d (%s, %d triggers): rules %s, NaN %d, swinging %d, past the target %.4g mm (forced %.4g)\n",
                   i, vel_mode ? "velocity" : "position", n_trig, rules_ok ? "ok" : "broken", nan, swinging, over, allowed);
        }
    }

    TEST_INFO("%d moves, %ld triggers, %ld scans: settled %d, still on the way back from a forced overshoot %d",
              moves, triggers, total.scans, settled_n, travelling);
    TestRateReport("stress", "moves", "not swinging, not past the target unforced", "mm", &rate, 1);
    TestRuleRatesReport("stress:", "moves", &rules, &total);
    TEST_INFO("reversals landing above 5x MaxAcceleration: %ld (known: the acceleration limit switches at zero velocity)", zc_big);

    return TestDone("test_stress");
}
