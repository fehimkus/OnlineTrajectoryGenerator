// shared by test_vel, test_acc, test_dec, test_jerk and test_allparams: random motion parameters
// on a Fibonacci clock. each move picks a random moment and, from there,
// changes its parameters 1, 1, 2, 3, 5, 8, 13 ... scans apart: a burst of changes one scan apart
// first, slower and slower after, so every phase of a move meets both. time is scans, never the
// wall clock. every change draws again from the move's base values, never compounded:
//   up      one parameter, x1 .. x100
//   down    one parameter, x0.01 .. x1; MaxVelocity alone is 0 instead at ~10 % of its changes (a feed
//           hold), released back to the base when the clock runs out
//   all     all four, each x0.01 .. x100
// for MaxVelocity, MaxAcceleration, MaxDeceleration and Jerk each, and all four together. every
// scenario runs five ways: a plain position move; with software limits, the target sometimes
// beyond one; with limits and a new target at ~30 % of the changes; a jog between the limits, its
// speed and direction redrawn at ~30 % of the changes; and a position move whose limits are moved at
// ~30 % of the changes, sometimes behind the axis, which is left outside; and a velocity command
// with no limits, its speed and direction redrawn at ~30 % of the changes. a velocity command passes
// when between two changes the velocity never goes past the command (clamped to MaxVelocity) by more
// than the velocity window beyond what the state carried it at the change, and it lands on it.
// a move passes when on every scan the jerk, acceleration and velocity rules hold and nothing is
// NaN, it never stops past its target or a limit by more than the hardest stop at the last change
// already carried it (that much is forced, and counted apart), it is never in position outside a
// limit, and it settles. a move that ever ran a jerk ramp under 20 scans is in the granularity
// regime: what it overshoots there is counted apart too, not failed. every variant is a part, its
// moves split evenly between up and down (or all four random)
#ifndef TEST_RANDOM_H
#define TEST_RANDOM_H

#include "test_util.h"

enum { P_VEL, P_ACC, P_DEC, P_JERK, P_ALL };
enum { K_UP, K_DOWN, K_ALL };
enum { V_PLAIN, V_LIMITS, V_COMMANDS, V_JOG, V_MOVING_LIMITS, V_VELOCITY, N_VARIANTS };

static const char *PARAM_NAME[5] = { "MaxVelocity", "MaxAcceleration", "MaxDeceleration", "Jerk", "all four" };
static const char *VARIANT_NAME[N_VARIANTS] = { "plain", "limits", "limits+commands", "jog", "moving limits", "velocity" };

#define RAMP_SCANS_OK 20.0      // jerk ramps shorter than this many scans are the granularity regime (see CLAUDE.md)

typedef struct
{
    TestRate moves;             // the move as a whole, excess in mm past target or limit
    TestRuleRates rules;
    TestRules total;
    long changes;
} Score;

static double Draw(int kind)
{
    if (kind == K_UP) return TestLogUniform(1.0, 100.0);
    if (kind == K_DOWN) return TestLogUniform(0.01, 1.0);
    return TestLogUniform(0.01, 100.0);
}

static void Change(MotionConstraints *p, const MotionConstraints *base, int param, int kind, double dt)
{
    double *slot[4] = { &p->MaxVelocity, &p->MaxAcceleration, &p->MaxDeceleration, &p->Jerk };
    const double from[4] = { base->MaxVelocity, base->MaxAcceleration, base->MaxDeceleration, base->Jerk };

    for (int f = 0; f < 4; f++)
    {
        if ((param == P_ALL) || (param == f)) *slot[f] = from[f] * Draw(kind);
    }
    if ((param == P_VEL) && (kind == K_DOWN) && (TestUniform() < 0.1))
    {
        p->MaxVelocity = 0.0;       // a feed hold, override 0 %. drawn in this scenario alone, the others keep their sequence
    }
    TestWindowFor(p, dt);
    TestVelocityWindowFor(p, dt);
}

static int ShortRamp(const MotionConstraints *p, const MotionState *st, double dt)
{
    return TestRampScans(p, st->JerkApplicable, dt) < RAMP_SCANS_OK;     // on the jerk the core runs on, the velocity ramp counted (test_util.h)
}

// where the move has to stop: the target, or the limit in front of it; a jog stops at the limit it
// runs at, or - told 0 - at the one it is past
static double Effective(const MotionConstraints *p, const MotionCommand *cmd, const MotionState *st, int limits_on)
{
    if (cmd->Type == MOTION_COMMAND_VELOCITY)
    {
        if (cmd->Target > 0.0) return p->PositiveLimit;
        if (cmd->Target < 0.0) return p->NegativeLimit;
        return fmax(p->NegativeLimit, fmin(p->PositiveLimit, st->Position));
    }
    return limits_on ? fmax(p->NegativeLimit, fmin(p->PositiveLimit, cmd->Target)) : cmd->Target;
}

// how far past the target, and past each limit, the hardest stop from here already goes - or the
// axis itself, when a limit was moved past it
static void Forced(const MotionState *st, const MotionConstraints *p, double goal, double side0, int limits_on, double *over, double *breach)
{
    *over = fmax(*over, TestStopPast(st, p, goal, (side0 > 0.0) ? 1.0 : -1.0));
    if (limits_on)
    {
        const double up = st->Position + TestStopReach(st, p, st->Position + 1e9);       // the stop if it ran on upwards
        const double down = st->Position - TestStopReach(st, p, st->Position - 1e9);
        *breach = fmax(*breach, fmax(up - p->PositiveLimit, p->NegativeLimit - down));
        *breach = fmax(*breach, fmax(st->Position - p->PositiveLimit, p->NegativeLimit - st->Position));      // a limit moved past the axis: it is that far out already
    }
}

// a velocity segment starts at a change: the command as the core will hold it (clamped to
// MaxVelocity), the way it is approached from the velocity it has, and how far past it the state's
// acceleration already carries it (its settling velocity on the jerk parameter)
static void VelocitySegment(const MotionState *st, const MotionConstraints *p, const MotionCommand *cmd,
                            double *v_cmd, double *way, double *forced, double *over)
{
    const double settle = st->Velocity + ((st->Acceleration * fabs(st->Acceleration)) / (2.0 * p->Jerk));
    *v_cmd = fmax(-p->MaxVelocity, fmin(p->MaxVelocity, cmd->Target));
    *way = (*v_cmd > st->Velocity) ? 1.0 : ((*v_cmd < st->Velocity) ? -1.0 : ((st->Acceleration >= 0.0) ? 1.0 : -1.0));
    *forced = fmax(0.0, (*way) * (settle - *v_cmd));
    *over = 0.0;
}

static void RunMove(Score *sc, int param, int kind, int variant)
{
    const double dt = 1e-3;
    MotionConstraints base;
    TestRandomParameters(&base, 0.05, 2.0, 0.03, 1.0);
    TestWindowFor(&base, dt);
    TestVelocityWindowFor(&base, dt);
    MotionConstraints p = base;

    const int limits_on = (variant != V_PLAIN) && (variant != V_VELOCITY);
    const int velmode = (variant == V_VELOCITY);
    const double sign = TestSign();
    const double dist = TestLogUniform(0.5, 20.0) * base.MaxVelocity;
    MotionCommand cmd = { MOTION_COMMAND_POSITION, sign * dist };
    const int jog = (variant == V_JOG);
    if (jog || velmode) cmd = (MotionCommand){ MOTION_COMMAND_VELOCITY, sign * TestLogUniform(0.1, 1.0) * base.MaxVelocity };
    if (limits_on)
    {
        const double ahead = dist * TestLogUniform(0.5, 1.5);          // the target sometimes beyond it
        const double behind = dist + base.MaxVelocity;
        p.PositiveLimit = (sign > 0.0) ? ahead : behind;
        p.NegativeLimit = (sign > 0.0) ? -behind : -ahead;
    }

    // the Fibonacci clock: from a random moment, intervals 1, 1, 2, 3, 5 ... scans
    const double t_move = (dist / base.MaxVelocity) + (base.MaxVelocity / fmin(base.MaxAcceleration, base.MaxDeceleration))
                          + (2.0 * fmax(base.MaxAcceleration, base.MaxDeceleration) / base.Jerk);
    long next = 1 + (long)(TestUniform() * 1.2 * t_move / dt);
    long fib_a = 1, fib_b = 1;
    const long last_change = next + (long)(30.0 / dt);                 // the clock runs ~25 changes, up to ~30 s

    MotionState st = { 0.0, 0.0, 0.0, 0.0 };
    TestRules mr = { 0 };
    TestNewMove(&mr);
    double goal = Effective(&p, &cmd, &st, limits_on);
    double side0 = st.Position - goal;
    double allowed_over = 0.0, allowed_breach = 0.0;
    Forced(&st, &p, goal, side0, limits_on, &allowed_over, &allowed_breach);
    double over = 0.0, breach = 0.0;
    int nan = 0, inpos_outside = 0, short_ramp = ShortRamp(&p, &st, dt), settled = 0, swinging = 0;
    long changes = 0;
    long budget = -1;           // the scan by which it has to have settled, fixed when the clock runs out
    double v_cmd = 0.0, v_way = 1.0, v_forced = 0.0, v_over = 0.0, v_free = -INFINITY, v_seen = 0.0, v_seen_forced = 0.0;      // velocity command, this segment
    if (velmode) VelocitySegment(&st, &p, &cmd, &v_cmd, &v_way, &v_forced, &v_over);

    long n = 0;
    for (;; n++)
    {
        if ((n == next) && (n <= last_change))      // a change on the clock
        {
            Change(&p, &base, param, kind, dt);
            changes++;
            short_ramp = short_ramp || ShortRamp(&p, &st, dt);
            int new_goal = 0;
            if ((variant == V_COMMANDS) && (TestUniform() < 0.3))      // a new target: the overshoot starts again
            {
                cmd.Target = st.Position + (TestSign() * TestLogUniform(0.1, 20.0) * base.MaxVelocity);
                new_goal = 1;
            }
            if (velmode)        // the segment before this change is judged, a new one starts
            {
                v_free = fmax(v_free, v_over - v_forced - p.InVelocityWindow);
                if (v_over > v_seen) { v_seen = v_over; v_seen_forced = v_forced; }
                if (TestUniform() < 0.3) cmd.Target = TestSign() * TestLogUniform(0.1, 1.0) * base.MaxVelocity;
                VelocitySegment(&st, &p, &cmd, &v_cmd, &v_way, &v_forced, &v_over);
            }
            if (jog && (TestUniform() < 0.3))       // a new jog speed, either way
            {
                cmd.Target = TestSign() * TestLogUniform(0.1, 1.0) * base.MaxVelocity;
                new_goal = 1;
            }
            if ((variant == V_MOVING_LIMITS) && (TestUniform() < 0.3))      // one limit moved, sometimes behind the axis
            {
                const double moved = st.Position + (TestSign() * TestLogUniform(0.01, 3.0) * base.MaxVelocity);
                if (moved > st.Position)
                {
                    if (moved > p.NegativeLimit) p.PositiveLimit = moved;
                }
                else if (moved < p.PositiveLimit)
                {
                    p.NegativeLimit = moved;
                }
                if (TestUniform() < 0.5)        // or the other way round: the limit moved past the axis, which is left outside
                {
                    if ((st.Position - base.MaxVelocity) > p.NegativeLimit) p.PositiveLimit = st.Position - (TestLogUniform(0.001, 0.5) * base.MaxVelocity);
                }
                new_goal = 1;
            }
            if (new_goal)
            {
                const double was = goal;
                goal = Effective(&p, &cmd, &st, limits_on);
                if (goal != was)
                {
                    side0 = st.Position - goal;
                    over = 0.0;
                    allowed_over = 0.0;
                }
            }
            Forced(&st, &p, goal, side0, limits_on, &allowed_over, &allowed_breach);
            const long step_len = fib_a;
            fib_a = fib_b;
            fib_b = step_len + fib_b;
            next = n + step_len;
        }

        if ((n == (last_change + 1)) && (p.MaxVelocity == 0.0))        // the clock has run out on a feed hold: released, or it never settles
        {
            p.MaxVelocity = base.MaxVelocity;
            if (velmode)
            {
                v_free = fmax(v_free, v_over - v_forced - p.InVelocityWindow);
                if (v_over > v_seen) { v_seen = v_over; v_seen_forced = v_forced; }
                VelocitySegment(&st, &p, &cmd, &v_cmd, &v_way, &v_forced, &v_over);
            }
            Forced(&st, &p, goal, side0, limits_on, &allowed_over, &allowed_breach);
        }

        const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, dt);
        if (!TestStateFinite(&st)) { nan = 1; break; }

        if (!jog && !velmode && ((side0 * (st.Position - goal)) < 0.0)) over = fmax(over, fabs(st.Position - goal));     // crossed to the other side of where it stops
        if (velmode) v_over = fmax(v_over, v_way * (st.Velocity - v_cmd));
        if (limits_on)
        {
            breach = fmax(breach, fmax(st.Position - p.PositiveLimit, p.NegativeLimit - st.Position));
            if (step.InPosition && ((st.Position > (p.PositiveLimit + p.InPositionWindow)) || (st.Position < (p.NegativeLimit - p.InPositionWindow)))) inpos_outside = 1;
        }

        if (n > last_change)        // the clock has run out: settle
        {
            const int at_goal = (fabs(st.Position - goal) <= p.InPositionWindow) && (fabs(st.Velocity) <= p.InVelocityWindow);
            if (velmode ? (step.InVelocity && (st.Velocity == v_cmd))
                        : (step.InPosition || ((jog || (goal != cmd.Target)) && at_goal && (fabs(st.Acceleration) <= (p.Jerk * dt)))))
            {
                settled = 1;
                break;
            }
            if (budget < 0)
            {
                // the way to the goal, and - from a brake that still runs away from it - out and back
                const double speed = jog ? fmin(p.MaxVelocity, fabs(cmd.Target)) : p.MaxVelocity;
                const double away = velmode ? 0.0 : fmax(0.0, -TestStopReach(&st, &p, goal));
                budget = n + (long)(((velmode ? 0.0 : ((fabs(goal - st.Position) + (2.0 * away)) / speed))
                                     + (20.0 * fmax(fabs(st.Velocity), p.MaxVelocity) / fmin(p.MaxAcceleration, p.MaxDeceleration))      // from the speed it has, not only the one it may have
                                     + (20.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk) + 30.0) / dt);
            }
            if (n > budget)
            {
                swinging = 1;       // neither parked nor standing at the limit long after the last change
                break;
            }
        }
    }

    const double tol = TestPastTol(&p);
    if (velmode)
    {
        v_free = fmax(v_free, v_over - v_forced - p.InVelocityWindow);
        if (v_over > v_seen) { v_seen = v_over; v_seen_forced = v_forced; }
    }
    const int vel_bad = velmode && (v_free > 0.0);
    const double over_free = over - allowed_over - tol;            // overshoot no physics forced
    const double breach_free = breach - fmax(0.0, allowed_breach) - tol;
    const double gran = TestCaseGranularity();     // what the scan's granularity explains (test_util.h)
    const int over_past = !jog && (over_free > 0.0) && (goal == cmd.Target);        // past a limit is judged as a breach, not an overshoot
    const int breach_past = limits_on && (breach_free > 0.0);
    const int over_bad = over_past && (over_free > gran);
    const int breach_bad = breach_past && (breach_free > gran);
    const int rules_ok = TestRulesJudge(&sc->rules, &mr);
    const double excess = fmax(fmax(over_bad ? over_free : 0.0, breach_bad ? breach_free : 0.0), vel_bad ? v_free : 0.0);
    const int stop_bad = over_bad || breach_bad || (vel_bad && !short_ramp);      // the velocity rule's granularity is still the ramp under 20 scans
    const int passed = rules_ok && !nan && !stop_bad && !inpos_outside && settled;

    if (nan) sc->rules.nan_runs++;
    if (((allowed_over > tol) && (over > tol)) || ((allowed_breach > tol) && (breach > tol))
        || (velmode && (v_seen_forced > p.InVelocityWindow) && (v_seen > p.InVelocityWindow))) TestRateForced(&sc->moves);      // went past, and the physics had left no choice
    if (!stop_bad && (over_past || breach_past || vel_bad)) sc->moves.known++;
    TestRateRun(&sc->moves, passed, stop_bad ? excess : 0.0);
    TestRulesAdd(&sc->total, &mr);
    sc->changes += changes;

    if (!passed)
    {
        TestDetail(&sc->moves, "%s %s, %s: base v %.4g a %.4g d %.4g j %.4g, %ld changes | rules %s, NaN %d, past target %.4g (forced %.4g), past limit %.4g (forced %.4g), in position outside %d, settled %d%s", PARAM_NAME[param], (kind == K_UP) ? "up" : ((kind == K_DOWN) ? "down" : "random"), VARIANT_NAME[variant],
               base.MaxVelocity, base.MaxAcceleration, base.MaxDeceleration, base.Jerk, changes, rules_ok ? "ok" : "broken", nan,
               over, allowed_over, breach, allowed_breach, inpos_outside, settled, swinging ? " (neither parked nor at the limit)" : "");
        if (velmode) printf("          velocity: past the command by %.4g mm/s (forced %.4g), unforced %.4g\n", v_seen, v_seen_forced, v_free);
    }
}

// one parameter up and down, or all four random, each six ways; the test's moves split evenly
static int RandomParameterTest(int param, const char *name_of_test, int argc, char **argv)
{
    TestBegin(name_of_test, argc, argv);
    TestTitle("%s: random %s on a Fibonacci clock (1, 1, 2, 3, 5 ... scans apart, x0.01 .. x100 of the base, 1 ms)",
              name_of_test, PARAM_NAME[param]);
    const int kinds = (param == P_ALL) ? 1 : 2;

    for (int v = 0; v < N_VARIANTS; v++)
    {
        if (!TestPart()) continue;
        TestRuleRates var_rules = { 0 };
        TestRules var_total = { 0 };
        long changes = 0, moves_run = 0;
        for (int kind = 0; kind < 3; kind++)
        {
            if ((param == P_ALL) != (kind == K_ALL)) continue;     // one parameter up or down, or all four random
            Score sc = { 0 };
            const long n = TestShare(1.0, (double)(N_VARIANTS * kinds));
            for (long i = 0; i < n; i++)
            {
                if (!TestCase(kind, i)) continue;
                RunMove(&sc, param, kind, v);
            }

            char name[80];
            snprintf(name, sizeof name, "%s, %s %s", VARIANT_NAME[v], PARAM_NAME[param],
                     (kind == K_UP) ? "up" : ((kind == K_DOWN) ? "down" : "random"));
            TestRateReport(name, "moves", "", (v == V_VELOCITY) ? "mm/s past the command" : "mm past target or limit", &sc.moves, 1);
            TestRuleRatesAdd(&var_rules, &sc.rules);
            TestRulesAdd(&var_total, &sc.total);
            changes += sc.changes;
            moves_run += sc.moves.runs;
        }
        char name[48];
        snprintf(name, sizeof name, "%s:", VARIANT_NAME[v]);
        TestRuleRatesReport(name, "moves", &var_rules, &var_total);
        TEST_INFO("%-40s %ld moves, %ld parameter changes, %ld scans", name, moves_run, changes, var_total.scans);
    }

    return TestDone();
}

#endif
