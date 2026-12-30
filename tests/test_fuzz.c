// fuzz: wild but valid input, far outside what the other tests draw. every case is an axis whose
// motion parameters spread over nine decades (MaxVelocity 1e-3 .. 1e6 mm/s, velocity ramps 1 ms ..
// 10 s), a start state anywhere (inside or outside the software limits, velocity up to 3 x
// MaxVelocity, acceleration up to 3 x the parameter that applies, a JerkApplicable carried in up to
// 10 x the jerk) and any command (a position anywhere, a velocity up to 2 x MaxVelocity, exactly 0 or
// exactly MaxVelocity). two regimes, by the scan period against the jerk ramp (TestRampScans: min(A, D)
// over J, or sqrt(V / J) where MaxVelocity is reached first, the ramp is triangular):
//   inside    ramps of 20 .. 100 scans - the envelope the core is meant for (CLAUDE.md, Open: a
//             shorter ramp is granularity, checking it belongs to the motion layer): everything must hold
//   outside   anything from 20 scans per ramp down to a scan several ramps long: the jerk, the
//             acceleration, the kinematics and the contract must still hold; the velocity rule and
//             coming to rest are counted, not judged
// parts: a period per case (inside, outside), the period redrawn every scan (inside), single scans.
// per case: nothing NaN, and the axis comes to rest - parked, at velocity, or standing at a limit -
// within its budget. overshoot is not judged here (the other tests do, on ordinary axes)
#include "test_util.h"

#define REST_SCANS 10           // scans in a row it has to rest

typedef struct
{
    TestRate rest;              // came to rest in its budget
    TestRuleRates rules;
    TestRules total;
} Tally;

// the shortest change from 0 to v on acceleration a and jerk j (see test_optimal)
static double PhaseTime(double v, double a, double j)
{
    return (v >= ((a * a) / j)) ? ((v / a) + (a / j)) : (2.0 * sqrt(v / j));
}

// motion parameters over nine decades; jerk ramp tj = min(A, D) / J, the time scale t_char the
// shortest speeding up to MaxVelocity and braking from it. inside the envelope the jerk ramp is kept
// within 1/30 of the velocity ramp, so a case stays a few thousand scans
static void WildAxis(MotionConstraints *p, int inside, double *t_char, double *tj)
{
    MotionConstraintsInit(p);
    p->MaxVelocity = TestLogUniform(1e-3, 1e6);
    p->MaxAcceleration = p->MaxVelocity / TestLogUniform(1e-3, 10.0);
    p->MaxDeceleration = p->MaxVelocity / TestLogUniform(1e-3, 10.0);
    const double a_min = fmin(p->MaxAcceleration, p->MaxDeceleration);
    const double tv = p->MaxVelocity / a_min;
    *tj = inside ? TestLogUniform(tv / 30.0, 3.0 * tv) : TestLogUniform(1e-4, 10.0);
    p->Jerk = a_min / *tj;
    *t_char = PhaseTime(p->MaxVelocity, p->MaxAcceleration, p->Jerk) + PhaseTime(p->MaxVelocity, p->MaxDeceleration, p->Jerk);
}

static double Pick(double exact, double drawn, double p_exact)
{
    return (TestUniform() < p_exact) ? exact : drawn;
}

// a start state anywhere, limits around it (or none, or behind it), a command of any kind
static void WildStart(MotionConstraints *p, double t_char, MotionState *st, MotionCommand *cmd)
{
    const double V = p->MaxVelocity;
    const double reach = V * t_char;        // what one ramp covers: the length scale of the axis
    memset(st, 0, sizeof *st);
    st->Position = TestSign() * TestUniform() * 10.0 * reach;
    st->Velocity = Pick(0.0, TestSign() * Pick(V, TestUniform() * 3.0 * V, 0.1), 0.2);
    // up to 3 x the parameter that applies (speeding up or braking), but no state whose own
    // acceleration carries the velocity past 4 x MaxVelocity before any jerk can null it: that is
    // physics, not the core, and the way back from it would take days of scans
    for (int k = 0; k < 20; k++)
    {
        const double sg = TestSign();
        const double lim = ((sg * st->Velocity) < 0.0) ? p->MaxDeceleration : p->MaxAcceleration;
        st->Acceleration = Pick(0.0, sg * TestUniform() * 3.0 * lim, 0.3);
        if (fabs(st->Velocity + ((st->Acceleration * fabs(st->Acceleration)) / (2.0 * p->Jerk))) <= (4.0 * V)) break;
        st->Acceleration = 0.0;
    }
    const double u = TestUniform();
    st->JerkApplicable = (u < 0.6) ? 0.0 : ((u < 0.8) ? (p->Jerk * TestLogUniform(1.0, 10.0)) : (p->Jerk * TestUniform()));

    const double w = TestUniform();
    if (w < 0.4)
    {
        p->NegativeLimit = 0.0;      // off
        p->PositiveLimit = 0.0;
    }
    else
    {
        p->NegativeLimit = st->Position - (TestLogUniform(1e-3, 30.0) * reach);
        p->PositiveLimit = st->Position + (TestLogUniform(1e-3, 30.0) * reach);
        if (w > 0.8)        // the axis left outside one of them
        {
            if (TestUniform() < 0.5) p->PositiveLimit = st->Position - (TestLogUniform(1e-4, 3.0) * reach);
            else p->NegativeLimit = st->Position + (TestLogUniform(1e-4, 3.0) * reach);
            if (p->PositiveLimit <= p->NegativeLimit)
            {
                if (TestUniform() < 0.5) p->NegativeLimit = p->PositiveLimit - (TestLogUniform(1e-2, 30.0) * reach);
                else p->PositiveLimit = p->NegativeLimit + (TestLogUniform(1e-2, 30.0) * reach);
            }
        }
    }

    if (TestUniform() < 0.5)
    {
        cmd->Type = MOTION_COMMAND_POSITION;
        cmd->Target = st->Position + (TestSign() * Pick(0.0, TestLogUniform(1e-6, 30.0) * reach, 0.05));
    }
    else
    {
        cmd->Type = MOTION_COMMAND_VELOCITY;
        cmd->Target = Pick(0.0, TestSign() * Pick(V, TestUniform() * 2.0 * V, 0.1), 0.1);
    }
}

// one case run to rest. inside: the scan period gives the jerk ramp 20 .. 100 scans (jitter: each scan
// redrawn down to a hundredth of that); outside: from 20 scans per ramp to several ramps per scan
static void Run(Tally *tl, int inside, int jitter)
{
    MotionConstraints p;
    double t_char, tj;
    WildAxis(&p, inside, &t_char, &tj);
    tj = TestRampScans(&p, 0.0, 1.0);       // the ramp the axis really runs: a triangular one is sqrt(V / J), shorter than min(A, D) / J
    const double dt_max = inside ? (tj / TestLogUniform(20.0, 100.0)) : (fmin(tj / 20.0, 3.0 * t_char) * TestLogUniform(1.0, fmax(1.0, 60.0 * t_char / tj)));
    TestWindowFor(&p, dt_max);
    TestVelocityWindowFor(&p, dt_max);
    MotionState st;
    MotionCommand cmd;
    WildStart(&p, t_char, &st, &cmd);

    // the way to the target, or with limits on to either limit, plus out and back what the state
    // carries: its acceleration nulled, then the fastest velocity on the way braked
    const double settle = fabs(st.Velocity + ((st.Acceleration * fabs(st.Acceleration)) / (2.0 * p.Jerk)));
    const double v_peak = fmax(fabs(st.Velocity), settle);
    const double t_peak = (fabs(st.Acceleration) / p.Jerk) + (v_peak / fmin(p.MaxAcceleration, p.MaxDeceleration)) + t_char;
    const int limits_on = (p.PositiveLimit > p.NegativeLimit);
    const double dist = ((cmd.Type == MOTION_COMMAND_POSITION) ? fabs(cmd.Target - st.Position) : 0.0)
                        + (limits_on ? (fabs(st.Position - p.NegativeLimit) + fabs(st.Position - p.PositiveLimit)) : 0.0) + (2.0 * v_peak * t_peak);
    const double speed = ((cmd.Type == MOTION_COMMAND_VELOCITY) && limits_on && (cmd.Target != 0.0)) ? fmin(p.MaxVelocity, fabs(cmd.Target)) : p.MaxVelocity;      // a jog drives back at its own speed
    const double t_budget = (dist / speed) + (3.0 * t_peak) + (20.0 * t_char) + (200.0 * dt_max);
    const long cap = 20000000;
    const MotionState s_start = st;
    TestRules mr = { 0 };
    TestNewMove(&mr);
    int nan = 0, quiet = 0;
    double t = 0.0;

    for (long n = 0; (n < cap) && (t < t_budget) && (quiet < REST_SCANS); n++)
    {
        const double h = jitter ? (dt_max * TestLogUniform(0.01, 1.0)) : dt_max;
        const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, h);
        t += h;
        if (!TestStateFinite(&st)) { nan = 1; break; }
        const int rests = step.InPosition || step.InVelocity || ((st.Velocity == 0.0) && (st.Acceleration == 0.0) && (step.Jerk == 0.0));
        quiet = rests ? (quiet + 1) : 0;
    }

    const int rules_ok = TestRulesJudge(&tl->rules, &mr);
    TestRulesAdd(&tl->total, &mr);
    if (nan) tl->rules.nan_runs++;
    const int rested = (quiet >= REST_SCANS);
    TestRateRun(&tl->rest, rested && !nan, 0.0);
    if ((!rested || !rules_ok || nan))
    {
        TestDetail(&tl->rest, "v %.4g a %.4g d %.4g j %.4g, dt %.4g s (%.3g scans per jerk ramp)%s, limits %.6g .. %.6g, %s %.6g, from x %.6g v %.4g a %.4g J %.4g: rested %d, rules %s, NaN %d; ended x %.6g v %.4g a %.4g", p.MaxVelocity, p.MaxAcceleration, p.MaxDeceleration, p.Jerk, dt_max, tj / dt_max, jitter ? " (jitter down to 1/100)" : "",
               p.NegativeLimit, p.PositiveLimit, (cmd.Type == MOTION_COMMAND_POSITION) ? "target" : "velocity", cmd.Target,
               s_start.Position, s_start.Velocity, s_start.Acceleration, s_start.JerkApplicable,
               rested, rules_ok ? "ok" : "broken", nan, st.Position, st.Velocity, st.Acceleration);
    }
}

static void Report(const char *name, const Tally *tl, int must)
{
    TestRateReport(name, "cases", "came to rest in the budget, nothing NaN", "", &tl->rest, must);
    char line[64];
    snprintf(line, sizeof line, "%s:", name);
    TestRuleRatesReportVel(line, "cases", &tl->rules, &tl->total, must);
}

int main(int argc, char **argv)
{
    TestBegin("test_fuzz", argc, argv);
    TestTitle("fuzz: axes over nine decades, wild start states and commands; inside and outside the 20-scan jerk ramp envelope");
    const double total = 3.0 + 2.0 + 3.0 + 2.0;
    static const char *NAME[3] = { "fuzz inside, one period per case", "fuzz inside, the period redrawn every scan", "fuzz outside, one period per case" };

    for (int k = 0; k < 3; k++)
    {
        if (!TestPart()) continue;
        Tally tl;
        memset(&tl, 0, sizeof tl);
        const long n = TestShare((k == 1) ? 2.0 : 3.0, total);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            Run(&tl, k < 2, k == 1);
        }
        Report(NAME[k], &tl, k < 2);
    }

    // single scans from a wild state, the scan period anywhere (sometimes 0): only the contract and
    // the rules, so it covers a lot. inside or outside the envelope by the period drawn
    if (TestPart())
    {
        Tally in, out;
        memset(&in, 0, sizeof in);
        memset(&out, 0, sizeof out);
        const long n = TestShare(2.0, total) * 10;
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            double t_char, tj;
            WildAxis(&p, TestUniform() < 0.5, &t_char, &tj);
            const double dt = Pick(0.0, tj * TestLogUniform(1e-3, 100.0), 0.05);
            TestWindowFor(&p, fmax(dt, 1e-6));
            TestVelocityWindowFor(&p, fmax(dt, 1e-6));
            MotionState st;
            MotionCommand cmd;
            WildStart(&p, t_char, &st, &cmd);
            Tally *tl = ((dt == 0.0) || !TestRampShort(&p, st.JerkApplicable, dt)) ? &in : &out;      // on the jerk the scan runs on, the velocity ramp counted
            TestRules mr = { 0 };
            TestNewMove(&mr);
            TestStep(&mr, &st, &p, &cmd, dt);
            if (!TestStateFinite(&st)) tl->rules.nan_runs++;
            TestRulesJudge(&tl->rules, &mr);
            TestRulesAdd(&tl->total, &mr);
        }
        TestRuleRatesReportVel("fuzz inside, single scans:", "scans", &in.rules, &in.total, 1);
        TestRuleRatesReportVel("fuzz outside, single scans:", "scans", &out.rules, &out.total, 0);
    }

    return TestDone();
}
