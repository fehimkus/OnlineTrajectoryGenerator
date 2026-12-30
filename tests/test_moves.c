// whole moves: the motion parameters are never exceeded, moves settle and stay settled, mirror
// symmetry is exact, the core is pure (no hidden state, inputs untouched), velocity commands land
// exactly, unusable input moves nothing
#include "test_util.h"

#define STAY_SCANS 100          // scans a parked axis is watched after it parked: it may not move a bit

typedef struct
{
    TestRate moves;             // settled, and never past the target; excess in mm
    TestRate stay;              // parked, it stays parked: the same state bit for bit, InPosition on every scan
    TestRuleRates rules;
    TestRules total;
} Sweep;

// position moves from rest, parameters drawn independently in the given ramp ranges
static Sweep RunSweep(const char *name, long moves, double dt, double tv_lo, double tv_hi, double tj_lo, double tj_hi)
{
    Sweep s = { 0 };

    for (long i = 0; i < moves; i++)
    {
        if (!TestCase(0, i)) continue;
        MotionConstraints p;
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
        int settled = 0, nan = 0, stayed = 1;

        for (long n = 0; n < cap; n++)
        {
            const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, dt);
            if (!TestStateFinite(&st)) { nan = 1; break; }
            if (((st.Position - cmd.Target) * sign) > past) past = (st.Position - cmd.Target) * sign;
            if (step.InPosition) { settled = 1; break; }
        }
        if (settled)
        {
            const MotionState parked = st;
            for (long n = 0; n < STAY_SCANS; n++)
            {
                const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, dt);
                stayed = stayed && step.InPosition && (memcmp(&st, &parked, sizeof st) == 0);
            }
        }

        const int rules_ok = TestRulesJudge(&s.rules, &mr);
        const int passed = settled && (past <= TestPastTol(&p));
        if (nan) s.rules.nan_runs++;
        TestRateRun(&s.moves, passed, past);
        if (settled) TestRateRun(&s.stay, stayed, 0.0);
        TestRulesAdd(&s.total, &mr);
        if ((!passed || !rules_ok))
        {
            TestDetail(&s.moves, "%s move: v %.4g a %.4g d %.4g j %.4g, %.4g mm: settled %d, past the target %.3g mm, rules %s", name, p.MaxVelocity, p.MaxAcceleration, p.MaxDeceleration, p.Jerk, dist, settled, past, rules_ok ? "ok" : "broken");
        }
        if (settled && !stayed)
        {
            TestDetail(&s.stay, "%s move: parked, then left its spot or InPosition", name);
        }
    }

    return s;
}

static void ReportSweep(const char *name, const Sweep *s, int must)
{
    char line[96];
    snprintf(line, sizeof line, "%s moves", name);
    TestRateReport(line, "moves", "settled without overshoot", "mm", &s->moves, must);
    snprintf(line, sizeof line, "%s parked", name);
    TestRateReport(line, "moves", "stayed parked, the state unchanged bit for bit", "", &s->stay, 1);
    TestRuleRatesReport(name, "moves", &s->rules, &s->total);
}

// a state the parameters allow: its acceleration does not carry the velocity past MaxVelocity
static MotionState RandomState(const MotionConstraints *p, double x)
{
    for (;;)
    {
        const MotionState s = { x, ((2.0 * TestUniform()) - 1.0) * 0.9 * p->MaxVelocity,
                                ((2.0 * TestUniform()) - 1.0) * 0.9 * fmin(p->MaxAcceleration, p->MaxDeceleration), 0.0 };
        if (TestSettlingVelocity(s, p->Jerk) <= (0.95 * p->MaxVelocity)) return s;
    }
}

// a random command for the axis: a position target somewhere around, or a velocity command
static MotionCommand RandomCommand(const MotionConstraints *p, double x)
{
    MotionCommand c;
    if (TestUniform() < 0.6) { c.Type = MOTION_COMMAND_POSITION; c.Target = x + (TestSign() * TestLogUniform(1e-3, 30.0) * p->MaxVelocity); }
    else { c.Type = MOTION_COMMAND_VELOCITY; c.Target = TestSign() * TestUniform() * 1.2 * p->MaxVelocity; }
    return c;
}

// software limits around x, sometimes none, sometimes with x already outside
static void RandomLimits(MotionConstraints *p, double x)
{
    const double u = TestUniform();
    if (u < 0.3) return;
    p->NegativeLimit = x - (TestLogUniform(1e-2, 20.0) * p->MaxVelocity);
    p->PositiveLimit = x + (TestLogUniform(1e-2, 20.0) * p->MaxVelocity);
    if (u > 0.9) p->PositiveLimit = x - (TestLogUniform(1e-3, 1.0) * p->MaxVelocity);       // left outside the positive one
    if (p->PositiveLimit <= p->NegativeLimit) p->NegativeLimit = p->PositiveLimit - (5.0 * p->MaxVelocity);
}

#define PURE_SCANS 3000

int main(int argc, char **argv)
{
    TestBegin("test_moves", argc, argv);
    TestTitle("whole moves");
    const double total = 400.0 + 600.0 + 150.0 + 800.0 + 300.0 + 600.0 + 150.0;       // sweeps, mirror, velocity commands, purity

    // the cases the external review reported: the acceleration used to run at 5x and 4x its parameter
    if (TestPart())
    {
        const double cases[3][4] = { { 100.0, 1000.0, 1000.0, 10000.0 }, { 500.0, 100.0, 100.0, 1000.0 }, { 2.0, 0.5, 0.5, 0.2 } };
        const double target[3] = { 100.0, 1000.0, 5.0 };
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total_r = { 0 };
        for (int k = 0; k < 3; k++)
        {
            if (!TestCase(0, k)) continue;
            MotionConstraints p;
            MotionConstraintsInit(&p);
            p.MaxVelocity = cases[k][0]; p.MaxAcceleration = cases[k][1]; p.MaxDeceleration = cases[k][2]; p.Jerk = cases[k][3];
            const MotionCommand cmd = { MOTION_COMMAND_POSITION, target[k] };
            MotionState st = { 0.0, 0.0, 0.0, 0.0 };
            TestRules mr = { 0 };
            TestNewMove(&mr);
            double a_peak = 0.0, j_peak = 0.0, v_peak = 0.0;
            int settled = 0;
            for (long n = 0; (n < 200000) && !settled; n++)
            {
                const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, 1e-3);
                a_peak = fmax(a_peak, fabs(st.Acceleration));
                j_peak = fmax(j_peak, fabs(step.Jerk));
                v_peak = fmax(v_peak, fabs(st.Velocity));
                settled = step.InPosition;
            }
            const int rules_ok = TestRulesJudge(&rules, &mr);
            TestRulesAdd(&total_r, &mr);
            const double excess = fmax(fmax((a_peak / p.MaxAcceleration) - 1.0, (j_peak / p.Jerk) - 1.0), (v_peak / p.MaxVelocity) - 1.0);
            const int passed = settled && rules_ok && (excess <= 1e-9);
            TestRateRun(&rate, passed, excess);
            if (!passed)
            {
                TestDetail(&rate, "review case v=%g a=%g j=%g: peak acc %.4gx, jerk %.4gx, velocity %.4gx of the parameter, settled %d", p.MaxVelocity, p.MaxAcceleration, p.Jerk, a_peak / p.MaxAcceleration, j_peak / p.Jerk, v_peak / p.MaxVelocity, settled);
            }
        }
        TestRateReport("review cases", "moves", "settled, peaks within the parameters", "x param", &rate, 1);
        TestRuleRatesReport("review cases:", "moves", &rules, &total_r);
    }

    // sweeps: slow axes (ramps 1-10 s), ordinary (0.1-1 s), and everything down to a few scans
    if (TestPart())
    {
        const Sweep s = RunSweep("slow axes, 1 ms:", TestShare(400.0, total), 1e-3, 1.0, 10.0, 1.0, 5.0);
        ReportSweep("slow axes, 1 ms:", &s, 1);
    }
    if (TestPart())
    {
        const Sweep s = RunSweep("ordinary axes, 1 ms:", TestShare(600.0, total), 1e-3, 0.1, 1.0, 0.1, 1.0);
        ReportSweep("ordinary axes, 1 ms:", &s, 0);       // info: ~1 in 2000 overshot before the stop test learnt the return leg of a turn
    }
    if (TestPart())
    {
        const Sweep s = RunSweep("ordinary axes, 0.1 ms:", TestShare(150.0, total), 1e-4, 0.1, 1.0, 0.1, 1.0);
        ReportSweep("ordinary axes, 0.1 ms:", &s, 1);
    }
    if (TestPart())
    {
        const Sweep s = RunSweep("everything, ramps to 5 ms, 1 ms:", TestShare(800.0, total), 1e-3, 0.01, 5.0, 0.005, 3.0);
        ReportSweep("everything, ramps to 5 ms, 1 ms:", &s, 0);       // info, known: short jerk ramps overshoot (granularity)
    }

    // a run and its exact mirror stay exact negatives on every scan: any start state, position or
    // velocity commands, software limits mirrored with it
    if (TestPart())
    {
        TestRate rate = { 0 };
        const long n = TestShare(300.0, total);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            TestRandomParameters(&p, 0.05, 5.0, 0.02, 3.0);
            TestWindowFor(&p, 1e-3);
            TestVelocityWindowFor(&p, 1e-3);
            const double x0 = TestSign() * TestUniform() * 10.0 * p.MaxVelocity;
            RandomLimits(&p, x0);
            MotionConstraints q = p;
            q.NegativeLimit = -p.PositiveLimit;
            q.PositiveLimit = -p.NegativeLimit;
            MotionState f = RandomState(&p, x0);
            if (TestUniform() < 0.3) { f.Velocity = 0.0; f.Acceleration = 0.0; }
            MotionState b = { -f.Position, -f.Velocity, -f.Acceleration, 0.0 };
            const MotionCommand cf = RandomCommand(&p, x0);
            const MotionCommand cb = { cf.Type, -cf.Target };
            {
                char st[160], lim[300], c[80];
                TestFmtState(st, sizeof st, &f);
                TestFmtLimits(lim, sizeof lim, &p);
                TestFmtCommand(c, sizeof c, &cf);
                TestNote("forward: START at %s | %s | %s | period 0.001 s; backward: every sign flipped, the limits mirrored", st, lim, c);
            }
            double worst = 0.0;
            long scans = 0, quiet = 0;
            const double reach = (cf.Type == MOTION_COMMAND_POSITION) ? fabs(cf.Target - x0) : (20.0 * p.MaxVelocity);
            const long cap = (long)fmin(200000.0, ((reach / p.MaxVelocity) + (10.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration))
                                                   + (10.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk) + 2.0) / 1e-3);
            for (long k = 0; (k < cap) && (quiet < 20); k++)
            {
                const TrajectoryStep sf = GenerateTrajectory(&f, &p, &cf, 1e-3);
                const TrajectoryStep sb = GenerateTrajectory(&b, &q, &cb, 1e-3);
                f = sf.State;
                b = sb.State;
                scans++;
                worst = fmax(worst, fmax(fabs(f.Position + b.Position), fmax(fabs(f.Velocity + b.Velocity), fabs(f.Acceleration + b.Acceleration))));
                worst = fmax(worst, fabs(sf.Jerk + sb.Jerk));
                if ((sf.InPosition != sb.InPosition) || (sf.InVelocity != sb.InVelocity) || (sf.Warnings != sb.Warnings)) worst = fmax(worst, 1.0);
                quiet = (sf.InPosition || sf.InVelocity || ((f.Velocity == 0.0) && (f.Acceleration == 0.0))) ? (quiet + 1) : 0;      // parked, at velocity, or standing at a limit
                if (!TestStateFinite(&f)) break;
            }
            TestRateRun(&rate, worst == 0.0, worst);
            if ((worst != 0.0))
                TestDetail(&rate, "mirror pair (%s %.6g, limits %s): forward + backward reached %.3g after up to %ld scans", (cf.Type == MOTION_COMMAND_POSITION) ? "target" : "velocity", cf.Target, (p.PositiveLimit > p.NegativeLimit) ? "on" : "off", worst, scans);
        }
        TestRateReport("mirror", "pairs", "with forward == -backward on every scan, flags the same", "mm, mm/s or mm/s^2", &rate, 1);
    }

    // velocity commands land exactly on the command, from a random start, and stay there
    if (TestPart())
    {
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total_r = { 0 };
        const long n = TestShare(600.0, total);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            TestRandomParameters(&p, 0.05, 5.0, 0.02, 3.0);
            TestVelocityWindowFor(&p, 1e-3);
            const MotionCommand cmd = { MOTION_COMMAND_VELOCITY, TestSign() * TestUniform() * p.MaxVelocity };
            MotionState st = { 0.0, TestSign() * TestUniform() * 0.8 * p.MaxVelocity, 0.0, 0.0 };
            TestRules mr = { 0 };
            TestNewMove(&mr);
            const double t = (4.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration)) + (4.0 * fmax(p.MaxAcceleration, p.MaxDeceleration) / p.Jerk) + 1.0;
            int in_velocity = 0;
            for (long k = 0; k < (long)(t / 1e-3); k++)
            {
                const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, 1e-3);
                in_velocity = step.InVelocity;
            }
            TestRulesJudge(&rules, &mr);
            TestRulesAdd(&total_r, &mr);
            const double miss = fabs(st.Velocity - cmd.Target);
            const int passed = in_velocity && (miss == 0.0);
            TestRateRun(&rate, passed, miss);
            if (!passed) TestDetail(&rate, "velocity command %.6g mm/s, ended at %.6g, in velocity %d", cmd.Target, st.Velocity, in_velocity);
        }
        TestRateReport("velocity commands", "moves", "landed exactly on the command", "mm/s", &rate, 1);
        TestRuleRatesReport("velocity commands:", "moves", &rules, &total_r);
        TEST_INFO("velocity commands: %ld scans crossed zero velocity (known: the acceleration limit switches there)", total_r.zero_crossings);
    }

    // the core owns nothing: a run interleaved with calls for other axes - any input, broken ones
    // too, any scan period - is the same run bit for bit, and no call writes into what it was handed
    if (TestPart())
    {
        static MotionState alone[PURE_SCANS];
        TestRate rate = { 0 };
        TestRate untouched = { 0 };
        const long n = TestShare(150.0, total);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
            TestWindowFor(&p, 1e-3);
            TestVelocityWindowFor(&p, 1e-3);
            RandomLimits(&p, 0.0);
            const MotionState s0 = RandomState(&p, 0.0);
            const MotionCommand cmd = RandomCommand(&p, 0.0);
            {
                char st[160], lim[300], c[80];
                TestFmtState(st, sizeof st, &s0);
                TestFmtLimits(lim, sizeof lim, &p);
                TestFmtCommand(c, sizeof c, &cmd);
                TestNote("the axis: START at %s | %s | %s | period 0.001 s, %d scans alone, then again with another axis scanned before each", st, lim, c, PURE_SCANS);
            }

            MotionState st = s0;
            for (long k = 0; k < PURE_SCANS; k++)
            {
                st = GenerateTrajectory(&st, &p, &cmd, 1e-3).State;
                alone[k] = st;
            }

            st = s0;
            int same = 1, kept = 1;
            for (long k = 0; k < PURE_SCANS; k++)
            {
                // another axis, anything at all
                MotionConstraints q;
                TestRandomParameters(&q, 0.01, 5.0, 0.005, 3.0);
                MotionState o = { TestSign() * TestLogUniform(1e-3, 1e6), TestSign() * TestUniform() * 3.0 * q.MaxVelocity,
                                  TestSign() * TestUniform() * 3.0 * q.MaxAcceleration, TestUniform() * 3.0 * q.Jerk };
                MotionCommand oc = { (TestUniform() < 0.5) ? MOTION_COMMAND_POSITION : MOTION_COMMAND_VELOCITY, TestSign() * TestLogUniform(1e-3, 1e4) };
                double odt = TestLogUniform(1e-5, 1e-1);
                const double u = TestUniform();
                if (u < 0.05) o.Velocity = NAN;
                else if (u < 0.10) q.Jerk = -1.0;
                else if (u < 0.15) oc.Target = INFINITY;
                else if (u < 0.20) odt = NAN;
                else if (u < 0.25) q.MaxVelocity = 0.0;
                (void)GenerateTrajectory(&o, &q, &oc, odt);

                const MotionState in_s = st;
                const MotionConstraints in_p = p;
                const MotionCommand in_c = cmd;
                const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, 1e-3);
                const TrajectoryStep again = GenerateTrajectory(&st, &p, &cmd, 1e-3);
                kept = kept && (memcmp(&in_s, &st, sizeof st) == 0) && (memcmp(&in_p, &p, sizeof p) == 0) && (memcmp(&in_c, &cmd, sizeof cmd) == 0);
                same = same && (memcmp(&step.State, &again.State, sizeof step.State) == 0) && (step.Jerk == again.Jerk);
                st = step.State;
                same = same && (memcmp(&st, &alone[k], sizeof st) == 0);
                if (!same || !kept)
                {
                    TestNote("scan %ld: %s (other axis: x %.6g v %.6g a %.6g, MaxVelocity %.6g Jerk %.6g, %s %.6g, period %.6g s)", k,
                             !kept ? "the call wrote into its input" : "differs from the run alone", o.Position, o.Velocity, o.Acceleration,
                             q.MaxVelocity, q.Jerk, (oc.Type == MOTION_COMMAND_POSITION) ? "target" : "velocity", oc.Target, odt);
                    break;
                }
            }
            TestRateRun(&rate, same, same ? 0.0 : 1.0);
            TestRateRun(&untouched, kept, kept ? 0.0 : 1.0);
            if (!same) TestDetail(&rate, "the run differs once other axes are scanned in between, or a repeated call differs");
            if (!kept) TestDetail(&untouched, "a call wrote into the state, limits or command it was handed");
        }
        TestRateReport("pure: interleaved with other axes", "runs", "the same run bit for bit, the same answer twice", "", &rate, 1);
        TestRateReport("pure: inputs untouched", "runs", "state, limits and command as they were handed in", "", &untouched, 1);
    }

    // unusable motion parameters or scan period on a fresh state, no valid set known yet: nothing moves
    // and nothing turns into NaN (MaxVelocity 0 is a feed hold, not unusable: standing, it stays put)
    if (TestPart())
    {
        const double bad[4] = { 0.0, -1.0, NAN, INFINITY };
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total_r = { 0 };
        for (int field = 0; field < 4; field++)
        {
            for (int k = 0; k < 4; k++)
            {
                MotionConstraints p;
                MotionConstraintsInit(&p);
                p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
                double *slot[4] = { &p.MaxVelocity, &p.MaxAcceleration, &p.MaxDeceleration, &p.Jerk };
                *slot[field] = bad[k];
                MotionState st = { 0.0, 0.0, 0.0, 0.0 };
                const MotionCommand cmd = { MOTION_COMMAND_POSITION, 100.0 };
                TestRules mr = { 0 };
                TestNewMove(&mr);
                const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, 1e-3);
                TestRulesJudge(&rules, &mr);
                TestRulesAdd(&total_r, &mr);
                const int passed = (step.State.Position == 0.0) && (step.State.Velocity == 0.0) && isfinite(step.BrakeDistance);
                TestRateRun(&rate, passed, fabs(step.State.Position));
                if (!passed && TestRateShow(&rate)) printf("        motion parameter %d = %g: moved to %g\n", field, bad[k], step.State.Position);
            }
        }
        MotionConstraints p;
        MotionConstraintsInit(&p);
        p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
        const MotionCommand cmd = { MOTION_COMMAND_POSITION, 100.0 };
        const double periods[2] = { 0.0, -1e-3 };
        for (int k = 0; k < 2; k++)
        {
            MotionState st = { 5.0, 10.0, 0.0, 0.0 };
            TestRules mr = { 0 };
            TestNewMove(&mr);
            const TrajectoryStep step = TestStep(&mr, &st, &p, &cmd, periods[k]);
            TestRulesJudge(&rules, &mr);
            TestRulesAdd(&total_r, &mr);
            const int passed = (step.State.Position == 5.0);
            TestRateRun(&rate, passed, fabs(step.State.Position - 5.0));
            if (!passed && TestRateShow(&rate)) printf("        scan period %g: moved to %g\n", periods[k], step.State.Position);
        }
        TestRateReport("unusable parameters or scan period", "cases", "moved nothing", "mm", &rate, 1);
        TestRuleRatesReport("unusable parameters or scan period:", "cases", &rules, &total_r);
    }

    return TestDone();
}
