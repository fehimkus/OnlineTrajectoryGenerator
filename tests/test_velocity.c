// velocity commands, no software limits (with limits a jog is a move to the limit: test_limits and
// the jog variant of the Fibonacci tests). the velocity profile is one order lower than a position
// move, so its shortest form is closed: a change of dv from one constant velocity to another takes
// T = dv/A + A/J when A is reached (dv >= A^2/J), else 2*sqrt(dv/J) - on MaxAcceleration while the
// speed grows and MaxDeceleration while it shrinks.
//   same sign   standing -> v, v -> standing, v -> faster, v -> slower: within 0.5 % + 3 scans of T,
//               never shorter; a miss is rerun at a tenth of the scan and is granularity if it is
//               gone there
//   crossing    +v -> -v: no longer than braking to 0 then speeding up (the two phases), no shorter
//               than one phase of the whole change on the larger acceleration (the deceleration
//               carried through zero is the decided excess)
//   any start   a random state, acceleration on: lands on the command, past it only as far as the
//               state already carried it (its settling velocity)
//   new command a second command at a random moment of the first change
//   jitter      every scan its own period, 0.5 .. 1.5 ms and 0.1 .. 3 ms
// every run: the per-scan rules, nothing NaN, lands exactly on the command (InVelocity, v == command)
// and stays there, and never passes the command by more than the velocity window unless forced
#include "test_util.h"

#define SLOW_TOL 0.005
#define SLOW_SCANS 3.0
#define HOLD 0.2            // s at the command after landing, every scan exactly on it

enum { DT_FIXED, DT_JITTER_MILD, DT_JITTER_HARSH };

static double PhaseTime(double dv, double a, double j)
{
    return (dv >= ((a * a) / j)) ? ((dv / a) + (a / j)) : (2.0 * sqrt(dv / j));
}

typedef struct
{
    double t_land;          // s until InVelocity first, 0 if never
    int held;               // stayed exactly on the command for HOLD after landing
    double over;            // past the command, in the direction it was approached
    int nan;
    TestRules rules;
} Run;

// second command (if switch_at >= 0) handed in at that time, on the state reached
static Run RunVelocity(const MotionConstraints *base, MotionState st, double cmd1, double switch_at, double cmd2, int mode, double dt, double dt_max,
                       double *forced)
{
    Run r = { 0.0, 0, 0.0, 0, { 0 } };
    MotionConstraints p = *base;
    TestWindowFor(&p, dt_max);
    TestVelocityWindowFor(&p, dt_max);
    MotionCommand cmd = { MOTION_COMMAND_VELOCITY, cmd1 };
    TestNewMove(&r.rules);

    // which way it approaches the command, and how far past it the state already settles
    // the way is the one from the velocity it has to the command; past the command is forced as far
    // as its acceleration already carries it there (the settling velocity, on the jerk it may use)
    double settle = st.Velocity + ((st.Acceleration * fabs(st.Acceleration)) / (2.0 * p.Jerk));
    double way = (cmd.Target > st.Velocity) ? 1.0 : ((cmd.Target < st.Velocity) ? -1.0 : ((st.Acceleration >= 0.0) ? 1.0 : -1.0));
    *forced = fmax(0.0, way * (settle - cmd.Target));

    double t = 0.0, t_landed = -1.0;
    const double t_end = 60.0;
    int switched = (switch_at < 0.0);

    for (long n = 0; t < t_end; n++)
    {
        if (!switched && (t >= switch_at))
        {
            switched = 1;
            cmd.Target = cmd2;
            settle = st.Velocity + ((st.Acceleration * fabs(st.Acceleration)) / (2.0 * p.Jerk));
            way = (cmd.Target > st.Velocity) ? 1.0 : ((cmd.Target < st.Velocity) ? -1.0 : ((st.Acceleration >= 0.0) ? 1.0 : -1.0));
            *forced = fmax(*forced, way * (settle - cmd.Target));
            r.over = 0.0;
            t_landed = -1.0;
        }
        const double h = (mode == DT_JITTER_MILD) ? (dt * (0.5 + TestUniform())) : ((mode == DT_JITTER_HARSH) ? (dt * TestLogUniform(0.1, 3.0)) : dt);
        const TrajectoryStep step = TestStep(&r.rules, &st, &p, &cmd, h);
        t += h;
        if (!isfinite(st.Velocity) || !isfinite(st.Acceleration)) { r.nan = 1; break; }
        if (switched || (switch_at < 0.0)) r.over = fmax(r.over, way * (st.Velocity - cmd.Target));

        if (switched && (t_landed < 0.0) && step.InVelocity)
        {
            t_landed = t;
            r.t_land = t;
            r.held = 1;
        }
        if (t_landed >= 0.0)
        {
            if (!step.InVelocity || (st.Velocity != cmd.Target)) r.held = 0;
            if (t >= (t_landed + HOLD)) break;
        }
    }
    return r;
}

static void Judge(TestRate *rate, TestRuleRates *rules, TestRules *total, const char *name, const MotionConstraints *p,
                  const Run *r, double forced, double vwin, double t_hi, double t_lo, int timed)
{
    const int rules_ok = TestRulesJudge(rules, &r->rules);
    TestRulesAdd(total, &r->rules);
    if (r->nan) rules->nan_runs++;
    const double over = r->over - forced - vwin;
    if ((forced > vwin) && (r->over > vwin)) TestRateForced(rate);
    const int landed = (r->t_land > 0.0) && r->held;
    const int time_ok = !timed || (landed && (r->t_land <= t_hi) && (r->t_land >= t_lo));
    const int passed = rules_ok && !r->nan && landed && (over <= 0.0) && time_ok;
    TestRateRun(rate, passed, (over > 0.0) ? over : (timed && landed ? fmax(0.0, (r->t_land - t_hi) / t_hi) : 0.0));
    if (!passed)
    {
        TestDetail(rate, "%s: v %.4g a %.4g d %.4g j %.4g | landed %d (at %.5f s, allowed %.5f .. %.5f), held %d, past the command %.3g mm/s (forced %.3g), rules %s, NaN %d", name, p->MaxVelocity, p->MaxAcceleration, p->MaxDeceleration, p->Jerk, r->t_land > 0.0, r->t_land, t_lo, t_hi, r->held, r->over, forced,
               rules_ok ? "ok" : "broken", r->nan);
    }
}

// same sign changes, timed against the closed form
static void SameSign(const char *name, double dt, long changes)
{
    TestRate rate = { 0 };
    TestRuleRates rules = { 0 };
    TestRules total = { 0 };
    double worst = 1.0;

    for (long i = 0; i < changes; i++)
    {
        if (!TestCase(0, i)) continue;
        MotionConstraints p;
        TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
        const double sgn = TestSign();
        const int kind = (int)(i % 4);         // standing -> v, v -> standing, v -> faster, v -> slower
        double v0 = 0.0, v1 = 0.0;
        if (kind == 0) { v0 = 0.0; v1 = TestLogUniform(0.01, 1.0) * p.MaxVelocity; }
        if (kind == 1) { v0 = TestLogUniform(0.01, 1.0) * p.MaxVelocity; v1 = 0.0; }
        if (kind == 2) { v0 = TestUniform() * p.MaxVelocity; v1 = v0 + (TestUniform() * (p.MaxVelocity - v0)); }
        if (kind == 3) { v1 = TestUniform() * p.MaxVelocity; v0 = v1 + (TestUniform() * (p.MaxVelocity - v1)); }
        const double t_best = (v1 > v0) ? PhaseTime(v1 - v0, p.MaxAcceleration, p.Jerk) : PhaseTime(v0 - v1, p.MaxDeceleration, p.Jerk);
        if (t_best <= 0.0) continue;

        double forced = 0.0;
        const MotionState s0 = { 0.0, sgn * v0, 0.0, 0.0 };
        Run r = RunVelocity(&p, s0, sgn * v1, -1.0, 0.0, DT_FIXED, dt, dt, &forced);
        MotionConstraints pw = p;
        TestVelocityWindowFor(&pw, dt);
        double t_hi = (t_best * (1.0 + SLOW_TOL)) + (SLOW_SCANS * dt), t_lo = t_best - (SLOW_SCANS * dt);
        if (fabs(v1 - v0) <= (p.Jerk * dt * dt)) t_lo = 0.0;      // within one scan of jerk the at-velocity park lands it on the first scan, by design
        int known = 0;
        if ((r.t_land > 0.0) && ((r.t_land > t_hi) || (r.t_land < t_lo)))       // scan scaling: gone at a tenth of the scan is granularity
        {
            double f2 = 0.0;
            const Run fine = RunVelocity(&p, s0, sgn * v1, -1.0, 0.0, DT_FIXED, 0.1 * dt, 0.1 * dt, &f2);
            if ((fine.t_land > 0.0) && (fine.t_land <= ((t_best * (1.0 + SLOW_TOL)) + (SLOW_SCANS * 0.1 * dt))) && (fine.t_land >= (t_best - (SLOW_SCANS * 0.1 * dt))))
            {
                known = 1;
                t_hi = r.t_land;
                t_lo = r.t_land;
            }
        }
        if (r.t_land > 0.0) worst = fmax(worst, r.t_land / t_best);
        if (known) rate.known++;
        Judge(&rate, &rules, &total, name, &p, &r, forced, pw.InVelocityWindow, t_hi, t_lo, 1);
    }

    char what[112];
    snprintf(what, sizeof what, "landed exactly, never past, within %.1f %% + %.0f scans of the shortest change (worst %.4f x)", 100.0 * SLOW_TOL, SLOW_SCANS, worst);
    TestRateReport(name, "changes", what, "mm/s or of the time", &rate, 1);
    TestRuleRatesReport(name, "changes", &rules, &total);
}

int main(int argc, char **argv)
{
    TestBegin("test_velocity", argc, argv);
    TestTitle("velocity commands, no software limits");
    const double dt = 1e-3;
    const double total_w = (2.0 * 600.0) + 600.0 + (2.0 * 800.0) + (2.0 * 400.0);

    if (TestPart()) SameSign("same sign, 1 ms:", 1e-3, TestShare(600.0, total_w));
    if (TestPart()) SameSign("same sign, 0.1 ms:", 1e-4, TestShare(600.0, total_w));

    // crossing zero: between the two phases and one phase on the larger acceleration
    if (TestPart())
    {
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        const long n = TestShare(600.0, total_w);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
            const double sgn = TestSign();
            const double v0 = TestLogUniform(0.01, 1.0) * p.MaxVelocity, v1 = TestLogUniform(0.01, 1.0) * p.MaxVelocity;
            const double t_hi = PhaseTime(v0, p.MaxDeceleration, p.Jerk) + PhaseTime(v1, p.MaxAcceleration, p.Jerk);
            const double t_lo = PhaseTime(v0 + v1, fmax(p.MaxAcceleration, p.MaxDeceleration), p.Jerk);
            double forced = 0.0;
            const MotionState s0 = { 0.0, sgn * v0, 0.0, 0.0 };
            const Run r = RunVelocity(&p, s0, -sgn * v1, -1.0, 0.0, DT_FIXED, dt, dt, &forced);
            MotionConstraints pw = p;
            TestVelocityWindowFor(&pw, dt);
            Judge(&rate, &rules, &total, "crossing zero", &p, &r, forced, pw.InVelocityWindow,
                  (t_hi * (1.0 + SLOW_TOL)) + (SLOW_SCANS * dt), t_lo - (SLOW_SCANS * dt), 1);
        }
        TestRateReport("crossing zero, 1 ms:", "changes", "landed exactly, never past, between one phase and two", "mm/s or of the time", &rate, 1);
        TestRuleRatesReport("crossing zero, 1 ms:", "changes", &rules, &total);
        TEST_INFO("crossing zero, 1 ms: %ld scans crossed zero velocity (known: the acceleration limit switches there)", total.zero_crossings);
    }

    // a random start, acceleration on; and a new command at a random moment of the first change
    for (int k = 0; k < 2; k++)
    {
        if (!TestPart()) continue;
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        const long n = TestShare(800.0, total_w);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            TestRandomParameters(&p, 0.05, 3.0, 0.03, 2.0);
            MotionState s0 = { 0.0, 0.0, 0.0, 0.0 };
            for (;;)        // a state the parameters allow: its acceleration does not carry it past MaxVelocity
            {
                s0.Velocity = ((2.0 * TestUniform()) - 1.0) * p.MaxVelocity;
                s0.Acceleration = ((2.0 * TestUniform()) - 1.0) * fmin(p.MaxAcceleration, p.MaxDeceleration);
                if (TestSettlingVelocity(s0, p.Jerk) <= p.MaxVelocity) break;
            }
            if (k == 1) s0 = (MotionState){ 0.0, 0.0, 0.0, 0.0 };
            const double cmd1 = ((2.0 * TestUniform()) - 1.0) * p.MaxVelocity;
            const double cmd2 = ((2.0 * TestUniform()) - 1.0) * p.MaxVelocity;
            const double t_change = PhaseTime(fabs(cmd1) + 1e-9, fmin(p.MaxAcceleration, p.MaxDeceleration), p.Jerk);
            double forced = 0.0;
            const Run r = RunVelocity(&p, s0, cmd1, (k == 1) ? (TestUniform() * t_change) : -1.0, cmd2, DT_FIXED, dt, dt, &forced);
            MotionConstraints pw = p;
            TestVelocityWindowFor(&pw, dt);
            Judge(&rate, &rules, &total, (k == 0) ? "any start" : "new command", &p, &r, forced, pw.InVelocityWindow, 0.0, 0.0, 0);
        }
        const char *name = (k == 0) ? "any start, acceleration on, 1 ms:" : "new command mid-change, 1 ms:";
        TestRateReport(name, "changes", "landed exactly, past only as far as forced", "mm/s", &rate, 1);
        TestRuleRatesReport(name, "changes", &rules, &total);
    }

    // jitter: every scan its own period
    for (int k = 0; k < 2; k++)
    {
        if (!TestPart()) continue;
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        const double dt_max = (k == 0) ? 1.5e-3 : 3e-3;
        const long n = TestShare(400.0, total_w);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints p;
            TestRandomParameters(&p, 0.1, 2.0, 0.1, 1.0);
            const MotionState s0 = { 0.0, ((2.0 * TestUniform()) - 1.0) * p.MaxVelocity, 0.0, 0.0 };
            const double cmd = ((2.0 * TestUniform()) - 1.0) * p.MaxVelocity;
            double forced = 0.0;
            const Run r = RunVelocity(&p, s0, cmd, -1.0, 0.0, (k == 0) ? DT_JITTER_MILD : DT_JITTER_HARSH, dt, dt_max, &forced);
            MotionConstraints pw = p;
            TestVelocityWindowFor(&pw, dt_max);
            Judge(&rate, &rules, &total, (k == 0) ? "jitter mild" : "jitter harsh", &p, &r, forced, pw.InVelocityWindow, 0.0, 0.0, 0);
        }
        const char *name = (k == 0) ? "jitter 0.5 .. 1.5 ms:" : "jitter 0.1 .. 3 ms:";
        TestRateReport(name, "changes", "landed exactly, past only as far as forced", "mm/s", &rate, 1);
        TestRuleRatesReport(name, "changes", &rules, &total);
    }

    return TestDone();
}
