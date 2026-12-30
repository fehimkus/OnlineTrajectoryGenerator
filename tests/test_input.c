// broken input: a command, scan period, software limit or state that is NaN, infinite or out of range.
// the core may answer it any safe way - move nothing, or brake to a stop - so the test checks the
// outcome, not the mechanism, for two seconds of scans fed back into each other:
//   every output finite (a field that came in finite does not leave NaN)
//   the speed never grows: |v| stays within the larger of |v0| and the settling velocity it came in with
//   the axis never travels further than the brake distance it came in with; past it by no more than
//   the granularity band of that stop (TestGranularity: J dt^2 T / 4, a discrete brake) is the scan's, info
// the bad value is handed in on every scan, from several entry states (standing, cruising,
// speeding up, braking, both directions) and the axes: two fixed (symmetric, and accelerate hard /
// brake soft), then random ones until the test has run its cases (each axis its own stream of the
// run seed, the same axis in every section). targets, limits and waits scale
// with the axis's MaxVelocity, so the two fixed axes run exactly what they always did
#include "test_util.h"

enum { BAD_COMMAND, BAD_PERIOD, BAD_LIMIT };

typedef struct
{
    const char *name;
    int group;
    MotionCommandKind type;
    double target, dt, neg, pos;
} BadCase;

typedef struct
{
    int runs, unsafe, shown;
    double worst_speed, worst_travel;       // as a multiple of what was allowed
    int not_finite;
    int granular;           // runs past the brake distance, but inside the granularity band
    double run_worst;       // this run: how far past what was allowed, relative
    TestRate rate;
} Result;

static void Judge(Result *res, const MotionState *s0, const TrajectoryStep *step,
                  double v_allowed, double travel_allowed, int *bad, int pos_known, int vel_known)
{
    const MotionState *s = &step->State;
    const int finite = (!pos_known || isfinite(s->Position)) && (!vel_known || (isfinite(s->Velocity) && isfinite(s->Acceleration)))
                       && isfinite(step->Jerk);
    if (!finite)
    {
        if (!*bad) res->not_finite++;
        *bad = 1;
        return;
    }
    if (vel_known)
    {
        const double sp = fabs(s->Velocity) / v_allowed;
        if (sp > res->worst_speed) res->worst_speed = sp;
        res->run_worst = fmax(res->run_worst, sp - 1.0);
        if (fabs(s->Velocity) > ((v_allowed * (1.0 + 1e-9)) + 1e-12)) *bad = 1;
    }
    if (pos_known && vel_known)
    {
        const double tr = fabs(s->Position - s0->Position) / fmax(travel_allowed, 1e-300);
        if (tr > res->worst_travel) res->worst_travel = tr;
        res->run_worst = fmax(res->run_worst, tr - 1.0);
        if (fabs(s->Position - s0->Position) > ((travel_allowed * (1.0 + 1e-9)) + 1e-9)) *bad = 1;
    }
}

static const double AXES[2][4] = { { 100.0, 1000.0, 1000.0, 10000.0 }, { 100.0, 5000.0, 200.0, 50000.0 } };

// axis ax: the two fixed ones with the default windows, then random ones (each its own stream of the
// run seed, so every section sees the same axis under the same index) with windows wider than one
// scan of full jerk
static MotionConstraints Axis(long ax)
{
    MotionConstraints p;
    if (ax < 2)
    {
        MotionConstraintsInit(&p);
        p.MaxVelocity = AXES[ax][0]; p.MaxAcceleration = AXES[ax][1]; p.MaxDeceleration = AXES[ax][2]; p.Jerk = AXES[ax][3];
        return p;
    }
    test_rng_state = TestMix(test_run_seed ^ test_name_hash ^ TestMix(900 + (uint64_t)ax)) | 1ull;
    TestRandomParameters(&p, 0.05, 2.0, 0.03, 1.0);
    TestWindowFor(&p, 1e-3);
    TestVelocityWindowFor(&p, 1e-3);
    return p;
}

// scans to watch a brake to a stop: 3 s, or longer for an axis that brakes slower
static long BrakeScans(const MotionConstraints *p, double dt)
{
    return (long)fmax(3000.0, (3.0 * ((p->MaxVelocity / p->MaxDeceleration) + (2.0 * fmax(p->MaxAcceleration, p->MaxDeceleration) / p->Jerk))) / dt);
}

// an entry acceleration the parameters allow: braking from 0.7 x MaxVelocity it does not turn the
// axis past zero (a^2 < 2*jerk*v), speeding up from 0.3 x it does not carry it past MaxVelocity. on a
// slow jerk 0.8 x the acceleration parameter does both, and then no brake keeps the travel inside the
// entry brake distance: physics, not the core (the two fixed axes are far from it, unchanged)
static double EntryAcceleration(const MotionConstraints *p)
{
    return fmin(0.8 * fmin(p->MaxAcceleration, p->MaxDeceleration), 0.9 * sqrt(1.4 * p->Jerk * p->MaxVelocity));
}

// a plain rest-to-rest move, 20 s: the warnings it reported on any scan, its errors, how far past the target it went
static void PlainMove(TestRules *rules, MotionConstraints q, double target, double dt, unsigned int *seen, int *errors, double *past)
{
    if (dt < 1e-3)      // a finer scan: windows that fit it, as a random axis gets them for 1 ms
    {
        TestWindowFor(&q, dt);
        TestVelocityWindowFor(&q, dt);
    }
    const MotionCommand cmd = { MOTION_COMMAND_POSITION, target };
    const double sg = (target < 0.0) ? -1.0 : 1.0;
    MotionState st = { 0.0, 0.0, 0.0, 0.0, { 0 } };
    *seen = 0u;
    *errors = 0;
    *past = 0.0;
    for (long n = 0; n < (long)(20.0 / dt); n++)
    {
        const TrajectoryStep step = TestStep(rules, &st, &q, &cmd, dt);
        *seen |= step.Warnings;
        *errors += step.Error;
        *past = fmax(*past, sg * (st.Position - cmd.Target));
    }
}

static void Show(Result *res, const char *name, const MotionState *s0, const MotionState *s)
{
    if (res->shown >= 2) return;
    res->shown++;
    TestNote("the check says: %s: came in at x %.6g v %.6g a %.6g, went to x %.6g v %.6g a %.6g", name, s0->Position, s0->Velocity, s0->Acceleration, s->Position, s->Velocity, s->Acceleration);
    printf("        [case %s] %s: came in at x %.4g v %.4g a %.4g, went to x %.4g v %.4g a %.4g\n",
           test_case_id, name, s0->Position, s0->Velocity, s0->Acceleration, s->Position, s->Velocity, s->Acceleration);
}

int main(int argc, char **argv)
{
    TestBegin("test_input", argc, argv);
    TestTitle("broken input: NaN, infinite or out-of-range command, scan period, software limit and state");

    const long n_ax = (long)fmax(2.0, (double)TestShare(1.0, 84.0 + 72.0 + 12.0 + 78.0 + 8.0));        // per axis 84 + 72 + 12 + 78 + 8 runs
    MotionState entries[7];
    int n_entries = 0;

    const BadCase CASES[] =
    {
        { "position target NaN",     BAD_COMMAND, MOTION_COMMAND_POSITION, NAN, 1e-3, 0.0, 0.0 },
        { "position target +inf",    BAD_COMMAND, MOTION_COMMAND_POSITION, INFINITY, 1e-3, 0.0, 0.0 },
        { "position target -inf",    BAD_COMMAND, MOTION_COMMAND_POSITION, -INFINITY, 1e-3, 0.0, 0.0 },
        { "velocity target NaN",     BAD_COMMAND, MOTION_COMMAND_VELOCITY, NAN, 1e-3, 0.0, 0.0 },
        { "velocity target +inf",    BAD_COMMAND, MOTION_COMMAND_VELOCITY, INFINITY, 1e-3, 0.0, 0.0 },
        { "velocity target -inf",    BAD_COMMAND, MOTION_COMMAND_VELOCITY, -INFINITY, 1e-3, 0.0, 0.0 },
        { "command type 7, target 250", BAD_COMMAND, (MotionCommandKind)7, 250.0, 1e-3, 0.0, 0.0 },
        { "command type -1, target 50", BAD_COMMAND, (MotionCommandKind)-1, 50.0, 1e-3, 0.0, 0.0 },
        { "scan period NaN",         BAD_PERIOD, MOTION_COMMAND_POSITION, 50.0, NAN, 0.0, 0.0 },
        { "scan period +inf",        BAD_PERIOD, MOTION_COMMAND_POSITION, 50.0, INFINITY, 0.0, 0.0 },
        { "positive limit NaN",      BAD_LIMIT, MOTION_COMMAND_POSITION, 50.0, 1e-3, -1000.0, NAN },
        { "negative limit NaN",      BAD_LIMIT, MOTION_COMMAND_POSITION, -50.0, 1e-3, NAN, 1000.0 },
    };
    const int n_cases = (int)(sizeof(CASES) / sizeof(CASES[0]));

    // a bad value handed in on every scan, two seconds
    for (int k = 0; k < n_cases; k++)
    {
        if (!TestPart()) continue;
        const BadCase *bc = &CASES[k];
        Result res = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        for (long ax = 0; ax < n_ax; ax++)
        {
            if (!TestCase(0, ax)) continue;
            MotionConstraints p = Axis(ax);
            p.NegativeLimit = bc->neg;
            p.PositiveLimit = bc->pos;

            const double a_on = EntryAcceleration(&p);
            n_entries = 0;
            entries[n_entries++] = (MotionState){ 10.0, 0.0, 0.0, 0.0 };                     // standing
            for (int sg = -1; sg <= 1; sg += 2)
            {
                entries[n_entries++] = (MotionState){ 10.0, sg * 0.6 * p.MaxVelocity, 0.0, 0.0 };       // cruising
                entries[n_entries++] = (MotionState){ 10.0, sg * 0.3 * p.MaxVelocity, sg * a_on, 0.0 };  // speeding up
                entries[n_entries++] = (MotionState){ 10.0, sg * 0.7 * p.MaxVelocity, -sg * a_on, 0.0 }; // braking
            }

            for (int e = 0; e < n_entries; e++)
            {
                const MotionState s0 = entries[e];
                const double v_allowed = fmax(fabs(s0.Velocity), TestSettlingVelocity(s0, p.Jerk));
                const double travel_allowed = BrakeDistance(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk);
                const double band = (isfinite(bc->dt) && (bc->dt > 0.0)) ? TestGranularity(p.Jerk, bc->dt, TestStopTime(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk)) : 0.0;
                const MotionCommand cmd = { bc->type, bc->target };
                MotionState st = s0;
                int bad = 0;
                double travel = 0.0;
                TestRules r = { 0 };
                TestNewMove(&r);
                for (int n = 0; (n < 2000) && !bad; n++)
                {
                    const TrajectoryStep step = TestStep(&r, &st, &p, &cmd, bc->dt);
                    Judge(&res, &s0, &step, v_allowed, travel_allowed + band, &bad, 1, 1);
                    if (isfinite(st.Position)) travel = fmax(travel, fabs(st.Position - s0.Position));
                }
                TestRulesJudge(&rules, &r);
                TestRulesAdd(&total, &r);
                if (!bad && (travel > ((travel_allowed * (1.0 + 1e-9)) + 1e-9))) res.granular++;
                res.runs++;
                TestRateRun(&res.rate, !bad, bad ? fmax(res.run_worst, 0.0) : 0.0);
                res.run_worst = 0.0;
                if (bad)
                {
                    res.unsafe++;
                    Show(&res, bc->name, &s0, &st);
                }
            }
        }
        char what[96];
        snprintf(what, sizeof what, "safe (not finite %d; speed up to %.3g x, travel up to %.3g x allowed)", res.not_finite, res.worst_speed, res.worst_travel);
        TestRateReport(bc->name, "runs", what, "x allowed", &res.rate, 1);
        char line[64];
        snprintf(line, sizeof line, "%s:", bc->name);
        TestRuleRatesReport(line, "runs", &rules, &total);
        TEST_INFO("%-40s past the brake distance inside the granularity band in %d runs", bc->name, res.granular);
    }

    // a broken state: one field NaN or infinite, the command and everything else valid, one scan. a
    // broken JerkApplicable is a broken input like any other: reported, and the scan is the stop (a
    // velocity command of 0) on the previous JerkApplicable - a raised one carried, or none known (0).
    // the fields that came in finite must leave finite, and what can still be judged is judged
    if (TestPart())
    {
        static const char *FIELD[4] = { "position", "velocity", "acceleration", "jerk applicable" };
        const double BAD[3] = { NAN, INFINITY, -INFINITY };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        for (int f = 0; f < 4; f++)
        {
            Result res = { 0 };
            char name[48];
            snprintf(name, sizeof name, "state %s NaN / inf", FIELD[f]);
            for (long ax = 0; ax < n_ax; ax++)
            for (int b = 0; b < 3; b++)
            for (int c = 0; c < 2; c++)
            {
                if (!TestCase(f, (((ax * 3) + b) * 2) + c)) continue;
                const MotionConstraints p = Axis(ax);
                const double a_on = EntryAcceleration(&p);
                const MotionState good[3] = { { 10.0, 0.0, 0.0, 0.0 }, { 10.0, 0.6 * p.MaxVelocity, 0.0, 0.0 }, { 10.0, 0.3 * p.MaxVelocity, a_on, 0.0 } };
                const MotionCommand cmd = { c ? MOTION_COMMAND_VELOCITY : MOTION_COMMAND_POSITION, 50.0 };
                for (int e = 0; e < 3; e++)
                {
                    MotionState s0 = good[e];
                    if (f < 3)      // frozen: the JerkApplicable it carries and the last valid one told apart, so carrying the wrong one on shows
                    {
                        s0.JerkApplicable = (e == 1) ? (1.5 * p.Jerk) : 0.0;
                        s0.LastValidJerkApplicable = 2.0 * p.Jerk;
                    }
                    double *slot[4] = { &s0.Position, &s0.Velocity, &s0.Acceleration, &s0.JerkApplicable };
                    *slot[f] = BAD[b];
                    if (f == 3)     // the stop on the previous JerkApplicable, reported
                    {
                        s0.LastValidJerkApplicable = (b == 0) ? 0.0 : (2.0 * p.Jerk);
                        MotionState s_ref = s0;
                        s_ref.JerkApplicable = s0.LastValidJerkApplicable;
                        const MotionCommand stop = { MOTION_COMMAND_VELOCITY, 0.0 };
                        TestRules r = { 0 };
                        TestNewMove(&r);
                        MotionState s_in = s0;
                        const TrajectoryStep got = TestStep(&r, &s_in, &p, &cmd, 1e-3);
                        const TrajectoryStep ref = GenerateTrajectory(&s_ref, &p, &stop, 1e-3);
                        TestRulesJudge(&rules, &r);
                        TestRulesAdd(&total, &r);
                        res.runs++;
                        const int same = (got.State.Position == ref.State.Position) && (got.State.Velocity == ref.State.Velocity)
                                         && (got.State.Acceleration == ref.State.Acceleration) && (got.State.JerkApplicable == ref.State.JerkApplicable)
                                         && got.Error && (got.ErrorId == MOTION_ERROR_JERK_APPLICABLE)
                                         && (got.State.LastValidJerkApplicable == got.State.JerkApplicable);
                        TestRateRun(&res.rate, same, same ? 0.0 : fabs(got.State.Position - ref.State.Position));
                        if (!same)
                        {
                            res.unsafe++;
                            Show(&res, name, &s0, &got.State);
                        }
                        continue;
                    }
                    const int pos_known = isfinite(s0.Position);
                    const int vel_known = isfinite(s0.Velocity) && isfinite(s0.Acceleration);
                    const double v_allowed = vel_known ? fmax(fabs(s0.Velocity), TestSettlingVelocity(s0, p.Jerk)) : 0.0;
                    const double travel_allowed = vel_known ? BrakeDistance(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk) : 0.0;
                    TestRules r = { 0 };
                    TestNewMove(&r);
                    MotionState s_in = s0;
                    const TrajectoryStep step = TestStep(&r, &s_in, &p, &cmd, 1e-3);
                    TestRulesJudge(&rules, &r);
                    TestRulesAdd(&total, &r);
                    int bad = 0;
                    Judge(&res, &s0, &step, v_allowed, travel_allowed, &bad, pos_known, vel_known);
                    res.runs++;
                    TestRateRun(&res.rate, !bad, bad ? fmax(res.run_worst, 0.0) : 0.0);
                    res.run_worst = 0.0;
                    if (bad)
                    {
                        res.unsafe++;
                        Show(&res, name, &s0, &step.State);
                    }
                }
            }
            char what[64];
            snprintf(what, sizeof what, "safe (a finite field left NaN in %d)", res.not_finite);
            TestRateReport(name, "runs", what, (f == 3) ? "mm off the reference" : "x allowed", &res.rate, 1);
        }
        TestRuleRatesReport("broken state:", "runs", &rules, &total);
    }

    // feed hold: MaxVelocity handed in as 0 mid-move, override 0 %. no error: the axis brakes on the
    // jerk and acceleration parameters, its settling velocity never grows, it travels no further than
    // its brake distance (granularity band aside) and stands. it used to be rejected: the position
    // froze in one scan with the velocity still on
    if (TestPart())
    {
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        int granular = 0;
        const double dt = 1e-3;
        for (long ax = 0; ax < n_ax; ax++)
        {
            const MotionConstraints p = Axis(ax);
            const double a_on = EntryAcceleration(&p);
            const long n_hold = BrakeScans(&p, dt);
            MotionConstraints hold = p;
            hold.MaxVelocity = 0.0;     // the rules judge a hold on InVelocityWindow: a settling velocity above the core's own resolution and growing fails
            for (int sg = -1; sg <= 1; sg += 2)
            for (int e = 0; e < 3; e++)
            for (int c = 0; c < 2; c++)
            {
                if (!TestCase(0, (((ax * 2) + ((sg + 1) / 2)) * 3 + e) * 2 + c)) continue;
                const MotionState entry[3] = { { 10.0, sg * 0.6 * p.MaxVelocity, 0.0, 0.0, { 0 } },
                                               { 10.0, sg * 0.3 * p.MaxVelocity, sg * a_on, 0.0, { 0 } },
                                               { 10.0, sg * 0.7 * p.MaxVelocity, -sg * a_on, 0.0, { 0 } } };
                const MotionState s0 = entry[e];
                const MotionCommand cmd = c ? (MotionCommand){ MOTION_COMMAND_VELOCITY, sg * p.MaxVelocity }
                                            : (MotionCommand){ MOTION_COMMAND_POSITION, 10.0 + (sg * 1e4) };
                const double brake = BrakeDistance(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk);
                const double band = TestGranularity(p.Jerk, dt, TestStopTime(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk));
                TestRules r = { 0 };
                TestNewMove(&r);
                MotionState st = s0;
                int error = 0;
                double travel = 0.0;
                for (long n = 0; n < n_hold; n++)
                {
                    const TrajectoryStep step = TestStep(&r, &st, &hold, &cmd, dt);
                    error |= step.Error;
                    travel = fmax(travel, fabs(st.Position - s0.Position));
                }
                const int rules_ok = TestRulesJudge(&rules, &r);
                TestRulesAdd(&total, &r);
                const int stood = (st.Velocity == 0.0) && (st.Acceleration == 0.0);
                const double excess = travel - brake;
                const int passed = rules_ok && !error && stood && (excess <= (band + 1e-9));
                if (passed && (excess > ((brake * 1e-9) + 1e-9))) granular++;
                TestRateRun(&rate, passed, fmax(excess, 0.0));
                if (!passed)
                    TestDetail(&rate, "axis %ld entry v %.4g a %.4g %s: error %d, ended v %.4g a %.4g, travel %.6g of %.6g", ax, s0.Velocity, s0.Acceleration, c ? "velocity" : "position", error, st.Velocity, st.Acceleration, travel, brake);
            }
        }
        TestRateReport("feed hold (MaxVelocity 0)", "runs", "no error, braked within its brake distance, standing", "mm", &rate, 1);
        TestRuleRatesReport("feed hold:", "runs", &rules, &total);
        TEST_INFO("%-40s past the brake distance inside the granularity band in %d runs", "feed hold (MaxVelocity 0)", granular);
    }

    // a broken limit set handed in mid-move and on every scan after: the axis brakes to a stop on the
    // last set that was valid as a whole (State.LastValidLimits), reports the field in ErrorId and
    // carries that set on unchanged. judged on the previous set: the rules, no further than its brake
    // distance (granularity band aside), standing at the end
    if (TestPart())
    {
        typedef struct { const char *name; int field; double value; MotionErrorId id; } Broken;
        const Broken BROKEN[] =
        {
            { "MaxVelocity -1", 0, -1.0, MOTION_ERROR_MAX_VELOCITY }, { "MaxVelocity NaN", 0, NAN, MOTION_ERROR_MAX_VELOCITY },
            { "MaxVelocity inf", 0, INFINITY, MOTION_ERROR_MAX_VELOCITY },
            { "MaxAcceleration 0", 1, 0.0, MOTION_ERROR_MAX_ACCELERATION }, { "MaxAcceleration NaN", 1, NAN, MOTION_ERROR_MAX_ACCELERATION },
            { "MaxDeceleration -1", 2, -1.0, MOTION_ERROR_MAX_DECELERATION }, { "MaxDeceleration inf", 2, INFINITY, MOTION_ERROR_MAX_DECELERATION },
            { "Jerk 0", 3, 0.0, MOTION_ERROR_JERK }, { "Jerk NaN", 3, NAN, MOTION_ERROR_JERK },
            { "NegativeLimit NaN", 4, NAN, MOTION_ERROR_SOFTWARE_LIMIT }, { "PositiveLimit inf", 5, INFINITY, MOTION_ERROR_SOFTWARE_LIMIT },
            { "InPositionWindow 0", 6, 0.0, MOTION_ERROR_WINDOW }, { "InVelocityWindow NaN", 7, NAN, MOTION_ERROR_WINDOW },
        };
        const int n_broken = (int)(sizeof(BROKEN) / sizeof(BROKEN[0]));
        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        int granular = 0;
        const double dt = 1e-3;
        for (int b = 0; b < n_broken; b++)
        for (long ax = 0; ax < n_ax; ax++)
        for (int moment = 0; moment < 3; moment++)      // speeding up, cruising, braking for the target
        for (int c = 0; c < 2; c++)
        {
            if (!TestCase(b, (((ax * 3) + moment) * 2) + c)) continue;
            MotionConstraints p = Axis(ax);
            p.NegativeLimit = -20.0 * p.MaxVelocity;
            p.PositiveLimit = 20.0 * p.MaxVelocity;
            const MotionCommand cmd = c ? (MotionCommand){ MOTION_COMMAND_VELOCITY, p.MaxVelocity }
                                        : (MotionCommand){ MOTION_COMMAND_POSITION, 5.0 * p.MaxVelocity };
            MotionState st = { 0.0, 0.0, 0.0, 0.0, { 0 } };
            TestRules before = { 0 };       // the valid move up to the moment: checked, not judged; it is in the journal
            TestNewMove(&before);
            for (int n = 0; n < 20000; n++)
            {
                const int there = (moment == 0) ? (n == 30) : (moment == 1) ? (n == 2000)
                                  : ((st.Acceleration < 0.0) && (st.Velocity > (0.5 * p.MaxVelocity)));
                if (there) break;
                TestStep(&before, &st, &p, &cmd, dt);
            }
            MotionConstraints bad = p;
            double *slot[8] = { &bad.MaxVelocity, &bad.MaxAcceleration, &bad.MaxDeceleration, &bad.Jerk,
                                &bad.NegativeLimit, &bad.PositiveLimit, &bad.InPositionWindow, &bad.InVelocityWindow };
            *slot[BROKEN[b].field] = BROKEN[b].value;

            const MotionState s0 = st;
            const double brake = BrakeDistance(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk);
            const double band = TestGranularity(p.Jerk, dt, TestStopTime(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk));
            TestRules r = { 0 };
            TestNewMove(&r);
            int reported = 1, kept = 1;
            double travel = 0.0;
            const long n_hold = BrakeScans(&p, dt);
            for (long n = 0; n < n_hold; n++)
            {
                const TrajectoryStep step = TestStep(&r, &st, &bad, &cmd, dt);
                reported &= (step.Error == 1) && (step.ErrorId == BROKEN[b].id);
                const MotionConstraints *lv = &step.State.LastValidLimits;
                kept &= (lv->MaxVelocity == p.MaxVelocity) && (lv->MaxAcceleration == p.MaxAcceleration)
                        && (lv->MaxDeceleration == p.MaxDeceleration) && (lv->Jerk == p.Jerk)
                        && (lv->NegativeLimit == p.NegativeLimit) && (lv->PositiveLimit == p.PositiveLimit)
                        && (lv->InPositionWindow == p.InPositionWindow) && (lv->InVelocityWindow == p.InVelocityWindow);
                travel = fmax(travel, fabs(st.Position - s0.Position));
            }
            const int rules_ok = TestRulesJudge(&rules, &r);
            TestRulesAdd(&total, &r);
            const int stood = (st.Velocity == 0.0) && (st.Acceleration == 0.0);
            const double excess = travel - brake;
            const int passed = rules_ok && reported && kept && stood && (excess <= (band + 1e-9));
            if (passed && (excess > ((brake * 1e-9) + 1e-9))) granular++;
            TestRateRun(&rate, passed, fmax(excess, 0.0));
            if (!passed)
                TestDetail(&rate, "%s, axis %ld, moment %d, %s: reported %d kept %d, ended v %.4g a %.4g, travel %.6g of %.6g", BROKEN[b].name, ax, moment, c ? "velocity" : "position", reported, kept, st.Velocity, st.Acceleration, travel, brake);
        }
        TestRateReport("broken limits mid-move", "runs", "reported, stopped on the last valid set, set kept", "mm", &rate, 1);
        TestRuleRatesReport("broken limits mid-move:", "runs", &rules, &total);
        TEST_INFO("%-40s past the brake distance inside the granularity band in %d runs", "broken limits mid-move", granular);
    }

    // a broken motion parameter with no valid set known yet (a fresh state): nothing to brake on, so
    // frozen and said so. a broken software limit with none known: the motion parameters handed in
    // still brake it, software limits off
    if (TestPart())
    {
        MotionConstraints p;
        MotionConstraintsInit(&p);
        p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
        const MotionState s0 = { 10.0, 60.0, 0.0, 0.0, { 0 } };
        const MotionCommand cmd = { MOTION_COMMAND_POSITION, 500.0 };
        MotionConstraints bad = p;
        bad.Jerk = NAN;
        const TrajectoryStep f = GenerateTrajectory(&s0, &bad, &cmd, 1e-3);
        TEST_EXPECT(f.Error && (f.ErrorId == MOTION_ERROR_JERK) && (f.Warnings & MOTION_WARNING_FROZEN)
                    && (f.State.Position == s0.Position) && (f.State.Velocity == s0.Velocity),
                    "%-40s Error %d, ErrorId %d, frozen %d", "no valid set known: frozen", f.Error, (int)f.ErrorId, (f.Warnings & MOTION_WARNING_FROZEN) != 0);
        bad = p;
        bad.PositiveLimit = NAN;
        const TrajectoryStep g = GenerateTrajectory(&s0, &bad, &cmd, 1e-3);
        TEST_EXPECT(g.Error && (g.ErrorId == MOTION_ERROR_SOFTWARE_LIMIT) && !(g.Warnings & MOTION_WARNING_FROZEN)
                    && (g.State.Acceleration < 0.0),
                    "%-40s Error %d, ErrorId %d, acceleration %.4g", "no valid set, limit broken: brakes", g.Error, (int)g.ErrorId, g.State.Acceleration);
    }

    // the status a scan reports: one constructed case per warning, the bit has to be set on the first
    // scan. and the other way round: a plain rest-to-rest move that does not pass its target reports
    // nothing on any scan. one with a jerk ramp under 20 scans may pass it (granularity, see Open) and
    // then says so - counted as info
    if (TestPart())
    {
        MotionConstraints p;
        MotionConstraintsInit(&p);
        p.MaxVelocity = 100.0; p.MaxAcceleration = 1000.0; p.MaxDeceleration = 1000.0; p.Jerk = 10000.0;
        MotionConstraints lim = p;
        lim.NegativeLimit = -100.0;
        lim.PositiveLimit = 100.0;
        typedef struct { const char *name; MotionState s; const MotionConstraints *l; MotionCommand c; unsigned int bit; } StatusCase;
        const StatusCase CASES_ST[] =
        {
            { "target clamped", { 0.0, 0.0, 0.0, 0.0, { 0 } }, &lim, { MOTION_COMMAND_POSITION, 500.0 }, MOTION_WARNING_TARGET_CLAMPED },
            { "velocity clamped", { 0.0, 0.0, 0.0, 0.0, { 0 } }, &p, { MOTION_COMMAND_VELOCITY, 500.0 }, MOTION_WARNING_VELOCITY_CLAMPED },
            { "outside a limit", { 150.0, 0.0, 0.0, 0.0, { 0 } }, &lim, { MOTION_COMMAND_POSITION, 0.0 }, MOTION_WARNING_OUTSIDE_LIMIT },
            { "limit ahead", { 95.0, 100.0, 0.0, 0.0, { 0 } }, &lim, { MOTION_COMMAND_VELOCITY, 100.0 }, MOTION_WARNING_LIMIT_AHEAD },
            { "forced overshoot", { 0.0, 100.0, 0.0, 0.0, { 0 } }, &p, { MOTION_COMMAND_POSITION, 5.0 }, MOTION_WARNING_FORCED_OVERSHOOT },
            { "fallback", { 0.0, 100.0, 0.0, 0.0, { 0 } }, &p, { MOTION_COMMAND_POSITION, 5.0 }, MOTION_WARNING_FALLBACK },
            { "jerk raised", { 0.0, 90.0, 900.0, 1e5, { 0 } }, &p, { MOTION_COMMAND_POSITION, 1000.0 }, MOTION_WARNING_NOT_APPLIED },
            { "frozen", { NAN, 0.0, 0.0, 0.0, { 0 } }, &p, { MOTION_COMMAND_POSITION, 10.0 }, MOTION_WARNING_FROZEN },
            { "park step", { 0.0, 0.005, 0.0, 0.0, { 0 } }, &p, { MOTION_COMMAND_POSITION, 0.0 }, MOTION_WARNING_PARK_STEP },     // 0.005 mm/s at a = 0: a rest within two scans (up to J dt^2 = 0.01 there), over the window (0.001)
            { "at limit", { 100.0, 0.0, 0.0, 0.0, { 0 } }, &lim, { MOTION_COMMAND_VELOCITY, 50.0 }, MOTION_WARNING_AT_LIMIT },
        };
        for (int k = 0; k < (int)(sizeof(CASES_ST) / sizeof(CASES_ST[0])); k++)
        {
            const TrajectoryStep step = GenerateTrajectory(&CASES_ST[k].s, CASES_ST[k].l, &CASES_ST[k].c, 1e-3);
            TEST_EXPECT((step.Warnings & CASES_ST[k].bit) != 0u, "warning %-32s Warnings 0x%02x", CASES_ST[k].name, step.Warnings);
        }
        {
            // a command of 0 a hair outside a limit, standing: parked on the limit, told to stand and standing
            const MotionState s = { 100.00005, 0.0, 0.0, 0.0, { 0 } };
            const MotionCommand c = { MOTION_COMMAND_VELOCITY, 0.0 };
            const TrajectoryStep step = GenerateTrajectory(&s, &lim, &c, 1e-3);
            TEST_EXPECT(step.InVelocity && !step.InPosition && (step.State.Velocity == 0.0) && (step.State.Position == s.Position) && !(step.Warnings & MOTION_WARNING_AT_LIMIT),
                        "%-40s InVelocity %d InPosition %d, Warnings 0x%02x", "a command of 0 parked on its limit", step.InVelocity, step.InPosition, step.Warnings);
        }

        TestRate rate = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        int granular = 0, rescaled = 0, park_said = 0;
        const double TARGETS[4] = { 0.5, 3.0, 40.0, 700.0 };
        for (long ax = 0; ax < n_ax; ax++)
        for (int t = 0; t < 4; t++)
        for (int sg = -1; sg <= 1; sg += 2)
        {
            if (!TestCase(0, (((ax * 4) + t) * 2) + ((sg + 1) / 2))) continue;
            const MotionConstraints q = Axis(ax);
            TestRules r = { 0 };
            TestNewMove(&r);
            const MotionCommand cmd = { MOTION_COMMAND_POSITION, sg * TARGETS[t] * (q.MaxVelocity / 100.0) };
            unsigned int seen = 0u;
            int errors = 0;
            double past = 0.0;
            PlainMove(&r, q, cmd.Target, 1e-3, &seen, &errors, &past);
            TestRulesJudge(&rules, &r);
            TestRulesAdd(&total, &r);
            // a velocity window under what a park may zero (up to two scans of jerk, 2 J dt^2: the two fixed
            // axes, default windows): a park zeroes more than that window and says so. what it reports is the window, not the move
            if ((q.InVelocityWindow < (2.0 * q.Jerk * 1e-3 * 1e-3)) && ((seen & MOTION_WARNING_PARK_STEP) != 0u))
            {
                park_said++;
                seen &= ~MOTION_WARNING_PARK_STEP;
            }
            const double ramp_scans = TestRampScans(&q, 0.0, 1e-3);
            const int overshoot_said = (past > 0.0) && (ramp_scans < 20.0)
                                       && ((seen & ~(MOTION_WARNING_FALLBACK | MOTION_WARNING_FORCED_OVERSHOOT)) == 0u);
            int passed = ((seen == 0u) || overshoot_said) && (errors == 0);
            if (passed && (seen != 0u)) granular++;
            if (!passed && (errors == 0) && ((seen & ~(MOTION_WARNING_FALLBACK | MOTION_WARNING_FORCED_OVERSHOOT)) == 0u))
            {
                // scan scaling: FALLBACK / FORCED_OVERSHOOT that are gone at a tenth of the scan are granularity -
                // the scan where the jerk switches lands the hardest stop a few windows past the target, the park takes it back
                unsigned int seen_fine = 0u;
                int errors_fine = 0;
                double past_fine = 0.0;
                TestRules r_fine = { 0 };
                TestNewMove(&r_fine);
                PlainMove(&r_fine, q, cmd.Target, 1e-4, &seen_fine, &errors_fine, &past_fine);
                if ((seen_fine == 0u) && (errors_fine == 0))
                {
                    passed = 1;
                    rescaled++;
                }
            }
            TestRateRun(&rate, passed, (double)seen);
            if (!passed) TestDetail(&rate, "axis %ld target %g: Warnings seen 0x%02x, errors %d", ax, cmd.Target, seen, errors);
        }
        TestRateReport("plain moves report nothing", "moves", "no Error, no Warnings on any scan unless it overshot", "bits", &rate, 1);
        TestRuleRatesReport("plain moves:", "moves", &rules, &total);
        TEST_INFO("%-40s short ramp, passed the target and reported it in %d moves", "plain moves report nothing", granular);
        TEST_INFO("%-40s FALLBACK / FORCED_OVERSHOOT at 1 ms, gone at 0.1 ms (granularity) in %d moves", "plain moves report nothing", rescaled);
        TEST_INFO("%-40s PARK_STEP on a velocity window under two scans of jerk in %d moves", "plain moves report nothing", park_said);
    }

    // a feed hold with the axis outside a software limit, 0.05 x MaxVelocity (mm) or half a window past
    // it: it may not drive back, so it stops where it can and stands there - parked, not a bit of the
    // state changing, InVelocity (told to stand, standing), OUTSIDE_LIMIT still said while it is outside.
    // it used to never park: the jerk flipped sign every scan. released, it drives back to the limit
    if (TestPart())
    {
        TestRate held = { 0 }, freed = { 0 };
        TestRuleRates rules = { 0 };
        TestRules total = { 0 };
        const double dt = 1e-3;
        for (long ax = 0; ax < n_ax; ax++)
        {
            const MotionConstraints axis = Axis(ax);
            const double a_on = EntryAcceleration(&axis);
            const long n_hold = BrakeScans(&axis, dt);
            const double v_max = axis.MaxVelocity;
            MotionConstraints p = axis;
            p.NegativeLimit = -v_max;
            p.PositiveLimit = v_max;
            MotionConstraints hold = p;
            hold.MaxVelocity = 0.0;
            for (int sg = -1; sg <= 1; sg += 2)
            for (int far = 0; far < 2; far++)
            for (int e = 0; e < 5; e++)
            for (int c = 0; c < 2; c++)
            {
                if (!TestCase(0, (((((ax * 2) + ((sg + 1) / 2)) * 2 + far) * 5) + e) * 2 + c)) continue;
                const double out = far ? (0.05 * v_max) : (0.5 * p.InPositionWindow);
                const double entry[5][2] = { { 0.0, 0.0 }, { 0.6 * v_max, 0.0 }, { 0.3 * v_max, a_on }, { -0.7 * v_max, a_on }, { -0.3 * v_max, -a_on } };     // standing, outwards, outwards speeding up, inwards braking, inwards speeding up
                const MotionState s0 = { sg * (v_max + out), sg * entry[e][0], sg * entry[e][1], 0.0, { 0 } };
                const MotionCommand cmd = c ? (MotionCommand){ MOTION_COMMAND_VELOCITY, sg * v_max }
                                            : (MotionCommand){ MOTION_COMMAND_POSITION, sg * 10.0 * v_max };
                const double brake = BrakeDistance(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk);
                const double band = TestGranularity(p.Jerk, dt, TestStopTime(s0.Velocity, s0.Acceleration, p.MaxDeceleration, p.Jerk));
                TestRules r = { 0 };
                TestNewMove(&r);
                MotionState st = s0;
                int error = 0, moved = 0, unsaid = 0;
                double travel = 0.0;
                for (long n = 0; n < n_hold; n++)
                {
                    const TrajectoryStep step = TestStep(&r, &st, &hold, &cmd, dt);
                    error |= step.Error;
                    travel = fmax(travel, fabs(st.Position - s0.Position));
                }
                const MotionState stood = st;
                for (int n = 0; n < 1000; n++)
                {
                    const TrajectoryStep step = TestStep(&r, &st, &hold, &cmd, dt);
                    const int outside = ((fabs(st.Position) - v_max) > p.InPositionWindow);
                    moved += (step.Jerk != 0.0) || (st.Position != stood.Position) || (st.Velocity != 0.0) || (st.Acceleration != 0.0);
                    unsaid += !step.InVelocity || step.InPosition || (((step.Warnings & MOTION_WARNING_OUTSIDE_LIMIT) != 0u) != outside);
                }
                const double excess = travel - brake;
                const int held_ok = !error && (moved == 0) && (unsaid == 0) && (excess <= (band + 1e-9));
                TestRateRun(&held, held_ok, (double)moved);
                if (!held_ok)
                    TestDetail(&held, "axis %ld %g mm outside, v %.4g a %.4g %s: error %d, moved in %d of 1000 scans, flags wrong in %d, travel %.6g of %.6g", ax, out, s0.Velocity, s0.Acceleration, c ? "velocity" : "position", error, moved, unsaid, travel, brake);

                // released: back to the limit it is past, or on to it from inside, and parked there
                const double way = fabs(fabs(st.Position) - v_max);
                const double slow = fmin(p.MaxAcceleration, p.MaxDeceleration), hard = fmax(p.MaxAcceleration, p.MaxDeceleration);
                const long n_free = 1000 + (long)((3.0 * ((way / v_max) + (2.0 * ((v_max / slow) + (hard / p.Jerk))))) / dt);
                int parked = 0;
                for (long n = 0; (n < n_free) && !parked; n++)
                {
                    const TrajectoryStep step = TestStep(&r, &st, &p, &cmd, dt);
                    parked = (step.Jerk == 0.0) && (st.Velocity == 0.0) && (st.Acceleration == 0.0) && !step.InPosition
                             && (fabs(st.Position - (sg * v_max)) < p.InPositionWindow);
                }
                TestRulesJudge(&rules, &r);
                TestRulesAdd(&total, &r);
                TestRateRun(&freed, parked, fabs(st.Position - (sg * v_max)));
                if (!parked)
                    TestDetail(&freed, "axis %ld released at %.9g, limit %.9g: x %.9g v %.4g a %.4g after %ld scans", ax, stood.Position, sg * v_max, st.Position, st.Velocity, st.Acceleration, n_free);
            }
        }
        TestRateReport("feed hold outside a limit", "runs", "stopped where it could, parked there, OUTSIDE_LIMIT said", "scans moved", &held, 1);
        TestRateReport("feed hold outside a limit, released", "runs", "parked on the limit", "mm", &freed, 1);
        TestRuleRatesReport("feed hold outside a limit:", "runs", &rules, &total);
    }

    return TestDone();
}
