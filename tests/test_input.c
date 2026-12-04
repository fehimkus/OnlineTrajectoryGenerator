// broken input: a command, scan period, software limit or state that is NaN, infinite or out of range.
// the core may answer it any safe way - move nothing, or brake to a stop - so the test checks the
// outcome, not the mechanism, for two seconds of scans fed back into each other:
//   every output finite (a field that came in finite does not leave NaN)
//   the speed never grows: |v| stays within the larger of |v0| and the settling velocity it came in with
//   the axis never travels further than the brake distance it came in with
// the bad value is handed in on every scan, from several entry states (standing, cruising,
// speeding up, braking, both directions) and two axes (symmetric, and accelerate hard / brake soft)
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

static void Show(Result *res, const char *name, const MotionState *s0, const MotionState *s)
{
    if (res->shown >= 2) return;
    res->shown++;
    printf("        %s: came in at x %.4g v %.4g a %.4g, went to x %.4g v %.4g a %.4g\n",
           name, s0->Position, s0->Velocity, s0->Acceleration, s->Position, s->Velocity, s->Acceleration);
}

int main(void)
{
    TestBegin("test_input");
    printf("broken input: NaN, infinite or out-of-range command, scan period, software limit and state\n");

    const double AXES[2][4] = { { 100.0, 1000.0, 1000.0, 10000.0 }, { 100.0, 5000.0, 200.0, 50000.0 } };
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
        const BadCase *bc = &CASES[k];
        Result res = { 0 };
        for (int ax = 0; ax < 2; ax++)
        {
            MotionLimits p;
            MotionLimitsInit(&p);
            p.MaxVelocity = AXES[ax][0]; p.MaxAcceleration = AXES[ax][1]; p.MaxDeceleration = AXES[ax][2]; p.Jerk = AXES[ax][3];
            p.NegativeLimit = bc->neg;
            p.PositiveLimit = bc->pos;

            const double a_on = 0.8 * fmin(p.MaxAcceleration, p.MaxDeceleration);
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
                const MotionCommand cmd = { bc->type, bc->target };
                MotionState st = s0;
                int bad = 0;
                for (int n = 0; (n < 2000) && !bad; n++)
                {
                    const TrajectoryStep step = GenerateTrajectory(&st, &p, &cmd, bc->dt);
                    Judge(&res, &s0, &step, v_allowed, travel_allowed, &bad, 1, 1);
                    st = step.State;
                }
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
    }

    // a broken state: one field NaN or infinite, the command and everything else valid, one scan. a
    // broken JerkApplicable must fall back to the parameter, not raise the jerk.
    // the fields that came in finite must leave finite, and what can still be judged is judged
    {
        static const char *FIELD[4] = { "position", "velocity", "acceleration", "jerk applicable" };
        const double BAD[3] = { NAN, INFINITY, -INFINITY };
        for (int f = 0; f < 4; f++)
        {
            Result res = { 0 };
            char name[48];
            snprintf(name, sizeof name, "state %s NaN / inf", FIELD[f]);
            for (int ax = 0; ax < 2; ax++)
            for (int b = 0; b < 3; b++)
            for (int c = 0; c < 2; c++)
            {
                MotionLimits p;
                MotionLimitsInit(&p);
                p.MaxVelocity = AXES[ax][0]; p.MaxAcceleration = AXES[ax][1]; p.MaxDeceleration = AXES[ax][2]; p.Jerk = AXES[ax][3];
                const double a_on = 0.8 * fmin(p.MaxAcceleration, p.MaxDeceleration);
                const MotionState good[3] = { { 10.0, 0.0, 0.0, 0.0 }, { 10.0, 0.6 * p.MaxVelocity, 0.0, 0.0 }, { 10.0, 0.3 * p.MaxVelocity, a_on, 0.0 } };
                const MotionCommand cmd = { c ? MOTION_COMMAND_VELOCITY : MOTION_COMMAND_POSITION, 50.0 };
                for (int e = 0; e < 3; e++)
                {
                    MotionState s0 = good[e];
                    double *slot[4] = { &s0.Position, &s0.Velocity, &s0.Acceleration, &s0.JerkApplicable };
                    *slot[f] = BAD[b];
                    if (f == 3)     // a broken JerkApplicable is no reason to stop: it must read as 0, the parameter
                    {
                        MotionState s_ref = s0;
                        s_ref.JerkApplicable = 0.0;
                        const TrajectoryStep got = GenerateTrajectory(&s0, &p, &cmd, 1e-3);
                        const TrajectoryStep ref = GenerateTrajectory(&s_ref, &p, &cmd, 1e-3);
                        res.runs++;
                        const int same = (got.State.Position == ref.State.Position) && (got.State.Velocity == ref.State.Velocity)
                                         && (got.State.Acceleration == ref.State.Acceleration) && (got.State.JerkApplicable == ref.State.JerkApplicable);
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
                    const TrajectoryStep step = GenerateTrajectory(&s0, &p, &cmd, 1e-3);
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
    }

    return TestDone("test_input");
}
