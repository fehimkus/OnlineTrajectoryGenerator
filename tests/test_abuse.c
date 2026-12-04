// abuse: a deterministic matrix, no random numbers. every script runs three rounds on one axis:
//   round 1  a move, a burst of three parameter changes at a chosen moment, then wait: does it settle?
//   round 2  a new command once parked, a burst of parameter and command changes at another moment,
//   round 3  and straight away - before it settles - another burst at a third moment, then wait.
// a burst is three changes a fixed gap apart (one scan, 10 ms, 100 ms). the moments are picked from
// the state, not the clock, so every phase of a motion is hit on purpose: standing start, speeding
// up, cruising, braking, close to the target, just parked. parameters are set to base x pattern,
// never compounded, and the patterns cover each parameter alone, all together and the mixed ones
// (accelerate hard / brake soft and the other way round) at x0.1 .. x10.
// checks per scan: jerk and acceleration within the parameters in force, the settling velocity never
// grown above MaxVelocity, nothing NaN. per round:
// nothing swings around its target for ever - it settles, or it is still on its way back from an
// overshoot the new parameters forced
#include "test_util.h"

#define BURST 3

typedef struct { double v, a, d, j; } Pattern;

static const MotionLimits *base_set;      // the base axis of the script running

static const Pattern PATTERNS[] =
{
    { 0.1, 1, 1, 1 }, { 0.5, 1, 1, 1 }, { 2, 1, 1, 1 }, { 10, 1, 1, 1 },          // velocity alone
    { 1, 0.1, 1, 1 }, { 1, 0.5, 1, 1 }, { 1, 2, 1, 1 }, { 1, 10, 1, 1 },          // acceleration alone
    { 1, 1, 0.1, 1 }, { 1, 1, 0.5, 1 }, { 1, 1, 2, 1 }, { 1, 1, 10, 1 },          // deceleration alone
    { 1, 1, 1, 0.1 }, { 1, 1, 1, 0.5 }, { 1, 1, 1, 2 }, { 1, 1, 1, 10 },          // jerk alone
    { 0.1, 0.1, 0.1, 0.1 }, { 10, 10, 10, 10 },                                   // all four together
    { 10, 0.1, 0.1, 10 }, { 0.1, 10, 10, 0.1 },                                   // fast and soft, slow and hard
    { 1, 10, 0.1, 1 }, { 1, 0.1, 10, 1 },                                         // accelerate hard brake soft, and back
    { 1, 1, 0.1, 0.1 }, { 2, 2, 0.1, 10 },                                        // braking weakened, short jerk ramp too
};
#define N_PATTERNS ((int)(sizeof(PATTERNS) / sizeof(PATTERNS[0])))

enum { AT_START, AT_SPEEDING_UP, AT_CRUISE, AT_BRAKING, AT_NEAR, AT_PARKED, N_MOMENTS };
static const char *MOMENT[N_MOMENTS] = { "standing start", "speeding up", "cruising", "braking", "close to target", "just parked" };

enum { CMD_KEEP, CMD_AHEAD, CMD_BEHIND, CMD_HERE, CMD_FLIP_MODE, N_CMDS };

typedef struct
{
    MotionState st;
    MotionLimits p;
    MotionCommand cmd;
    double dt, t, seg_dist;         // seg_dist: length of the position move in hand, for "close to target"
    int parked;                     // the last scan reported InPosition / InVelocity
    TestRules rules;
    long nan_scans;
} Sim;

typedef struct
{
    long rounds, settled, travelling, swinging, moments_missed;
    long forced;                    // rounds whose last change left no stop short of the target
    long overshoots;                // overshoot in the other rounds, beyond InPositionWindow
    double worst_overshoot;
    TestRate swing;                 // rounds that did not swing around their target for ever
    TestRate over;                  // rounds not past their target unless forced; excess in mm
} Tally;

static void Scan(Sim *s)
{
    const MotionState s0 = s->st;
    const TrajectoryStep step = GenerateTrajectory(&s->st, &s->p, &s->cmd, s->dt);
    s->st = step.State;
    s->t += s->dt;
    TestCheckScan(&s->rules, &s->p, s0, &step, s->dt);
    if (!isfinite(s->st.Position) || !isfinite(s->st.Velocity) || !isfinite(s->st.Acceleration)) s->nan_scans++;
    s->parked = (s->cmd.Type == MOTION_COMMAND_POSITION) ? step.InPosition : step.InVelocity;
}

// time it may take from here with the parameters in force, generous
static double Budget(const Sim *s)
{
    const MotionLimits *p = &s->p;
    const double travel = (s->cmd.Type == MOTION_COMMAND_POSITION) ? (fabs(s->cmd.Target - s->st.Position) / p->MaxVelocity) : 0.0;
    return travel + (20.0 * p->MaxVelocity / fmin(p->MaxAcceleration, p->MaxDeceleration))
                  + (20.0 * fmax(p->MaxAcceleration, p->MaxDeceleration) / p->Jerk) + (20.0 * fabs(s->st.Acceleration) / p->Jerk) + 5.0;
}

static int MomentReached(const Sim *s, int moment)
{
    const double v = s->st.Velocity, a = s->st.Acceleration, vmax = s->p.MaxVelocity;
    switch (moment)
    {
    case AT_START:          return 1;
    case AT_SPEEDING_UP:    return (fabs(v) >= (0.3 * vmax)) && ((a * v) > 0.0);
    case AT_CRUISE:         return (fabs(v) >= (0.9 * vmax)) && (fabs(a) <= (1e-3 * s->p.MaxAcceleration));
    case AT_BRAKING:        return ((a * v) < 0.0) && (fabs(v) >= (0.1 * vmax));
    case AT_NEAR:
        if (s->cmd.Type == MOTION_COMMAND_POSITION) return (fabs(s->cmd.Target - s->st.Position) <= (0.05 * s->seg_dist)) && (fabs(v) > 0.0);
        return (fabs(s->cmd.Target - v) <= (0.05 * vmax)) && (fabs(a) > 0.0);
    default:                return s->parked;
    }
}

// runs until the moment comes; parked or out of time counts as the moment too (a short move never cruises)
static void RunToMoment(Sim *s, int moment, Tally *tl)
{
    const double t_end = s->t + Budget(s);
    while (!MomentReached(s, moment))
    {
        if (s->parked || (s->t > t_end))
        {
            tl->moments_missed++;
            return;
        }
        Scan(s);
    }
}

static void SetParameters(Sim *s, const Pattern *pt)
{
    s->p.MaxVelocity = base_set->MaxVelocity * pt->v;
    s->p.MaxAcceleration = base_set->MaxAcceleration * pt->a;
    s->p.MaxDeceleration = base_set->MaxDeceleration * pt->d;
    s->p.Jerk = base_set->Jerk * pt->j;
    TestWindowFor(&s->p, s->dt);
    TestVelocityWindowFor(&s->p, s->dt);
}

static void SetCommand(Sim *s, int kind, double dist)
{
    const double v = s->st.Velocity;
    const double sgn = (v < 0.0) ? -1.0 : 1.0;      // along the motion it has, forwards when standing
    const int pos_mode = (s->cmd.Type == MOTION_COMMAND_POSITION);

    switch (kind)
    {
    case CMD_AHEAD:     s->cmd.Target = pos_mode ? (s->st.Position + (sgn * dist)) : (sgn * s->p.MaxVelocity); break;
    case CMD_BEHIND:    s->cmd.Target = pos_mode ? (s->st.Position - (sgn * 0.5 * dist)) : (-sgn * 0.5 * s->p.MaxVelocity); break;
    case CMD_HERE:      s->cmd.Target = pos_mode ? s->st.Position : 0.0; break;        // stop right here: the overshoot is forced
    case CMD_FLIP_MODE:
        s->cmd.Type = pos_mode ? MOTION_COMMAND_VELOCITY : MOTION_COMMAND_POSITION;
        s->cmd.Target = pos_mode ? (-sgn * 0.5 * s->p.MaxVelocity) : (s->st.Position + (sgn * dist));
        break;
    default:            return;
    }
    if (s->cmd.Type == MOTION_COMMAND_POSITION) s->seg_dist = fabs(s->cmd.Target - s->st.Position);
}

// three changes a fixed gap apart, each one a different pattern; cmd_kind < 0 changes parameters only
static void Burst(Sim *s, int pattern, int cmd_kind, double gap, double dist)
{
    for (int e = 0; e < BURST; e++)
    {
        if (e > 0)
        {
            const double t_next = s->t + gap - (0.5 * s->dt);
            while (s->t < t_next) Scan(s);
        }
        SetParameters(s, &PATTERNS[(pattern + (e * 7)) % N_PATTERNS]);
        if (cmd_kind >= 0) SetCommand(s, (cmd_kind + e) % N_CMDS, dist);
    }
}

// waits for the round to end: parked, still on its way back, or swinging around the target
static void Settle(Sim *s, Tally *tl)
{
    const double budget = Budget(s);
    const double t0 = s->t;
    const int pos_mode = (s->cmd.Type == MOTION_COMMAND_POSITION);
    const double side0 = pos_mode ? (s->st.Position - s->cmd.Target) : 0.0;
    const int forced = pos_mode && (TestStopReach(&s->st, &s->p, s->cmd.Target) > (fabs(side0) + s->p.InPositionWindow));      // no stop from here stays short of it
    double prev_e = pos_mode ? s->st.Velocity : (s->st.Velocity - s->cmd.Target), overshoot = 0.0;      // what swings: the velocity, or its error in velocity mode
    int sign_changes = 0;

    tl->rounds++;
    for (;;)
    {
        Scan(s);
        if (pos_mode && ((side0 * (s->st.Position - s->cmd.Target)) < 0.0))
        {
            overshoot = fmax(overshoot, fabs(s->st.Position - s->cmd.Target));     // crossed to the other side of the target
        }
        if (s->parked)
        {
            tl->settled++;
            break;
        }
        const double after = s->t - t0;
        if (after > (budget + 30.0))
        {
            if (sign_changes >= 4) tl->swinging++;
            else tl->travelling++;
            break;
        }
        const double e = pos_mode ? s->st.Velocity : (s->st.Velocity - s->cmd.Target);
        if ((after > budget) && ((prev_e * e) < 0.0)) sign_changes++;
        prev_e = e;
    }
    const int swung = !s->parked && (sign_changes >= 4);
    TestRateRun(&tl->swing, !swung, 0.0);
    if (forced)
    {
        tl->forced++;
        TestRateForced(&tl->over);
        TestRateRun(&tl->over, 1, 0.0);
    }
    else
    {
        const int past = (overshoot > s->p.InPositionWindow);      // overshoot no physics forced
        if (past)
        {
            tl->overshoots++;
            tl->worst_overshoot = fmax(tl->worst_overshoot, overshoot);
        }
        TestRateRun(&tl->over, !past, overshoot);
    }
}

int main(void)
{
    TestBegin("test_abuse");
    const double dt = 1e-3;
    const double GAPS[] = { 1e-3, 10e-3, 100e-3 };
    static const char *BASE_NAME[] = { "ordinary", "accelerates hard, brakes soft", "accelerates soft, brakes hard", "slow, long ramps", "fast, 10-scan jerk ramp" };
    MotionLimits bases[5];
    const double B[5][4] =      // MaxVelocity, MaxAcceleration, MaxDeceleration, Jerk
    {
        { 100.0, 1000.0, 1000.0, 10000.0 },
        { 100.0, 5000.0, 200.0, 50000.0 },
        { 100.0, 200.0, 5000.0, 50000.0 },
        { 10.0, 5.0, 5.0, 2.0 },
        { 500.0, 10000.0, 10000.0, 1e6 },
    };
    for (int b = 0; b < 5; b++)
    {
        MotionLimitsInit(&bases[b]);
        bases[b].MaxVelocity = B[b][0];
        bases[b].MaxAcceleration = B[b][1];
        bases[b].MaxDeceleration = B[b][2];
        bases[b].Jerk = B[b][3];
    }

    printf("abuse: deterministic bursts of parameter and command changes at every phase of a motion (1 ms)\n");

    TestRules rules_all = { 0 };
    TestRuleRates rule_rates = { 0 };
    long nan_all = 0, scripts = 0;
    Tally per_base[5] = { { 0 } };
    long swing_at[N_MOMENTS] = { 0 };

    for (int b = 0; b < 5; b++)
    {
        base_set = &bases[b];
        const double dist = (3.0 * B[b][0] * B[b][0] / fmin(B[b][1], B[b][2])) + (2.0 * B[b][0]);      // ramps plus two seconds of cruise

        for (int mode = 0; mode < 2; mode++)
        for (int pat = 0; pat < N_PATTERNS; pat++)
        for (int mom = 0; mom < N_MOMENTS; mom++)
        for (int g = 0; g < 3; g++)
        {
            Sim s;
            s.st.Position = 0.0;
            s.st.Velocity = 0.0;
            s.st.Acceleration = 0.0;
            s.st.JerkApplicable = 0.0;
            s.p = bases[b];
            TestWindowFor(&s.p, dt);
            TestVelocityWindowFor(&s.p, dt);
            s.dt = dt;
            s.t = 0.0;
            s.parked = 0;
            s.nan_scans = 0;
            s.rules = (TestRules){ 0 };
            TestNewMove(&s.rules);
            s.cmd.Type = mode ? MOTION_COMMAND_VELOCITY : MOTION_COMMAND_POSITION;
            s.cmd.Target = mode ? (0.7 * B[b][0]) : dist;
            s.seg_dist = dist;

            Tally *tl = &per_base[b];
            const long swing_before = tl->swinging;

            // round 1: parameters only, then wait
            RunToMoment(&s, mom, tl);
            Burst(&s, pat, -1, GAPS[g], dist);
            Settle(&s, tl);

            // round 2: a new command once parked, a burst at another moment with commands in it
            SetParameters(&s, &PATTERNS[(pat + 3) % N_PATTERNS]);
            SetCommand(&s, CMD_BEHIND, dist);
            if (s.cmd.Type == MOTION_COMMAND_VELOCITY) s.cmd.Target = -0.6 * s.p.MaxVelocity;
            s.parked = 0;
            RunToMoment(&s, (mom + 2) % N_MOMENTS, tl);
            Burst(&s, pat + 11, (pat + mom) % N_CMDS, GAPS[g], dist);

            // round 3: no waiting - another burst at a third moment, then wait
            s.parked = 0;
            RunToMoment(&s, (mom + 4) % N_MOMENTS, tl);
            Burst(&s, pat + 5, (pat + mom + 2) % N_CMDS, GAPS[(g + 1) % 3], dist);
            Settle(&s, tl);

            if (tl->swinging > swing_before)
            {
                swing_at[mom]++;
                if (swing_at[mom] <= 2)
                {
                    printf("        swinging: base \"%s\", %s mode, pattern %d, moment \"%s\", gap %.0f ms\n",
                           BASE_NAME[b], mode ? "velocity" : "position", pat, MOMENT[mom], GAPS[g] * 1e3);
                }
            }

            TestRulesJudge(&rule_rates, &s.rules);
            if (s.nan_scans > 0) rule_rates.nan_runs++;
            TestRulesAdd(&rules_all, &s.rules);
            nan_all += s.nan_scans;
            scripts++;
        }
    }

    TestRate swing_all = { 0 };
    TestRate over_all = { 0 };
    for (int b = 0; b < 5; b++)
    {
        const Tally *tl = &per_base[b];
        TEST_INFO("%-40s %ld rounds: settled %ld, on the way back from a forced overshoot %ld; moments never reached %ld",
                  BASE_NAME[b], tl->rounds, tl->settled, tl->travelling, tl->moments_missed);
        TestRateReport(BASE_NAME[b], "rounds", "not swinging around the target", "", &tl->swing, 1);
        TestRateReport(BASE_NAME[b], "rounds", "not past the target unless forced (known: info)", "mm", &tl->over, 0);
        TestRateAdd(&swing_all, &tl->swing);
        TestRateAdd(&over_all, &tl->over);
    }

    TEST_INFO("%ld scripts, %ld scans", scripts, rules_all.scans);
    TestRateReport("every base", "rounds", "not swinging around the target", "", &swing_all, 1);
    TestRateReport("every base", "rounds", "not past the target unless forced (known: info)", "mm", &over_all, 0);
    TestRuleRatesReport("abuse:", "scripts", &rule_rates, &rules_all);

    return TestDone("test_abuse");
}
