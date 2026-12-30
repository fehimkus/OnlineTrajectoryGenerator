// abuse: bursts of parameter and command changes at every phase of a motion. every script runs three
// rounds on one axis:
//   round 1  a move, a burst of three parameter changes at a chosen moment, then wait: does it settle?
//   round 2  a new command once parked, a burst of parameter and command changes at another moment,
//   round 3  and straight away - before it settles - another burst at a third moment, then wait.
// a burst is three changes a gap apart. the moments are picked from the state, not the clock, so
// every phase of a motion is hit on purpose: standing start, speeding up, cruising, braking, close
// to the target, just parked. parameters are set to base x pattern, never compounded; the patterns
// cover each parameter alone, all together and the mixed ones (accelerate hard / brake soft and the
// other way round) at x0.1 .. x10.
//   quick  the matrix, sampled evenly: base axis x mode x pattern x moment x gap (1 scan, 10 ms, 100 ms)
//   full   every script drawn: the pattern from the list or each parameter x0.1 .. x10, the moments,
//          the gaps (1 scan .. 100 ms), the commands; on the five named axes and on random axes
// parts: each named axis, and the grid (or the random axes) in four by MaxVelocity
// checks per scan: the rules and the contract. per round: nothing swings around its target for ever -
// it settles, or it is still on its way back from an overshoot the new parameters forced
#include "test_util.h"

#define BURST 3
#define N_NAMED 5
#define N_GRID (4 * 3 * 3 * 4)

typedef struct { double v, a, d, j; } Pattern;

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

static const double GAPS[3] = { 1e-3, 10e-3, 100e-3 };

// one script: what changes, when, and how
typedef struct
{
    int mode;                       // 0 position, 1 velocity
    int mom[3];                     // the moment of each round's burst
    double gap[3];
    Pattern burst[3][BURST];        // round r, change e
    Pattern set2;                   // the parameters round 2 starts with
    int cmd[3][BURST];              // < 0: parameters only
    int pattern_index;              // for the report: the matrix pattern, -1 drawn
} Script;

typedef struct
{
    MotionState st;
    MotionConstraints p;
    const MotionConstraints *base;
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
    TestRate swing;                 // rounds that did not swing around their target for ever
    TestRate over;                  // rounds not past their target unless forced; excess in mm
    TestRuleRates rules;            // per script
    TestRules total;
    long swing_at[N_MOMENTS];
} Tally;

static void Scan(Sim *s)
{
    const TrajectoryStep step = TestStep(&s->rules, &s->st, &s->p, &s->cmd, s->dt);
    s->t += s->dt;
    if (!TestStateFinite(&s->st)) s->nan_scans++;
    s->parked = (s->cmd.Type == MOTION_COMMAND_POSITION) ? step.InPosition : step.InVelocity;
}

// time it may take from here with the parameters in force, generous
static double Budget(const Sim *s)
{
    const MotionConstraints *p = &s->p;
    double travel = 0.0;
    if (s->cmd.Type == MOTION_COMMAND_POSITION)     // the way there, and back from a brake still running away
    {
        const double away = fmax(0.0, -TestStopReach(&s->st, p, s->cmd.Target));
        travel = (fabs(s->cmd.Target - s->st.Position) + (2.0 * away)) / p->MaxVelocity;
    }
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
    s->p.MaxVelocity = s->base->MaxVelocity * pt->v;
    s->p.MaxAcceleration = s->base->MaxAcceleration * pt->a;
    s->p.MaxDeceleration = s->base->MaxDeceleration * pt->d;
    s->p.Jerk = s->base->Jerk * pt->j;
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

// three changes a gap apart
static void Burst(Sim *s, const Pattern *pts, const int *cmds, double gap, double dist)
{
    for (int e = 0; e < BURST; e++)
    {
        if (e > 0)
        {
            const double t_next = s->t + gap - (0.5 * s->dt);
            while (s->t < t_next) Scan(s);
        }
        SetParameters(s, &pts[e]);
        if (cmds[e] >= 0) SetCommand(s, cmds[e], dist);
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
    const int outside = TestRampShort(&s->p, s->st.JerkApplicable, s->dt);      // a jerk ramp under 20 scans: granularity, measured gone at a finer scan
    if (swung && outside) tl->swing.known++;
    TestRateRun(&tl->swing, !swung || outside, 0.0);
    if (forced)
    {
        tl->forced++;
        TestRateForced(&tl->over);
        TestRateRun(&tl->over, 1, 0.0);
    }
    else
    {
        const int past = (overshoot > (TestPastTol(&s->p) + TestCaseGranularity()));      // overshoot no physics forced, past what the scan's granularity explains
        if ((overshoot > TestPastTol(&s->p)) && !past) tl->over.known++;
        TestRateRun(&tl->over, !past, overshoot);
    }
}

// the matrix script: pattern, moment and gap index, mode - the same as the old deterministic matrix
static Script MatrixScript(int mode, int pat, int mom, int g)
{
    Script sc;
    sc.mode = mode;
    sc.pattern_index = pat;
    sc.mom[0] = mom;
    sc.mom[1] = (mom + 2) % N_MOMENTS;
    sc.mom[2] = (mom + 4) % N_MOMENTS;
    sc.gap[0] = GAPS[g];
    sc.gap[1] = GAPS[g];
    sc.gap[2] = GAPS[(g + 1) % 3];
    const int first[3] = { pat, pat + 11, pat + 5 };
    for (int r = 0; r < 3; r++)
    {
        for (int e = 0; e < BURST; e++) sc.burst[r][e] = PATTERNS[(first[r] + (e * 7)) % N_PATTERNS];
    }
    sc.set2 = PATTERNS[(pat + 3) % N_PATTERNS];
    for (int e = 0; e < BURST; e++)
    {
        sc.cmd[0][e] = -1;
        sc.cmd[1][e] = (((pat + mom) % N_CMDS) + e) % N_CMDS;
        sc.cmd[2][e] = (((pat + mom + 2) % N_CMDS) + e) % N_CMDS;
    }
    return sc;
}

// a drawn pattern: one from the list, or each parameter left alone or scaled x0.1 .. x10
static Pattern DrawPattern(void)
{
    if (TestUniform() < 0.5) return PATTERNS[TestIndex(N_PATTERNS)];
    double f[4];
    for (int k = 0; k < 4; k++) f[k] = (TestUniform() < 0.4) ? 1.0 : TestLogUniform(0.1, 10.0);
    const Pattern pt = { f[0], f[1], f[2], f[3] };
    return pt;
}

static Script DrawScript(void)
{
    Script sc;
    sc.mode = (TestUniform() < 0.5) ? 0 : 1;
    sc.pattern_index = -1;
    for (int r = 0; r < 3; r++)
    {
        sc.mom[r] = (int)TestIndex(N_MOMENTS);
        sc.gap[r] = TestLogUniform(1e-3, 100e-3);
        for (int e = 0; e < BURST; e++)
        {
            sc.burst[r][e] = DrawPattern();
            sc.cmd[r][e] = (r == 0) ? -1 : (int)TestIndex(N_CMDS);
        }
    }
    sc.set2 = DrawPattern();
    return sc;
}

static void RunScript(const MotionConstraints *base, const Script *sc, Tally *tl)
{
    const double dt = 1e-3;
    const double dist = (3.0 * base->MaxVelocity * base->MaxVelocity / fmin(base->MaxAcceleration, base->MaxDeceleration)) + (2.0 * base->MaxVelocity);      // ramps plus two seconds of cruise
    Sim s;
    memset(&s, 0, sizeof s);
    s.base = base;
    s.p = *base;
    TestWindowFor(&s.p, dt);
    TestVelocityWindowFor(&s.p, dt);
    s.dt = dt;
    TestNewMove(&s.rules);
    s.cmd.Type = sc->mode ? MOTION_COMMAND_VELOCITY : MOTION_COMMAND_POSITION;
    s.cmd.Target = sc->mode ? (0.7 * base->MaxVelocity) : dist;
    s.seg_dist = dist;
    const long swing_before = tl->swinging;

    // round 1: parameters only, then wait
    RunToMoment(&s, sc->mom[0], tl);
    Burst(&s, sc->burst[0], sc->cmd[0], sc->gap[0], dist);
    Settle(&s, tl);

    // round 2: a new command once parked, a burst at another moment with commands in it
    SetParameters(&s, &sc->set2);
    SetCommand(&s, CMD_BEHIND, dist);
    if (s.cmd.Type == MOTION_COMMAND_VELOCITY) s.cmd.Target = -0.6 * s.p.MaxVelocity;
    s.parked = 0;
    RunToMoment(&s, sc->mom[1], tl);
    Burst(&s, sc->burst[1], sc->cmd[1], sc->gap[1], dist);

    // round 3: no waiting - another burst at a third moment, then wait
    s.parked = 0;
    RunToMoment(&s, sc->mom[2], tl);
    Burst(&s, sc->burst[2], sc->cmd[2], sc->gap[2], dist);
    Settle(&s, tl);

    if (tl->swinging > swing_before)
    {
        TestNote("the check says: swinging around its target long after the last change (%s mode, pattern %d, first moment \"%s\", gap %.3g ms)",
                 sc->mode ? "velocity" : "position", sc->pattern_index, MOMENT[sc->mom[0]], sc->gap[0] * 1e3);
        tl->swing_at[sc->mom[0]]++;
        if (tl->swing_at[sc->mom[0]] <= 2)
        {
            printf("        [case %s] swinging: v %g a %g d %g j %g, %s mode, pattern %d, moment \"%s\", gap %.3g ms\n", test_case_id,
                   base->MaxVelocity, base->MaxAcceleration, base->MaxDeceleration, base->Jerk, sc->mode ? "velocity" : "position",
                   sc->pattern_index, MOMENT[sc->mom[0]], sc->gap[0] * 1e3);
        }
    }

    TestRulesJudge(&tl->rules, &s.rules);
    if (s.nan_scans > 0) tl->rules.nan_runs++;
    TestRulesAdd(&tl->total, &s.rules);
}

static void Report(const char *name, const Tally *tl, long scripts)
{
    TEST_INFO("%-40s %ld scripts, %ld rounds: settled %ld, on the way back from a forced overshoot %ld; moments never reached %ld; %ld scans",
              name, scripts, tl->rounds, tl->settled, tl->travelling, tl->moments_missed, tl->total.scans);
    TestRateReport(name, "rounds", "not swinging around the target", "", &tl->swing, 1);
    TestRateReport(name, "rounds", "not past the target unless forced (known: info)", "mm", &tl->over, 0);
    char line[64];
    snprintf(line, sizeof line, "%s:", name);
    TestRuleRatesReport(line, "scripts", &tl->rules, &tl->total);
}

static MotionConstraints Axis(const double row[4])
{
    MotionConstraints p;
    MotionConstraintsInit(&p);
    p.MaxVelocity = row[0];
    p.MaxAcceleration = row[1];
    p.MaxDeceleration = row[2];
    p.Jerk = row[3];
    return p;
}

static void GridRow(int g, double row[4])
{
    const double VEL[4] = { 1.0, 10.0, 100.0, 1000.0 };
    const double RAMP_V[3] = { 0.05, 0.5, 3.0 };
    const double RAMP_J[4] = { 0.02, 0.08, 0.3, 1.0 };
    row[0] = VEL[g / 36];
    row[1] = row[0] / RAMP_V[(g / 12) % 3];
    row[2] = row[0] / RAMP_V[(g / 4) % 3];
    row[3] = fmax(row[1], row[2]) / RAMP_J[g % 4];
}

#define PER_BASE (2 * N_PATTERNS * N_MOMENTS * 3)        // matrix scripts on one axis

int main(int argc, char **argv)
{
    TestBegin("test_abuse", argc, argv);
    TestTitle("abuse: bursts of parameter and command changes at every phase of a motion (1 ms), %s",
              test_full ? "scripts drawn at random" : "the matrix sampled evenly");
    static const char *BASE_NAME[N_NAMED + 1] = { "ordinary", "accelerates hard, brakes soft", "accelerates soft, brakes hard", "slow, long ramps", "fast, 10-scan jerk ramp",
                                                  "grid of 144 axes" };
    const double B_NAMED[N_NAMED][4] =      // MaxVelocity, MaxAcceleration, MaxDeceleration, Jerk
    {
        { 100.0, 1000.0, 1000.0, 10000.0 },
        { 100.0, 5000.0, 200.0, 50000.0 },
        { 100.0, 200.0, 5000.0, 50000.0 },
        { 10.0, 5.0, 5.0, 2.0 },
        { 500.0, 10000.0, 10000.0, 1e6 },
    };
    const double total = (double)N_NAMED + 5.0;      // the named axes 10 % each, the grid (or random axes) half, in four parts by MaxVelocity

    for (int b = 0; b < (N_NAMED + 4); b++)
    {
        if (!TestPart()) continue;
        Tally tl;
        memset(&tl, 0, sizeof tl);
        const int g4 = b - N_NAMED;         // the grid's MaxVelocity row 1 / 10 / 100 / 1000, or the decade of a random axis
        const long n = TestShare((b < N_NAMED) ? 1.0 : 1.25, total);
        char name[64];
        if (b < N_NAMED) snprintf(name, sizeof name, "%s", BASE_NAME[b]);
        else if (test_full) snprintf(name, sizeof name, "random axes, MaxVelocity %g .. %g", pow(10.0, g4 - 1), pow(10.0, g4));
        else snprintf(name, sizeof name, "%s, MaxVelocity %g", BASE_NAME[N_NAMED], pow(10.0, g4));
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            MotionConstraints base;
            Script sc;
            if (test_full)
            {
                if (b < N_NAMED) base = Axis(B_NAMED[b]);
                else
                {
                    TestRandomParameters(&base, 0.02, 3.0, 0.005, 1.0);
                    const double v = TestLogUniform(pow(10.0, g4 - 1), pow(10.0, g4));       // ramps kept, the velocity moved into its decade
                    const double k = v / base.MaxVelocity;
                    base.MaxVelocity *= k;
                    base.MaxAcceleration *= k;
                    base.MaxDeceleration *= k;
                    base.Jerk *= k;
                }
                sc = DrawScript();
            }
            else        // evenly through the matrix: this base's 864 scripts, or one MaxVelocity row of the grid, 36 x 864
            {
                const long n_all = (b < N_NAMED) ? PER_BASE : ((long)(N_GRID / 4) * PER_BASE);
                const long k = (long)(((double)i + 0.5) * (double)n_all / (double)n);
                long s = k % PER_BASE;
                double row[4];
                if (b < N_NAMED) base = Axis(B_NAMED[b]);
                else { GridRow((g4 * (N_GRID / 4)) + (int)(k / PER_BASE), row); base = Axis(row); }
                const int g = (int)(s % 3); s /= 3;
                const int mom = (int)(s % N_MOMENTS); s /= N_MOMENTS;
                const int pat = (int)(s % N_PATTERNS); s /= N_PATTERNS;
                sc = MatrixScript((int)s, pat, mom, g);
            }
            RunScript(&base, &sc, &tl);
        }
        Report(name, &tl, n);
    }

    return TestDone();
}
