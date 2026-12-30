#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include "TrajectoryGenerator.h"

#include <float.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef OTG_BASELINE_DIR
#define OTG_BASELINE_DIR "baseline"     // CMake points it at tests/baseline in the source tree
#endif

// ---------------------------------------------------------------------------------------------
// run mode (decided, user). every test runs in one of two modes:
//   quick  (default) TEST_QUICK_TRIALS cases per test, every case drawn from a fixed run seed: the
//          same cases on every run and every platform, compared with tests/baseline/quick exactly
//   full   (--full) TEST_FULL_TRIALS cases per test, a new run seed every run (printed, --seed=X
//          repeats it), compared with tests/baseline/full statistically
// a case is the unit a test reports: a move, a round, a run, a state. every case seeds the generator
// from (run seed, test, part, stream, index), so a case does not depend on the ones before it and
// can be rerun alone: --case=P:S:I. a test is split into parts - sections whose report lines stand
// on their own - so quick_test / full_test can run them on every core at once.
// arguments: --quick --full --seed=X --trials=N --part=K --parts --case=P:S:I --record --runner
// ---------------------------------------------------------------------------------------------
#define TEST_QUICK_TRIALS 1000L
#define TEST_FULL_TRIALS 200000L
#define TEST_QUICK_SEED 0x5EEDull

static const char *test_name = "";
static uint64_t test_name_hash = 0;
static int test_full = 0;
static long test_trials = TEST_QUICK_TRIALS;
static uint64_t test_run_seed = TEST_QUICK_SEED;
static int test_exact = 1;              // compare with the baseline exactly: quick, default trials, every case
static int test_runner = 0;             // run by quick_test / full_test: machine lines for the runner
static int test_record = 0;             // write the results as the new baseline
static int test_part_sel = -1;          // -1 every part, -2 none (--parts counts them), k only part k
static int test_part_n = 0;             // parts entered so far
static int test_part_cur = -1;          // the part running
static int test_case_sub = -1;          // --case: only this stream and index
static long test_case_index = -1;
static char test_case_id[48] = "-";     // the case running, P:S:I

// ---------------------------------------------------------------------------------------------
// the case journal: how a case came to fail. every scan run through TestStep notes the start (the
// state, the motion parameters and limits, the command, the period), every change the test makes on
// the way - which field, from what to what, on which scan, and where the axis was then - and the
// first scan each rule broke. a check that fails a case keeps a copy, closed with where the axis was
// at that moment: the report prints the first copy under each failing check, and the failure log
// (OTG_FAILURE_DIR/<quick|full>/<test>.txt) gets up to TEST_FAIL_KEEP of them per check
// ---------------------------------------------------------------------------------------------
#ifndef OTG_FAILURE_DIR
#define OTG_FAILURE_DIR "test-failures"     // CMake points it into the build directory
#endif
#define TEST_JOURNAL_HEAD 40            // the first lines of a case are kept...
#define TEST_JOURNAL_TAIL 24            // ...and its last ones; the lines between are counted
#define TEST_JOURNAL_LINE 420
#define TEST_FAIL_KEEP 20               // failing cases kept per check
static FILE *test_fail_log = NULL;      // the failure log, when the test runs on its own
static char test_fail_path[512] = "";

static char test_jhead[TEST_JOURNAL_HEAD][TEST_JOURNAL_LINE];
static char test_jtail[TEST_JOURNAL_TAIL][TEST_JOURNAL_LINE];
static int test_jhead_n = 0;
static long test_jtail_n = 0;
static long test_case_scan = 0;         // scans run in this case so far
static double test_case_time = 0.0;     // s, the periods of those scans
static int test_case_started = 0;
static unsigned int test_case_noted = 0u;       // the rules whose first break is noted
static int test_case_dt_notes = 0;
static int test_case_ja_notes = 0;
static int test_case_da_notes = 0;
static MotionState test_case_last;      // what the last scan handed out
static MotionConstraints test_case_lim;      // what it was handed
static MotionCommand test_case_cmd;
static double test_case_dt = 0.0;
static double test_case_target = 0.0;   // the position target being watched, and the side the axis came from
static double test_case_side = 0.0;
static int test_case_past = 0;          // beyond the target now
static double test_case_past_peak = 0.0;
static long test_case_past_scan = 0;
static int test_case_out = 0;           // past a software limit now: +1 the positive one, -1 the negative one
static double test_case_out_peak = 0.0;
static long test_case_out_scan = 0;

// the position watch (TestWatchBefore / TestWatchAfter): what physics allows, per case
static int test_w_target_on = 0;        // a position command is being watched
static double test_w_target = 0.0, test_w_side = 0.0, test_w_allowed = 0.0;
static double test_w_gran = 0.0, test_w_scans = 0.0;           // since the target was set: the granularity band, the stop in scans (rounding)
static int test_w_short = 0;            // since the target was set: a jerk ramp under 20 scans, outside the envelope the band is derived for
static int test_w_limits_on = 0;
static double test_w_neg = 0.0, test_w_pos = 0.0, test_w_allowed_breach = 0.0;
static double test_w_gran_lim = 0.0, test_w_scans_lim = 0.0;   // the same since the limits were set
static int test_w_short_lim = 0;
static double test_case_gran = 0.0;     // the band over the whole case, for a test's own check of how far past it went
static int test_w_parked = 0;           // the last scan parked in position: until something changes it may not move
static MotionState test_w_park;
static int test_w_watched = 0;          // this case had a position to hold
static unsigned int test_emerg_kinds = 0u;      // this case went out of position: 1 past its target, 2 past a limit, 4 moved while parked
static unsigned int test_outside_kinds = 0u;    // the same within the granularity band (TestGranularity): counted, no emergency
static unsigned int test_envelope_kinds = 0u;   // the same past the band on a jerk ramp under 20 scans, where the band does not hold: counted, no emergency
static double test_emerg_worst = 0.0;
static int test_case_accounted = 0;     // its emergency counted already

static void TestNote(const char *fmt, ...)
{
    char *line = (test_jhead_n < TEST_JOURNAL_HEAD) ? test_jhead[test_jhead_n++] : test_jtail[(test_jtail_n++) % TEST_JOURNAL_TAIL];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, TEST_JOURNAL_LINE, fmt, ap);
    va_end(ap);
}

static void TestJournalReset(void)
{
    test_jhead_n = 0;
    test_jtail_n = 0;
    test_case_scan = 0;
    test_case_time = 0.0;
    test_case_started = 0;
    test_case_noted = 0u;
    test_case_dt_notes = 0;
    test_case_ja_notes = 0;
    test_case_da_notes = 0;
    test_case_side = 0.0;
    test_case_past = 0;
    test_case_out = 0;
    test_w_target_on = 0;
    test_w_limits_on = 0;
    test_w_parked = 0;
    test_w_watched = 0;
    test_case_gran = 0.0;
    test_emerg_kinds = 0u;
    test_outside_kinds = 0u;
    test_envelope_kinds = 0u;
    test_emerg_worst = 0.0;
    test_case_accounted = 0;
}

static void TestJournalFlush(void);     // with the failure records, below
static void TestCaseClose(void);
static void TestCaseEnd(void);
static void TestWatchReport(void);

// deterministic random numbers, the same on every platform (rand() is not)
static uint64_t test_rng_state = 88172645463325252ull;

static void TestSeed(uint64_t seed)
{
    test_rng_state = (seed * 2685821657736338717ull) | 1ull;
}

static double TestUniform(void)        // [0, 1)
{
    test_rng_state ^= test_rng_state >> 12;
    test_rng_state ^= test_rng_state << 25;
    test_rng_state ^= test_rng_state >> 27;
    return (double)((test_rng_state * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0);
}

static double TestLogUniform(double lo, double hi)       // spread evenly over the decades
{
    return lo * pow(hi / lo, TestUniform());
}

static double TestSign(void)
{
    return (TestUniform() < 0.5) ? -1.0 : 1.0;
}

static long TestIndex(long n)           // 0 .. n-1
{
    const long k = (long)(TestUniform() * (double)n);
    return (k < n) ? k : (n - 1);
}

// splitmix64: spreads a seed over all 64 bits, so neighbouring cases get unrelated streams
static uint64_t TestMix(uint64_t x)
{
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

static uint64_t TestHashString(const char *s)       // FNV-1a
{
    uint64_t h = 14695981039346656037ull;
    for (; *s != '\0'; s++) h = (h ^ (uint64_t)(unsigned char)*s) * 1099511628211ull;
    return h;
}

// a fresh run seed for a full run: /dev/urandom, or the clock where there is none
static uint64_t TestFreshSeed(void)
{
    uint64_t s = 0;
    FILE *f = fopen("/dev/urandom", "rb");
    if (f != NULL)
    {
        if (fread(&s, sizeof s, 1, f) != 1) s = 0;
        fclose(f);
    }
    if (s == 0) s = TestMix((uint64_t)time(NULL) ^ ((uint64_t)clock() << 20) ^ (uint64_t)(uintptr_t)&s);
    return s;
}

// the next part of the test: whether it runs in this process. every section with report lines is a
// part, and nothing that prints or takes time may run outside one
static int TestPart(void)
{
    const int k = test_part_n++;
    TestCaseEnd();
    TestWatchReport();          // the part before: did it hold its positions
    TestJournalFlush();         // its failures, to the failure log
    test_part_cur = k;
    snprintf(test_case_id, sizeof test_case_id, "%d:-", k);
    TestJournalReset();
    return (test_part_sel == -1) || (test_part_sel == k);
}

// case `index` of stream `sub` in the part running: whether it runs (--case picks one), and if it
// does, the generator is seeded for it
static int TestCase(int sub, long index)
{
    TestCaseEnd();
    if ((test_case_index >= 0) && ((sub != test_case_sub) || (index != test_case_index))) return 0;
    uint64_t h = TestMix(test_run_seed ^ test_name_hash);
    h = TestMix(h ^ ((uint64_t)(test_part_cur + 1) * 0x100000001B3ull));
    h = TestMix(h ^ ((uint64_t)(sub + 1) * 0xD6E8FEB86659FD93ull));
    h = TestMix(h ^ (uint64_t)index);
    test_rng_state = h | 1ull;
    snprintf(test_case_id, sizeof test_case_id, "%d:%d:%ld", test_part_cur, sub, index);
    TestJournalReset();
    return 1;
}

// how many cases a section of `weight` gets out of `total`, so the test runs test_trials in all
static long TestShare(double weight, double total)
{
    const long n = (long)llround((double)test_trials * weight / total);
    return (n > 1) ? n : 1;
}

// the title of the test, printed once: by the process that runs every part, or part 0's
static void TestTitle(const char *fmt, ...)
{
    if ((test_part_sel != -1) && (test_part_sel != 0)) return;
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    printf("\n");
}

static void TestUsage(void)
{
    printf("usage: %s [--quick | --full] [--seed=X] [--trials=N] [--part=K] [--parts] [--case=P:S:I] [--record]\n"
           "  --quick       %ld cases, the fixed seed, compared with the baseline exactly (default)\n"
           "  --full        %ld cases, a new random seed every run, compared with the baseline statistically\n"
           "  --seed=X      the run seed (full: repeat a run)\n"
           "  --trials=N    cases in all instead of the mode's\n"
           "  --part=K      only part K; --parts prints how many there are\n"
           "  --case=P:S:I  only case I of stream S in part P, as printed next to a failure\n"
           "  --record      write the results as the new baseline (or OTG_RECORD_BASELINE=1)\n",
           test_name, TEST_QUICK_TRIALS, TEST_FULL_TRIALS);
}

// ---------------------------------------------------------------------------------------------
// the motion parameters and windows the tests draw
// ---------------------------------------------------------------------------------------------

// motion parameters drawn independently: velocity ramp v/a and jerk ramp a/j each between the bounds (s)
static void TestRandomParameters(MotionConstraints *p, double ramp_v_lo, double ramp_v_hi, double ramp_j_lo, double ramp_j_hi)
{
    MotionConstraintsInit(p);
    p->MaxVelocity = TestLogUniform(1.0, 1000.0);
    p->MaxAcceleration = p->MaxVelocity / TestLogUniform(ramp_v_lo, ramp_v_hi);
    p->MaxDeceleration = p->MaxVelocity / TestLogUniform(ramp_v_lo, ramp_v_hi);
    p->Jerk = fmax(p->MaxAcceleration, p->MaxDeceleration) / TestLogUniform(ramp_j_lo, ramp_j_hi);
}

// the in position window has to be wider than what one scan of full jerk moves, or the axis hunts
static void TestWindowFor(MotionConstraints *p, double dt)
{
    p->InPositionWindow = fmax(1e-4, 10.0 * p->Jerk * dt * dt * dt);
}

// the same for the velocity window: one scan of full jerk changes the velocity by jerk*dt^2/2
static void TestVelocityWindowFor(MotionConstraints *p, double dt)
{
    p->InVelocityWindow = fmax(1e-3, 10.0 * p->Jerk * dt * dt);
}

// ---------------------------------------------------------------------------------------------
// the reference brake and the hardest stop
// ---------------------------------------------------------------------------------------------

// which jerk the optimal brake applies in a state: null an acceleration that speeds the axis up,
// release once the velocity would land on zero, come back to max_dec from beyond it, hold it, or
// raise the deceleration towards it
enum { BRAKE_NULL, BRAKE_RELEASE, BRAKE_BACK, BRAKE_HOLD, BRAKE_RAISE };

static int TestBrakePhase(double v, double a, double max_dec, double jerk)
{
    const double band = 1e-12 * max_dec;        // what "sitting on max_dec" means after a refined step

    if (a > 0.0)                            return BRAKE_NULL;
    if (v <= ((a * a) / (2.0 * jerk)))      return BRAKE_RELEASE;
    if (a < (-max_dec - band))              return BRAKE_BACK;
    if (a <= (-max_dec + band))             return BRAKE_HOLD;
    return BRAKE_RAISE;
}

// the optimal brake integrated numerically, the independent reference for BrakeDistance. inside a
// phase the jerk is constant, so each step's polynomial is exact; the only error is a phase change
// falling inside a step, so the step is halved until the change lands on a step boundary
static double TestReferenceBrake(double v, double a, double max_dec, double jerk, double steps)
{
    if ((v < 0.0) || ((v == 0.0) && (a < 0.0)))
    {
        v = -v;
        a = -a;
    }

    const double t_total = (v / max_dec) + (2.0 * (fabs(a) + max_dec) / jerk) + 1e-6;
    const double h_full = t_total / steps;
    const double h_min = h_full * 1e-9;
    double x = 0.0;

    for (long n = 0; n < (long)(100.0 * steps); n++)
    {
        const int phase = TestBrakePhase(v, a, max_dec, jerk);
        double j_now = 0.0;
        if ((phase == BRAKE_NULL) || (phase == BRAKE_RAISE)) j_now = -jerk;
        if ((phase == BRAKE_RELEASE) || (phase == BRAKE_BACK)) j_now = jerk;

        double h = h_full;
        double a_next, v_next, x_step;
        for (;;)
        {
            a_next = a + (j_now * h);
            v_next = v + (a * h) + (0.5 * j_now * h * h);
            x_step = (v * h) + (0.5 * a * h * h) + (j_now * h * h * h / 6.0);
            const int crossed = (v_next <= 0.0) || (TestBrakePhase(v_next, a_next, max_dec, jerk) != phase);
            if (!crossed || (h <= h_min)) break;
            h *= 0.5;          // the phase changes inside this step: take a shorter one
        }

        if (phase == BRAKE_HOLD) a_next = -max_dec;
        if ((phase == BRAKE_RAISE) && (a_next <= -max_dec)) a_next = -max_dec;     // land on it, not a hair past
        if ((phase == BRAKE_BACK) && (a_next >= -max_dec)) a_next = -max_dec;
        if (v_next <= 0.0)
        {
            x += v * (h * v / (v - v_next));       // the last sliver, h is down to h_min here
            break;
        }

        x += x_step;
        v = v_next;
        a = a_next;
    }

    return x;
}

// furthest the hardest stop from this state gets towards the target, from where it is now: the
// stop ends ahead, or - running away and braking too hard - it turns round with the acceleration
// a_turn = sqrt(a^2 - 2*jerk*|v|) still on and comes back as far as BrakeDistance(0, a_turn). on
// the hardest jerk and deceleration the core may use: the parameter, or the JerkApplicable /
// DecelerationApplicable the state carries in (a lowered one is not taken over while it would not stop)
static double TestStopReach(const MotionState *st, const MotionConstraints *p, double target)
{
    const double jerk = (isfinite(st->JerkApplicable) && (st->JerkApplicable > p->Jerk)) ? st->JerkApplicable : p->Jerk;
    const double dec = (isfinite(st->DecelerationApplicable) && (st->DecelerationApplicable > p->MaxDeceleration)) ? st->DecelerationApplicable : p->MaxDeceleration;
    const double sgn = (target >= st->Position) ? 1.0 : -1.0;
    const double v = sgn * st->Velocity, a = sgn * st->Acceleration;
    const double brake = BrakeDistance(st->Velocity, st->Acceleration, dec, jerk);

    if ((v > 0.0) || ((v == 0.0) && (a >= 0.0))) return brake;      // moving, or about to move, towards it
    const double a_turn_sq = (a * a) - (2.0 * jerk * (-v));
    if ((a > 0.0) && (a_turn_sq > 0.0)) return (-brake) + BrakeDistance(0.0, sqrt(a_turn_sq), dec, jerk);
    return -brake;
}

// furthest past the target the hardest stop from here takes the axis. past is the far side from side
// (+1: the axis came from above the target, -1: from below). on the near side it is the stop reach
// beyond the target, the way back after a turn included; already past it, how far past it is plus the
// stop still running further out - a parameter changed after a forced overshoot can force more of it
static double TestStopPast(const MotionState *st, const MotionConstraints *p, double target, double side)
{
    const double past_now = -side * (st->Position - target);
    if (past_now <= 0.0) return TestStopReach(st, p, target) - fabs(target - st->Position);
    const double out = st->Position + ((-side) * (1.0 + fabs(st->Position)));       // any point further out: only its side is read
    return past_now + fmax(0.0, TestStopReach(st, p, out));
}

// how far past a target or a software limit a stop may end beyond what physics forced (user): 0.0004 mm,
// or the window where that is larger. measured: what is left above the window is granularity - jerk
// ramps just over 20 scans, 1.2-8.8 windows at 1 ms, 0 at 0.1 ms
#define TEST_PAST_TOL 4e-4

static double TestPastTol(const MotionConstraints *p)
{
    return fmax(p->InPositionWindow, TEST_PAST_TOL);
}

// how long the hardest stop from this state runs, on (dec, jerk), to v = 0: speeding up, null the
// acceleration first; braking, raise it to the deceleration (or its triangular peak), hold, release.
// braked too hard to release before v = 0, the release itself. a time scale, the turn after it not counted
static double TestStopTime(double v, double a, double dec, double jerk)
{
    const double way = (v > 0.0) ? 1.0 : (v < 0.0) ? -1.0 : (a > 0.0) ? 1.0 : (a < 0.0) ? -1.0 : 0.0;
    if (way == 0.0) return 0.0;
    double vel = way * v, t = 0.0;
    const double acc = way * a;
    if (acc > 0.0)
    {
        t = acc / jerk;
        vel += (acc * acc) / (2.0 * jerk);
    }
    const double b = fmin(fmax(-acc, 0.0), dec);        // the deceleration it starts the brake with
    if (vel <= ((b * b) / (2.0 * jerk))) return t + (b / jerk);
    const double peak = sqrt((jerk * vel) + (0.5 * b * b));
    if (peak <= dec) return t + ((peak - b) / jerk) + (peak / jerk);
    return t + ((dec - b) / jerk) + (dec / jerk) + ((vel - (((dec * dec) - (b * b)) / (2.0 * jerk)) - ((dec * dec) / (2.0 * jerk))) / dec);
}

// how far past where physics forced it a stop may end only because the scan draws one constant jerk
// (user: one granularity tolerance, from the scan period). a jerk switch inside a scan, drawn as one
// constant jerk, ends that scan with up to J dt^2 / 8 more velocity than the switch would; braked off,
// that costs up to the stop time T times it. a stop has two such switches (onto the deceleration,
// onto the release): J dt^2 T / 4, falling with the square of the scan. measured: the 460 EMERGENCY
// cases of a full run and every quick case past its target or a limit, inside the 20-scan envelope
// and outside it, at most 0.12 J dt^2 T (the largest stop time and jerk of the case, scan by scan)
#define TEST_GRANULARITY 0.25

static double TestGranularity(double jerk, double dt, double stop_time)
{
    return TEST_GRANULARITY * jerk * dt * dt * stop_time;
}

// what a park may zero (CLAUDE.md, the park): the jerk alone brings the velocity and the acceleration to
// rest within two scans. the shortest rest of (v, a): s = v + a|a|/(2J), T = |a|/J where s = 0, else
// T = (sgn(s) a + 2 sqrt(a^2/2 + J sgn(s) v)) / J - squared here, so a state put on the bound is judged
// to the bit as the core judges it
#define TEST_PARK_SCANS 2.0

static int TestRestWithin(double v, double a, double jerk, double dt)
{
    const double twice_settle = ((2.0 * jerk) * v) + (a * fabs(a));
    const double limit = ((TEST_PARK_SCANS * jerk) * dt);
    if (twice_settle == 0.0) return (fabs(a) <= limit);
    const double sgn = (twice_settle > 0.0) ? 1.0 : -1.0;
    const double room = limit - (sgn * a);
    return (room >= 0.0) && (((2.0 * (a * a)) + ((4.0 * jerk) * (sgn * v))) <= (room * room));
}

// where the velocity settles once the acceleration is nulled at full jerk. a full-jerk brake keeps it
// exactly constant, so above MaxVelocity it may only shrink - if it grows the core chose to let it
static double TestSettlingVelocity(MotionState s, double jerk)
{
    return fabs(s.Velocity + ((s.Acceleration * fabs(s.Acceleration)) / (2.0 * jerk)));
}

// the jerk ramp in scans: the time the jerk the core runs on takes to build the largest acceleration
// a move can reach - the smaller acceleration parameter, or sqrt(MaxVelocity * jerk) where the
// velocity is reached first (a triangular ramp) - in scans. the jerk is the parameter, or a
// JerkApplicable carried above it (a raised jerk makes the ramp shorter). under 20 scans is outside
// the envelope the core is meant for (CLAUDE.md, Open), under one scan the rules' granularity regime
#define TEST_RAMP_SCANS_OK 20.0

static double TestRampScans(const MotionConstraints *p, double jerk_app, double dt)
{
    const double jerk = fmax(p->Jerk, jerk_app);
    double acc = fmin(p->MaxAcceleration, p->MaxDeceleration);
    if (p->MaxVelocity > 0.0) acc = fmin(acc, sqrt(p->MaxVelocity * jerk));     // a feed hold (0) reaches no velocity: the parameters alone
    return acc / (jerk * dt);
}

static int TestRampShort(const MotionConstraints *p, double jerk_app, double dt)
{
    return (dt > 0.0) && (TestRampScans(p, jerk_app, dt) < TEST_RAMP_SCANS_OK);
}

// ---------------------------------------------------------------------------------------------
// what the journal writes: a state, a set of limits, a command, what changed between two sets
// ---------------------------------------------------------------------------------------------
static void TestFmtState(char *b, size_t n, const MotionState *s)
{
    const int at = snprintf(b, n, "x %.10g v %.8g a %.8g", s->Position, s->Velocity, s->Acceleration);
    int len = at;
    if ((s->JerkApplicable != 0.0) && (len > 0) && ((size_t)len < n)) len += snprintf(b + len, n - (size_t)len, " JerkApplicable %.6g", s->JerkApplicable);
    if ((s->DecelerationApplicable != 0.0) && (len > 0) && ((size_t)len < n)) snprintf(b + len, n - (size_t)len, " DecelerationApplicable %.6g", s->DecelerationApplicable);
}

static void TestFmtLimits(char *b, size_t n, const MotionConstraints *p)
{
    char lim[80];
    if (p->PositiveLimit > p->NegativeLimit) snprintf(lim, sizeof lim, "[%.10g, %.10g]", p->NegativeLimit, p->PositiveLimit);
    else snprintf(lim, sizeof lim, "off (%.6g, %.6g)", p->NegativeLimit, p->PositiveLimit);
    snprintf(b, n, "MaxVelocity %.6g MaxAcceleration %.6g MaxDeceleration %.6g Jerk %.6g, software limits %s, windows %.3g mm %.3g mm/s",
             p->MaxVelocity, p->MaxAcceleration, p->MaxDeceleration, p->Jerk, lim, p->InPositionWindow, p->InVelocityWindow);
}

static void TestFmtCommand(char *b, size_t n, const MotionCommand *c)
{
    if (c->Type == MOTION_COMMAND_POSITION) snprintf(b, n, "position %.10g mm", c->Target);
    else if (c->Type == MOTION_COMMAND_VELOCITY) snprintf(b, n, "velocity %.8g mm/s", c->Target);
    else snprintf(b, n, "command type %d, target %.8g", (int)c->Type, c->Target);
}

// "MaxVelocity 100 -> 20, Jerk 1e4 -> 2e3": every field of the set that changed
static int TestFmtChanges(char *b, size_t n, const MotionConstraints *o, const MotionConstraints *p)
{
    static const char *NAME[8] = { "MaxVelocity", "MaxAcceleration", "MaxDeceleration", "Jerk", "NegativeLimit", "PositiveLimit", "InPositionWindow", "InVelocityWindow" };
    const double from[8] = { o->MaxVelocity, o->MaxAcceleration, o->MaxDeceleration, o->Jerk, o->NegativeLimit, o->PositiveLimit, o->InPositionWindow, o->InVelocityWindow };
    const double to[8] = { p->MaxVelocity, p->MaxAcceleration, p->MaxDeceleration, p->Jerk, p->NegativeLimit, p->PositiveLimit, p->InPositionWindow, p->InVelocityWindow };
    int at = 0;
    for (int k = 0; k < 8; k++)
    {
        if ((memcmp(&from[k], &to[k], sizeof(double)) == 0) || ((size_t)at >= n)) continue;
        at += snprintf(b + at, n - (size_t)at, "%s %.8g -> %.8g, ", NAME[k], from[k], to[k]);
    }
    return at;
}

// a scan is about to run: the start, or what the test changed since the last one. returns what
// changed: TEST_CHANGED_* bits
enum { TEST_CHANGED_START = 1, TEST_CHANGED_STATE = 2, TEST_CHANGED_LIMITS = 4, TEST_CHANGED_COMMAND = 8, TEST_CHANGED_PERIOD = 16 };

static unsigned int TestJournalScan(const MotionState *st, const MotionConstraints *p, const MotionCommand *cmd, double dt)
{
    char state[160];
    unsigned int changed = 0u;
    if (!test_case_started)
    {
        changed = TEST_CHANGED_START;
        char lim[300], c[80];
        TestFmtState(state, sizeof state, st);
        TestFmtLimits(lim, sizeof lim, p);
        TestFmtCommand(c, sizeof c, cmd);
        TestNote("scan 0, t 0 s: START at %s | %s | %s | period %.6g s", state, lim, c, dt);
        test_case_started = 1;
    }
    else
    {
        char what[TEST_JOURNAL_LINE];
        int at = 0;
        what[0] = '\0';
        if ((memcmp(&st->Position, &test_case_last.Position, sizeof(double)) != 0) || (memcmp(&st->Velocity, &test_case_last.Velocity, sizeof(double)) != 0)
            || (memcmp(&st->Acceleration, &test_case_last.Acceleration, sizeof(double)) != 0) || (memcmp(&st->JerkApplicable, &test_case_last.JerkApplicable, sizeof(double)) != 0)
            || (memcmp(&st->DecelerationApplicable, &test_case_last.DecelerationApplicable, sizeof(double)) != 0))
        {
            changed |= TEST_CHANGED_STATE;
            at += snprintf(what + at, sizeof what - (size_t)at, "a new state put in (not the one the last scan handed out); ");
        }
        if (memcmp(p, &test_case_lim, sizeof *p) != 0)
        {
            changed |= TEST_CHANGED_LIMITS;
            at += TestFmtChanges(what + at, sizeof what - (size_t)at, &test_case_lim, p);
        }
        if (memcmp(&dt, &test_case_dt, sizeof dt) != 0) changed |= TEST_CHANGED_PERIOD;
        if ((memcmp(cmd, &test_case_cmd, sizeof *cmd) != 0) && ((size_t)at < sizeof what))
        {
            changed |= TEST_CHANGED_COMMAND;
            char c0[80], c1[80];
            TestFmtCommand(c0, sizeof c0, &test_case_cmd);
            TestFmtCommand(c1, sizeof c1, cmd);
            at += snprintf(what + at, sizeof what - (size_t)at, "command %s -> %s, ", c0, c1);
        }
        if ((memcmp(&dt, &test_case_dt, sizeof dt) != 0) && (test_case_dt_notes <= 3) && ((size_t)at < sizeof what))
        {
            test_case_dt_notes++;
            at += snprintf(what + at, sizeof what - (size_t)at, (test_case_dt_notes <= 3) ? "period %.6g -> %.6g s, " : "period %.6g -> %.6g s (it changes on, not noted further), ", test_case_dt, dt);
        }
        if (at > 0)
        {
            TestFmtState(state, sizeof state, st);
            TestNote("scan %ld, t %.6g s, at %s: %s", test_case_scan, test_case_time, state, what);
        }
    }
    test_case_lim = *p;
    test_case_cmd = *cmd;
    test_case_dt = dt;
    return changed;
}

// where a scan took the axis: past its position target and back, past a software limit and back -
// when it crossed, at what velocity and acceleration, and how far it went before it turned
static void TestJournalWhere(const MotionState *s0, const MotionState *s1, const MotionConstraints *p, const MotionCommand *cmd)
{
    // the jerk the core solves with: raised to keep an old one, lowered back to the parameter
    if ((test_case_ja_notes < 8) && (s1->JerkApplicable != s0->JerkApplicable) && (s0->JerkApplicable > 0.0)
        && (fabs(s1->JerkApplicable - s0->JerkApplicable) > (1e-3 * s0->JerkApplicable)))
    {
        test_case_ja_notes++;
        TestNote("scan %ld, t %.6g s: JerkApplicable %.8g -> %.8g (the parameter %.8g) at x %.10g v %.8g a %.8g%s", test_case_scan, test_case_time,
                 s0->JerkApplicable, s1->JerkApplicable, p->Jerk, s1->Position, s1->Velocity, s1->Acceleration,
                 (test_case_ja_notes == 8) ? " (it changes on, not noted further)" : "");
    }
    if ((test_case_da_notes < 8) && (s1->DecelerationApplicable != s0->DecelerationApplicable) && (s0->DecelerationApplicable > 0.0)
        && (fabs(s1->DecelerationApplicable - s0->DecelerationApplicable) > (1e-3 * s0->DecelerationApplicable)))
    {
        test_case_da_notes++;
        TestNote("scan %ld, t %.6g s: DecelerationApplicable %.8g -> %.8g (the parameter %.8g) at x %.10g v %.8g a %.8g%s", test_case_scan, test_case_time,
                 s0->DecelerationApplicable, s1->DecelerationApplicable, p->MaxDeceleration, s1->Position, s1->Velocity, s1->Acceleration,
                 (test_case_da_notes == 8) ? " (it changes on, not noted further)" : "");
    }
    if ((cmd->Type == MOTION_COMMAND_POSITION) && isfinite(cmd->Target) && isfinite(s1->Position))
    {
        if ((test_case_side == 0.0) || (cmd->Target != test_case_target))       // a new target: watched from the side the axis is on
        {
            test_case_target = cmd->Target;
            test_case_side = (s0->Position > cmd->Target) ? 1.0 : -1.0;
            test_case_past = 0;
        }
        const double past = -test_case_side * (s1->Position - test_case_target);
        if (past > 0.0)
        {
            if (!test_case_past)
            {
                TestNote("scan %ld, t %.6g s: went past its target %.10g, at v %.8g a %.8g", test_case_scan, test_case_time, test_case_target, s1->Velocity, s1->Acceleration);
                test_case_past = 1;
                test_case_past_peak = 0.0;
            }
            if (past > test_case_past_peak) { test_case_past_peak = past; test_case_past_scan = test_case_scan; }
        }
        else if (test_case_past)
        {
            TestNote("scan %ld, t %.6g s: back on the near side of the target; it went %.6g mm past it (furthest on scan %ld)", test_case_scan, test_case_time, test_case_past_peak, test_case_past_scan);
            test_case_past = 0;
        }
    }
    if ((p->PositiveLimit > p->NegativeLimit) && isfinite(s1->Position))
    {
        const int out = (s1->Position > p->PositiveLimit) ? 1 : ((s1->Position < p->NegativeLimit) ? -1 : 0);
        const double breach = (out > 0) ? (s1->Position - p->PositiveLimit) : ((out < 0) ? (p->NegativeLimit - s1->Position) : 0.0);
        if (out != test_case_out)
        {
            if (test_case_out != 0) TestNote("scan %ld, t %.6g s: back inside the software limits; it was %.6g mm outside (furthest on scan %ld)", test_case_scan, test_case_time, test_case_out_peak, test_case_out_scan);
            if (out != 0) TestNote("scan %ld, t %.6g s: %s the %s limit %.10g, at v %.8g a %.8g", test_case_scan, test_case_time, (test_case_scan == 0) ? "starts outside" : "went past",
                                   (out > 0) ? "positive" : "negative", (out > 0) ? p->PositiveLimit : p->NegativeLimit, s1->Velocity, s1->Acceleration);
            test_case_out = out;
            test_case_out_peak = 0.0;
        }
        if ((out != 0) && (breach > test_case_out_peak)) { test_case_out_peak = breach; test_case_out_scan = test_case_scan; }
    }
}

// what is still open when a case ends: past the target, or outside a limit
static void TestJournalOpenEnds(void)
{
    if (test_case_past)
        TestNote("it went %.6g mm past its target %.10g (furthest on scan %ld), and ends on that side, %.3g mm past it", test_case_past_peak, test_case_target,
                 test_case_past_scan, -test_case_side * (test_case_last.Position - test_case_target));
    if (test_case_out != 0)
        TestNote("it went %.6g mm outside the %s limit (furthest on scan %ld), and ends outside", test_case_out_peak, (test_case_out > 0) ? "positive" : "negative", test_case_out_scan);
    test_case_past = 0;
    test_case_out = 0;
}

// the first scan a rule broke in this case, noted once per rule
static void TestNoteFirst(unsigned int bit, const char *fmt, ...)
{
    if ((test_case_noted & bit) != 0u) return;
    test_case_noted |= bit;
    char what[TEST_JOURNAL_LINE];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    TestNote("scan %ld, t %.6g s: %s", test_case_scan, test_case_time, what);
}

// ---------------------------------------------------------------------------------------------
// the scan contract: what GenerateTrajectory has to hand back for the input it was given, written
// from the header and CLAUDE.md, not from the core. checked on every scan of every test
// ---------------------------------------------------------------------------------------------

static double TestMin(double a, double b) { return (b < a) ? b : a; }      // the core's dmin / dmax: the same zero signs
static double TestMax(double a, double b) { return (a < b) ? b : a; }

// the first broken field of the four motion parameters, in the order ErrorId names them
static MotionErrorId TestMotionParametersError(const MotionConstraints *l)
{
    if (!(isfinite(l->MaxVelocity) && (l->MaxVelocity >= 0.0))) return MOTION_ERROR_MAX_VELOCITY;
    if (!(isfinite(l->MaxAcceleration) && (l->MaxAcceleration > 0.0))) return MOTION_ERROR_MAX_ACCELERATION;
    if (!(isfinite(l->MaxDeceleration) && (l->MaxDeceleration > 0.0))) return MOTION_ERROR_MAX_DECELERATION;
    if (!(isfinite(l->Jerk) && (l->Jerk > 0.0))) return MOTION_ERROR_JERK;
    return MOTION_ERROR_NONE;
}

static MotionErrorId TestLimitsError(const MotionConstraints *l)
{
    const MotionErrorId e = TestMotionParametersError(l);
    if (e != MOTION_ERROR_NONE) return e;
    if (!(isfinite(l->NegativeLimit) && isfinite(l->PositiveLimit))) return MOTION_ERROR_SOFTWARE_LIMIT;
    if (!(isfinite(l->InPositionWindow) && (l->InPositionWindow > 0.0) && isfinite(l->InVelocityWindow) && (l->InVelocityWindow > 0.0)))
        return MOTION_ERROR_WINDOW;
    return MOTION_ERROR_NONE;
}

// what a scan runs on, from what it was handed: the first broken input in ErrorId's order; a broken
// state or period freezes it; a broken JerkApplicable, limit set or command makes it a stop (a
// velocity command of 0) - on the previous JerkApplicable, on the last valid set (none: the motion
// parameters handed in, limits off, default windows; none of that: frozen); MaxVelocity 0 is a stop
// with no error
typedef struct
{
    int frozen;
    MotionErrorId error;
    int limits_valid;           // the set handed in was valid as a whole
    MotionConstraints lim;           // the set the scan runs on
    MotionCommand cmd;          // the command it runs
    double jerk_in;             // the JerkApplicable it runs from
    double dec_in;              // the DecelerationApplicable it runs from
} TestScanInput;

static int TestStopLimits(const MotionState *s, const MotionConstraints *p, MotionConstraints *out)
{
    if (TestLimitsError(&s->LastValidLimits) == MOTION_ERROR_NONE)
    {
        *out = s->LastValidLimits;
        return 1;
    }
    if (TestMotionParametersError(p) == MOTION_ERROR_NONE)
    {
        MotionConstraints d;
        MotionConstraintsInit(&d);
        *out = *p;
        out->NegativeLimit = 0.0;
        out->PositiveLimit = 0.0;
        out->InPositionWindow = d.InPositionWindow;
        out->InVelocityWindow = d.InVelocityWindow;
        return 1;
    }
    return 0;
}

static TestScanInput TestExpectInput(const MotionState *s, const MotionConstraints *p, const MotionCommand *c, double dt)
{
    TestScanInput in;
    const MotionErrorId lerr = TestLimitsError(p);
    const MotionCommand stop = { MOTION_COMMAND_VELOCITY, 0.0 };
    in.frozen = 0;
    in.error = MOTION_ERROR_NONE;
    in.limits_valid = (lerr == MOTION_ERROR_NONE);
    in.lim = *p;
    in.cmd = *c;
    in.jerk_in = s->JerkApplicable;
    in.dec_in = s->DecelerationApplicable;

    if (!(isfinite(s->Position) && isfinite(s->Velocity) && isfinite(s->Acceleration)))
    {
        in.error = MOTION_ERROR_STATE;
        in.frozen = 1;
    }
    else if (!(isfinite(dt) && (dt >= 0.0)))
    {
        in.error = MOTION_ERROR_DELTA_TIME;
        in.frozen = 1;
    }
    else if (!(isfinite(s->JerkApplicable) && (s->JerkApplicable >= 0.0)) || !(isfinite(s->DecelerationApplicable) && (s->DecelerationApplicable >= 0.0)))
    {
        const int jerk_ok = isfinite(s->JerkApplicable) && (s->JerkApplicable >= 0.0);
        const int dec_ok = isfinite(s->DecelerationApplicable) && (s->DecelerationApplicable >= 0.0);
        in.error = jerk_ok ? MOTION_ERROR_DECELERATION_APPLICABLE : MOTION_ERROR_JERK_APPLICABLE;
        in.cmd = stop;
        if (!jerk_ok) in.jerk_in = (isfinite(s->LastValidJerkApplicable) && (s->LastValidJerkApplicable >= 0.0)) ? s->LastValidJerkApplicable : 0.0;
        if (!dec_ok) in.dec_in = (isfinite(s->LastValidDecelerationApplicable) && (s->LastValidDecelerationApplicable >= 0.0)) ? s->LastValidDecelerationApplicable : 0.0;
        if ((lerr != MOTION_ERROR_NONE) && !TestStopLimits(s, p, &in.lim)) in.frozen = 1;
    }
    else if (lerr != MOTION_ERROR_NONE)
    {
        in.error = lerr;
        in.cmd = stop;
        if (!TestStopLimits(s, p, &in.lim)) in.frozen = 1;
    }
    else if (p->MaxVelocity == 0.0)
    {
        in.cmd = stop;
    }
    else if ((c->Type != MOTION_COMMAND_POSITION) && (c->Type != MOTION_COMMAND_VELOCITY))
    {
        in.error = MOTION_ERROR_COMMAND_TYPE;
        in.cmd = stop;
    }
    else if (!isfinite(c->Target))
    {
        in.error = MOTION_ERROR_COMMAND_TARGET;
        in.cmd = stop;
    }
    return in;
}

// a few examples of a broken contract, printed under the next rules report
#define TEST_EXAMPLES 3
static char test_examples[TEST_EXAMPLES][320];
static int test_examples_n = 0;

static void TestExample(const char *fmt, ...)
{
    if (test_examples_n >= TEST_EXAMPLES) return;
    char what[240];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    snprintf(test_examples[test_examples_n++], sizeof test_examples[0], "[case %s] %s", test_case_id, what);
}

// rules every scan has to keep, against the motion parameters in force on that scan
typedef struct
{
    long scans;
    long jerk_over;             // |jerk| above JerkApplicable
    long cap_over;              // JerkApplicable above max(Jerk, the JerkApplicable the scan came in with)
    long acc_over;              // acceleration above its parameter and not coming back
    long acc_slow_return;       // above its parameter, coming back, but slower than full jerk
    long zero_crossings;        // the decided excess: max_acc may be passed there, max(max_acc, max_dec) not
    long vel_grow;              // settling velocity above MaxVelocity and still growing, jerk ramp one scan or longer
    long vel_grow_short;        // the same with a jerk ramp under one scan: known granularity, counted, not judged
    long kin_bad;               // the state does not follow the jerk handed out
    long status_bad;            // an output not as the contract says (flags, error, brake distance, last valid set)
    long parks;                 // scans that parked (at the goal: a target, the limit a jog runs at or a command of 0 came back to; at velocity)
    long jerk_raised;           // scans solved on a JerkApplicable above the jerk parameter
    long raised_beyond;         // ... above every jerk parameter this move was ever given
    double jerk_move_max;       // largest jerk parameter in force since TestNewMove
    double worst_raise;         // JerkApplicable / jerk parameter
    double worst_beyond;        // JerkApplicable / jerk_move_max
    double worst_jerk;          // relative excess
    double worst_cap;
    double worst_acc;
    double worst_vel_grow;      // relative excess of the settling velocity over MaxVelocity where it grew
    double worst_vel;           // |v| / MaxVelocity, whatever the cause
    double worst_kin;           // relative to the size of the terms
    double worst_park_dv;       // largest velocity step a park took, mm/s
} TestRules;

static void TestRulesAdd(TestRules *sum, const TestRules *r)
{
    sum->scans += r->scans;
    sum->jerk_over += r->jerk_over;
    sum->cap_over += r->cap_over;
    sum->acc_over += r->acc_over;
    sum->acc_slow_return += r->acc_slow_return;
    sum->zero_crossings += r->zero_crossings;
    sum->vel_grow += r->vel_grow;
    sum->vel_grow_short += r->vel_grow_short;
    sum->kin_bad += r->kin_bad;
    sum->status_bad += r->status_bad;
    sum->parks += r->parks;
    sum->jerk_raised += r->jerk_raised;
    sum->raised_beyond += r->raised_beyond;
    sum->worst_raise = fmax(sum->worst_raise, r->worst_raise);
    sum->worst_beyond = fmax(sum->worst_beyond, r->worst_beyond);
    sum->worst_jerk = fmax(sum->worst_jerk, r->worst_jerk);
    sum->worst_cap = fmax(sum->worst_cap, r->worst_cap);
    sum->worst_acc = fmax(sum->worst_acc, r->worst_acc);
    sum->worst_vel_grow = fmax(sum->worst_vel_grow, r->worst_vel_grow);
    sum->worst_vel = fmax(sum->worst_vel, r->worst_vel);
    sum->worst_kin = fmax(sum->worst_kin, r->worst_kin);
    sum->worst_park_dv = fmax(sum->worst_park_dv, r->worst_park_dv);
}

// a new move starts: the largest jerk it was ever given starts again
static void TestNewMove(TestRules *r)
{
    r->jerk_move_max = 0.0;
}

static void TestStatusBad(TestRules *r, const char *what, const MotionState *s0, const TrajectoryStep *step)
{
    r->status_bad++;
    TestNoteFirst(128u, "STATUS broken: %s (out x %.10g v %.8g a %.8g jerk %.8g JerkApplicable %.6g, InPosition %d InVelocity %d Error %d/%d Warnings 0x%02x)",
                  what, step->State.Position, step->State.Velocity, step->State.Acceleration, step->Jerk, step->State.JerkApplicable,
                  step->InPosition, step->InVelocity, step->Error, (int)step->ErrorId, step->Warnings);
    TestExample("status: %s (in x %.6g v %.6g a %.6g J %.6g | out x %.6g v %.6g a %.6g jerk %.6g J %.6g, InPos %d InVel %d Err %d/%d Warn 0x%02x)",
                what, s0->Position, s0->Velocity, s0->Acceleration, s0->JerkApplicable,
                step->State.Position, step->State.Velocity, step->State.Acceleration, step->Jerk, step->State.JerkApplicable,
                step->InPosition, step->InVelocity, step->Error, (int)step->ErrorId, step->Warnings);
}

// the outputs as the contract says, and what the scan has to do: park (and how), or follow its jerk.
// returns 1 when the scan parked or froze (its state may step), 0 when it has to follow the jerk
static int TestCheckContract(TestRules *r, const TestScanInput *in, const MotionState *s0, const MotionConstraints *handed,
                             const TrajectoryStep *step, double dt)
{
    const MotionState *s1 = &step->State;
    char bad[160] = "";

    // bookkeeping, every scan: the error, the last valid set and JerkApplicable
    if ((step->Error != (in->error != MOTION_ERROR_NONE)) || (step->ErrorId != in->error))
        snprintf(bad, sizeof bad, "Error %d / ErrorId %d, expected %d", step->Error, (int)step->ErrorId, (int)in->error);
    else if (memcmp(&s1->LastValidLimits, in->limits_valid ? handed : &s0->LastValidLimits, sizeof(MotionConstraints)) != 0)
        snprintf(bad, sizeof bad, "LastValidLimits not %s", in->limits_valid ? "the set handed in" : "carried on");
    else if (memcmp(&s1->LastValidJerkApplicable, in->frozen ? &s0->LastValidJerkApplicable : &s1->JerkApplicable, sizeof(double)) != 0)
        snprintf(bad, sizeof bad, "LastValidJerkApplicable %.6g", s1->LastValidJerkApplicable);
    else if (memcmp(&s1->LastValidDecelerationApplicable, in->frozen ? &s0->LastValidDecelerationApplicable : &s1->DecelerationApplicable, sizeof(double)) != 0)
        snprintf(bad, sizeof bad, "LastValidDecelerationApplicable %.6g", s1->LastValidDecelerationApplicable);
    if (bad[0] != '\0')
    {
        TestStatusBad(r, bad, s0, step);
        return 1;
    }

    if (in->frozen)     // the state comes back as it was handed in
    {
        if ((memcmp(&s1->Position, &s0->Position, sizeof(double)) != 0) || (memcmp(&s1->Velocity, &s0->Velocity, sizeof(double)) != 0)
            || (memcmp(&s1->Acceleration, &s0->Acceleration, sizeof(double)) != 0) || (memcmp(&s1->JerkApplicable, &s0->JerkApplicable, sizeof(double)) != 0)
            || (memcmp(&s1->DecelerationApplicable, &s0->DecelerationApplicable, sizeof(double)) != 0)
            || (step->Jerk != 0.0) || (step->BrakeDistance != 0.0) || step->InPosition || step->InVelocity || (step->Warnings != MOTION_WARNING_FROZEN))
            TestStatusBad(r, "frozen, but not the state handed in / not reported FROZEN", s0, step);
        return 1;
    }

    const MotionConstraints *L = &in->lim;
    const double x0 = s0->Position, v0 = s0->Velocity, a0 = s0->Acceleration;

    if (dt == 0.0)      // nothing moves, the brake distance is still handed out, on the parameter
    {
        if ((s1->Position != x0) || (s1->Velocity != v0) || (s1->Acceleration != a0) || (memcmp(&s1->JerkApplicable, &in->jerk_in, sizeof(double)) != 0)
            || (memcmp(&s1->DecelerationApplicable, &in->dec_in, sizeof(double)) != 0)
            || (step->Jerk != 0.0) || step->InPosition || step->InVelocity || (step->Warnings != 0u)
            || (step->BrakeDistance != BrakeDistance(v0, a0, L->MaxDeceleration, L->Jerk)))
            TestStatusBad(r, "a scan of 0 s moved, flagged, or handed out another brake distance", s0, step);
        return 1;
    }

    // J_applicable: the parameter, raised at most to the jerk the last scan ran on - never one the axis did not have
    const double J = s1->JerkApplicable;
    const double cap = (isfinite(in->jerk_in) && (in->jerk_in > L->Jerk)) ? in->jerk_in : L->Jerk;
    if (!(J >= L->Jerk))
    {
        TestStatusBad(r, "JerkApplicable below the jerk parameter", s0, step);
        return 1;
    }
    if (J > cap)
    {
        r->cap_over++;
        r->worst_cap = fmax(r->worst_cap, (J / cap) - 1.0);
        TestNoteFirst(2u, "JERK broken: JerkApplicable %.9g above %.9g, the larger of the parameter and the jerk it came in with", J, cap);
        TestExample("jerk: JerkApplicable %.9g above %.9g, the jerk it came in with", J, cap);
    }
    // the deceleration: the parameter, raised at most to the one the last scan ran on - never one the axis did not have
    const double D = s1->DecelerationApplicable;
    const double dcap = (isfinite(in->dec_in) && (in->dec_in > L->MaxDeceleration)) ? in->dec_in : L->MaxDeceleration;
    if (!((D >= L->MaxDeceleration) && (D <= dcap)))
    {
        TestStatusBad(r, "DecelerationApplicable below the parameter or above the one it came in with", s0, step);
        return 1;
    }
    const double brake = BrakeDistance(v0, a0, D, J);
    const int limits_on = (L->PositiveLimit > L->NegativeLimit);
    const double win = L->InPositionWindow, vwin = L->InVelocityWindow;
    const int lost = ((fabs(v0) * dt) <= (fabs(x0) * (1.0 / 4503599627370496.0)));        // a velocity whose scan is lost in the position's rounding counts as none
    const int rest_small = TestRestWithin(lost ? 0.0 : v0, a0, J, dt);      // what a park may zero: a rest within two scans of jerk
    unsigned int warn = 0u;
    int park = 0, inpos = 0, invel = 0;
    double x_park = x0, v_park = 0.0;

    if ((J > L->Jerk) || (D > L->MaxDeceleration)) warn |= MOTION_WARNING_NOT_APPLIED;
    if (limits_on)
    {
        const double breach = TestMax(0.0, TestMax(L->NegativeLimit - x0, x0 - L->PositiveLimit));
        const double way = (v0 != 0.0) ? ((v0 > 0.0) ? 1.0 : -1.0) : ((a0 > 0.0) ? 1.0 : -1.0);
        const double stop = x0 + (way * brake);
        if (breach > win) warn |= MOTION_WARNING_OUTSIDE_LIMIT;
        if ((stop > (L->PositiveLimit + win)) || (stop < (L->NegativeLimit - win))) warn |= MOTION_WARNING_LIMIT_AHEAD;
    }

    if (in->cmd.Type == MOTION_COMMAND_POSITION)
    {
        const double target = limits_on ? TestMax(L->NegativeLimit, TestMin(L->PositiveLimit, in->cmd.Target)) : in->cmd.Target;
        const double diff = fabs(target - x0);
        const double dir = (target < x0) ? -1.0 : 1.0;
        const int towards = ((v0 * dir) > 0.0) || (((v0 * dir) == 0.0) && ((a0 * dir) > 0.0));
        if (target != in->cmd.Target) warn |= MOTION_WARNING_TARGET_CLAMPED;
        else if (towards && (brake > (diff + win))) warn |= MOTION_WARNING_FORCED_OVERSHOOT;
        park = (diff < win) && (brake < win) && rest_small;
        inpos = park && (target == in->cmd.Target);
        if (park && (fabs(v0) > vwin)) warn |= MOTION_WARNING_PARK_STEP;        // zeroed more than the velocity window
    }
    else
    {
        const double vcmd = TestMax(-L->MaxVelocity, TestMin(L->MaxVelocity, in->cmd.Target));
        const int hold = (L->MaxVelocity == 0.0);        // a feed hold stands where it stops, outside a limit too: it may not drive back
        const int outside_pos = !hold && (x0 > L->PositiveLimit), outside_neg = !hold && (x0 < L->NegativeLimit);
        if (vcmd != in->cmd.Target) warn |= MOTION_WARNING_VELOCITY_CLAMPED;
        if (limits_on && ((vcmd != 0.0) || outside_pos || outside_neg))      // standing at the limit a jog runs at, or a command of 0 came back to
        {
            const double goal = (vcmd > 0.0) ? L->PositiveLimit : (vcmd < 0.0) ? L->NegativeLimit : outside_pos ? L->PositiveLimit : L->NegativeLimit;
            park = (fabs(goal - x0) < win) && (brake < win) && rest_small;
            if (park && (fabs(v0) > vwin)) warn |= MOTION_WARNING_PARK_STEP;
            if (park && (vcmd == 0.0)) invel = 1;           // told to stand, and standing
            if (park && (vcmd != 0.0)) warn |= MOTION_WARNING_AT_LIMIT;     // a jog stopped by its limit
        }
        if (!park && (fabs(v0 - vcmd) < vwin) && TestRestWithin(v0 - vcmd, a0, J, dt))      // at velocity, while the limits allow another scan of it
        {
            int may = 1;
            if (limits_on && !hold)
            {
                const double brake_cmd = BrakeDistance(vcmd, 0.0, D, J);
                const double stop = x0 + (vcmd * dt) + ((vcmd < 0.0) ? -brake_cmd : brake_cmd);
                may = (stop >= L->NegativeLimit) && (stop <= L->PositiveLimit);
            }
            if (may)
            {
                park = invel = 1;
                x_park = x0 + (vcmd * dt);
                v_park = vcmd;
            }
        }
    }

    if (step->BrakeDistance != brake) snprintf(bad, sizeof bad, "BrakeDistance %.9g, expected %.9g", step->BrakeDistance, brake);
    else if ((step->Warnings & ~MOTION_WARNING_FALLBACK) != warn) snprintf(bad, sizeof bad, "Warnings 0x%02x, expected 0x%02x (FALLBACK aside)", step->Warnings, warn);
    else if ((step->InPosition != inpos) || (step->InVelocity != invel)) snprintf(bad, sizeof bad, "InPosition %d InVelocity %d, expected %d %d", step->InPosition, step->InVelocity, inpos, invel);
    else if (park && ((s1->Position != x_park) || (s1->Velocity != v_park) || (s1->Acceleration != 0.0) || (step->Jerk != 0.0)))
        snprintf(bad, sizeof bad, "a park that does not stand on its spot (x %.9g v %.9g expected)", x_park, v_park);
    if (bad[0] != '\0') TestStatusBad(r, bad, s0, step);

    if (park)
    {
        r->parks++;
        r->worst_park_dv = fmax(r->worst_park_dv, fabs(v_park - v0));
    }
    return park;
}

// the state follows the jerk handed out: one scan of constant jerk, integrated exactly, to rounding
static void TestCheckKinematics(TestRules *r, const MotionState *s0, const TrajectoryStep *step, double dt)
{
    const MotionState *s1 = &step->State;
    const double j = step->Jerk;
    const double x0 = s0->Position, v0 = s0->Velocity, a0 = s0->Acceleration;
    const double ta = fabs(a0) + fabs(j * dt) + fabs(s1->Acceleration);
    const double tv = fabs(v0) + fabs(a0 * dt) + fabs(0.5 * j * dt * dt) + fabs(s1->Velocity);
    const double tx = fabs(x0) + fabs(v0 * dt) + fabs(0.5 * a0 * dt * dt) + fabs(j * dt * dt * dt / 6.0) + fabs(s1->Position);
    const double ea = fabs(s1->Acceleration - (a0 + (j * dt))) / fmax(ta, DBL_MIN);
    const double ev = fabs(s1->Velocity - (v0 + (a0 * dt) + (0.5 * j * dt * dt))) / fmax(tv, DBL_MIN);
    const double ex = fabs(s1->Position - (x0 + (v0 * dt) + (0.5 * a0 * dt * dt) + (j * dt * dt * dt / 6.0))) / fmax(tx, DBL_MIN);
    const double e = fmax(ea, fmax(ev, ex));
    if (!(e <= (64.0 * DBL_EPSILON)))
    {
        r->kin_bad++;
        r->worst_kin = fmax(r->worst_kin, isfinite(e) ? e : 1e300);
        TestNoteFirst(64u, "KINEMATICS broken: from x %.10g v %.8g a %.8g, jerk %.8g over %.6g s gives x %.10g v %.8g a %.8g, handed out x %.10g v %.8g a %.8g",
                      x0, v0, a0, j, dt, x0 + (v0 * dt) + (0.5 * a0 * dt * dt) + (j * dt * dt * dt / 6.0), v0 + (a0 * dt) + (0.5 * j * dt * dt), a0 + (j * dt),
                      s1->Position, s1->Velocity, s1->Acceleration);
        TestExample("kinematics: the state does not follow jerk %.9g over %.6g s (relative %.3g in x, %.3g in v, %.3g in a)", j, dt, ex, ev, ea);
    }
}

// every scan: the contract (outputs, flags, parks), then the rules on the parameters the scan ran
// on. the jerk is judged against State.JerkApplicable, the bound the core reports it solved the scan
// with, and that bound may not exceed the jerk the scan came in with; how far it was raised above
// the parameter is counted, and so is a raise above every jerk the move was ever given
static void TestCheckScan(TestRules *r, const MotionConstraints *handed, const MotionCommand *cmd, MotionState s0, const TrajectoryStep *step, double dt)
{
    const MotionState s1 = step->State;
    const TestScanInput in = TestExpectInput(&s0, handed, cmd, dt);
    r->scans++;

    const int parked = TestCheckContract(r, &in, &s0, handed, step, dt);
    if (in.frozen || (dt == 0.0)) return;
    if (!parked) TestCheckKinematics(r, &s0, step, dt);

    const MotionConstraints *p = &in.lim;
    const double jerk = step->Jerk;
    const double jerk_app = s1.JerkApplicable;

    if ((r->jerk_move_max == 0.0) && isfinite(in.jerk_in)) r->jerk_move_max = in.jerk_in;      // a move may start on a jerk it carries in
    r->jerk_move_max = fmax(r->jerk_move_max, p->Jerk);
    if (jerk_app > (p->Jerk * (1.0 + 1e-9)))
    {
        r->jerk_raised++;
        r->worst_raise = fmax(r->worst_raise, jerk_app / p->Jerk);
    }
    if (jerk_app > (r->jerk_move_max * (1.0 + 1e-6)))
    {
        r->raised_beyond++;
        r->worst_beyond = fmax(r->worst_beyond, jerk_app / r->jerk_move_max);
        TestNoteFirst(4u, "JERK broken: JerkApplicable %.9g above every jerk this move was given (%.9g)", jerk_app, r->jerk_move_max);
    }

    const double ej = (fabs(jerk) / jerk_app) - 1.0;
    if (!(ej <= 1e-9))
    {
        r->jerk_over++;
        if (ej > r->worst_jerk) r->worst_jerk = ej;
        TestNoteFirst(1u, "JERK broken: |jerk| %.9g above JerkApplicable %.9g (from x %.10g v %.8g a %.8g)", fabs(jerk), jerk_app, s0.Position, s0.Velocity, s0.Acceleration);
    }

    const double v_max = (p->MaxVelocity > 0.0) ? p->MaxVelocity : p->InVelocityWindow;     // a feed hold (0) is judged on the core's own resolution
    const double v_ratio = fabs(s1.Velocity) / v_max;
    if (v_ratio > r->worst_vel) r->worst_vel = v_ratio;

    const double settle0 = TestSettlingVelocity(s0, jerk_app);       // nulled on the jerk the scan was solved with
    const double settle1 = TestSettlingVelocity(s1, jerk_app);
    const double ev = (settle1 / v_max) - 1.0;
    if ((ev > 1e-6) && (settle1 > (settle0 * (1.0 + 1e-9))))
    {
        if (TestRampScans(p, jerk_app, dt) < 1.0)      // a raised jerk makes the ramp shorter too
        {
            r->vel_grow_short++;
        }
        else
        {
            r->vel_grow++;
            if (ev > r->worst_vel_grow) r->worst_vel_grow = ev;
            TestNoteFirst(32u, "VELOCITY broken: settling velocity %.8g -> %.8g, above MaxVelocity %.8g and growing (v %.8g -> %.8g, a %.8g -> %.8g, JerkApplicable %.6g)",
                          settle0, settle1, v_max, s0.Velocity, s1.Velocity, s0.Acceleration, s1.Acceleration, jerk_app);
        }
    }

    const double a0 = fabs(s0.Acceleration);
    const double a1 = fabs(s1.Acceleration);
    const double dec = fmax(p->MaxDeceleration, s1.DecelerationApplicable);      // a lowered deceleration not taken over yet: the old one is in force
    double lim;
    if ((s0.Velocity * s1.Velocity) < 0.0)
    {
        // a zero crossing: the deceleration that was legal a scan ago carries on past zero and speeds
        // the axis up the other way - max_acc may be passed there (decided), the larger of the two not
        r->zero_crossings++;
        lim = fmax(p->MaxAcceleration, dec);
    }
    else
    {
        lim = (((s1.Acceleration * s0.Velocity) > 0.0) || (s0.Velocity == 0.0)) ? p->MaxAcceleration : dec;
    }

    if (a1 > (lim * (1.0 + 1e-9)))
    {
        if (a1 > (a0 * (1.0 + 1e-12)))
        {
            r->acc_over++;
            if (((a1 / lim) - 1.0) > r->worst_acc) r->worst_acc = (a1 / lim) - 1.0;
            TestNoteFirst(8u, "ACCELERATION broken: |a| %.8g -> %.8g, above its parameter %.8g and growing (v %.8g -> %.8g)", a0, a1, lim, s0.Velocity, s1.Velocity);
        }
        else if (a1 > ((fmax(lim, a0 - (p->Jerk * dt)) * (1.0 + 1e-9)) + 1e-12))
        {
            r->acc_slow_return++;
            TestNoteFirst(16u, "ACCELERATION broken: |a| %.8g -> %.8g above its parameter %.8g, coming back slower than the jerk %.8g allows", a0, a1, lim, p->Jerk);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// the position watch - the red flag of red flags (user). on every scan of every test: a position
// command may take the axis past its target, and nothing may take it past a software limit, further
// than the hardest stop at the last change already carried it (plus the window), and an axis parked
// in position may not move while nothing changes. a breach is an EMERGENCY: never a known defect,
// never softened by the baseline; the test exits with bit 4 set. a breach within the granularity band
// (TestGranularity, the largest of the case since the target or the limits were set) is the scan's,
// counted apart; on top, a double rounds the position once a scan: eps |x| per scan of the stop
// ---------------------------------------------------------------------------------------------

// before the scan: what the hardest stop allows, again whenever the target, the parameters or the state changed
static void TestWatchBefore(const MotionState *st, const MotionConstraints *p, const MotionCommand *cmd, double dt, unsigned int changed)
{
    const int usable = (TestLimitsError(p) == MOTION_ERROR_NONE) && (p->MaxVelocity > 0.0) && isfinite(dt) && (dt > 0.0)
                       && isfinite(st->Position) && isfinite(st->Velocity) && isfinite(st->Acceleration)
                       && isfinite(st->JerkApplicable) && (st->JerkApplicable >= 0.0)
                       && isfinite(st->DecelerationApplicable) && (st->DecelerationApplicable >= 0.0);
    if (!usable)        // a stop on broken input, a feed hold: no position is being held
    {
        test_w_target_on = 0;
        test_w_limits_on = 0;
        return;
    }
    const int limits_on = (p->PositiveLimit > p->NegativeLimit);
    const double jerk_now = fmax(p->Jerk, st->JerkApplicable), dec_now = fmax(p->MaxDeceleration, st->DecelerationApplicable);      // the hardest the core may use
    const double stop_time = TestStopTime(st->Velocity, st->Acceleration, dec_now, jerk_now);
    const double gran_now = TestGranularity(jerk_now, dt, stop_time), scans_now = stop_time / dt;
    const int short_now = TestRampShort(p, st->JerkApplicable, dt);      // on the jerk the core runs on: a kept JerkApplicable shortens the ramp
    test_case_gran = fmax(test_case_gran, gran_now);
    const unsigned int moved = TEST_CHANGED_START | TEST_CHANGED_STATE | TEST_CHANGED_LIMITS | TEST_CHANGED_COMMAND;

    if ((cmd->Type == MOTION_COMMAND_POSITION) && isfinite(cmd->Target))
    {
        const double target = limits_on ? TestMax(p->NegativeLimit, TestMin(p->PositiveLimit, cmd->Target)) : cmd->Target;
        unsigned int ch = changed;
        if (!test_w_target_on || (target != test_w_target))     // a new target: watched from the side the axis is on
        {
            test_w_target_on = 1;
            test_w_target = target;
            test_w_side = (st->Position > target) ? 1.0 : -1.0;
            test_w_allowed = 0.0;
            test_w_gran = 0.0;
            test_w_scans = 0.0;
            test_w_short = 0;
            ch |= TEST_CHANGED_START;
        }
        if ((ch & moved) != 0u) test_w_allowed = fmax(test_w_allowed, TestStopPast(st, p, target, test_w_side));
        test_w_gran = fmax(test_w_gran, gran_now);
        test_w_scans = fmax(test_w_scans, scans_now);
        test_w_short |= short_now;
        test_w_watched = 1;
    }
    else
    {
        test_w_target_on = 0;
    }

    if (limits_on)
    {
        unsigned int ch = changed;
        if (!test_w_limits_on || (p->NegativeLimit != test_w_neg) || (p->PositiveLimit != test_w_pos))     // limits moved: allowed again from here
        {
            test_w_limits_on = 1;
            test_w_neg = p->NegativeLimit;
            test_w_pos = p->PositiveLimit;
            test_w_allowed_breach = 0.0;
            test_w_gran_lim = 0.0;
            test_w_scans_lim = 0.0;
            test_w_short_lim = 0;
            ch |= TEST_CHANGED_START;
        }
        if ((ch & moved) != 0u)
        {
            const double up = st->Position + TestStopReach(st, p, st->Position + 1e9);       // the hardest stop if it ran on upwards
            const double down = st->Position - TestStopReach(st, p, st->Position - 1e9);
            test_w_allowed_breach = fmax(test_w_allowed_breach, fmax(fmax(up - p->PositiveLimit, p->NegativeLimit - down),
                                                                     fmax(st->Position - p->PositiveLimit, p->NegativeLimit - st->Position)));
        }
        test_w_gran_lim = fmax(test_w_gran_lim, gran_now);
        test_w_scans_lim = fmax(test_w_scans_lim, scans_now);
        test_w_short_lim |= short_now;
        test_w_watched = 1;
    }
    else
    {
        test_w_limits_on = 0;
    }
}

// outside: 0 an emergency, 1 within the granularity band, 2 past it on a jerk ramp under 20 scans
static void TestWatchFlag(unsigned int kind, int outside, double excess, const char *fmt, ...)
{
    char what[TEST_JOURNAL_LINE];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    if (outside == 1)
    {
        if ((test_outside_kinds & kind) == 0u) TestNote("scan %ld, t %.6g s: out of position WITHIN THE GRANULARITY BAND (one constant jerk a scan: J dt^2 T / 4), counted, no emergency: %s", test_case_scan, test_case_time, what);
        test_outside_kinds |= kind;
        return;
    }
    if (outside == 2)
    {
        if ((test_envelope_kinds & kind) == 0u) TestNote("scan %ld, t %.6g s: out of position past the granularity band OUTSIDE THE ENVELOPE (a jerk ramp under 20 scans, the band assumes many), counted, no emergency: %s", test_case_scan, test_case_time, what);
        test_envelope_kinds |= kind;
        return;
    }
    if ((test_emerg_kinds & kind) == 0u) TestNote("!!! scan %ld, t %.6g s: EMERGENCY, OUT OF POSITION: %s", test_case_scan, test_case_time, what);
    test_emerg_kinds |= kind;
    test_emerg_worst = fmax(test_emerg_worst, excess);
}

// the granularity band of the case so far (TestGranularity at the largest jerk and stop time it ran,
// scan by scan): how far past a target or a limit a test's own check lets a stop end as the scan's
static double TestCaseGranularity(void)
{
    return test_case_gran;
}

// after the scan: past the target, past a limit, moved while parked
static void TestWatchAfter(const TrajectoryStep *step, const MotionConstraints *p, const MotionCommand *cmd, unsigned int changed)
{
    const MotionState *s1 = &step->State;
    const double win = TestPastTol(p);
    if (test_w_target_on && isfinite(s1->Position))
    {
        const double past = -test_w_side * (s1->Position - test_w_target);
        const double round = (16.0 + test_w_scans) * DBL_EPSILON * fmax(fabs(test_w_target), fabs(s1->Position));     // what a double carries there (1e12 mm is ~1e-4 mm), and once a scan of the stop
        const double excess = past - fmax(test_w_allowed, 0.0) - win - round;
        if (excess > 0.0)
            TestWatchFlag(1u, (excess <= test_w_gran) ? 1 : (test_w_short ? 2 : 0), excess - test_w_gran, "went %.6g mm past its target %.10g, the hardest stop at the last change allowed %.6g mm, the tolerance %.3g mm and the granularity band %.3g mm (v %.8g a %.8g)",
                          past, test_w_target, fmax(test_w_allowed, 0.0), win, test_w_gran, s1->Velocity, s1->Acceleration);
    }
    if (test_w_limits_on && isfinite(s1->Position))
    {
        const int up = (s1->Position > test_w_pos);
        const double breach = fmax(0.0, fmax(s1->Position - test_w_pos, test_w_neg - s1->Position));
        const double round = (16.0 + test_w_scans_lim) * DBL_EPSILON * fabs(s1->Position);
        const double excess = breach - fmax(test_w_allowed_breach, 0.0) - win - round;
        if (excess > 0.0)
            TestWatchFlag(2u, (excess <= test_w_gran_lim) ? 1 : (test_w_short_lim ? 2 : 0), excess - test_w_gran_lim, "went %.6g mm past the %s limit %.10g, the hardest stop at the last change allowed %.6g mm, the tolerance %.3g mm and the granularity band %.3g mm (v %.8g a %.8g)",
                          breach, up ? "positive" : "negative", up ? test_w_pos : test_w_neg, fmax(test_w_allowed_breach, 0.0), win, test_w_gran_lim, s1->Velocity, s1->Acceleration);
    }
    if (test_w_parked && ((changed & (TEST_CHANGED_STATE | TEST_CHANGED_LIMITS | TEST_CHANGED_COMMAND)) == 0u)
        && ((s1->Position != test_w_park.Position) || (s1->Velocity != 0.0) || (s1->Acceleration != 0.0)))
        TestWatchFlag(4u, 0, fmax(fabs(s1->Position - test_w_park.Position), 1e-300), "moved while parked, nothing changed: x %.12g -> %.12g, v %.8g, a %.8g",
                      test_w_park.Position, s1->Position, s1->Velocity, s1->Acceleration);
    test_w_parked = step->InPosition && (cmd->Type == MOTION_COMMAND_POSITION);
    if (test_w_parked) test_w_park = *s1;
}

// a scan run and checked in one: the core called on the state, the state moved on, the scan judged
static TrajectoryStep TestStep(TestRules *r, MotionState *st, const MotionConstraints *p, const MotionCommand *cmd, double dt)
{
    const MotionState s0 = *st;
    const unsigned int changed = TestJournalScan(&s0, p, cmd, dt);
    TestWatchBefore(&s0, p, cmd, dt, changed);
    const TrajectoryStep step = GenerateTrajectory(&s0, p, cmd, dt);
    TestCheckScan(r, p, cmd, s0, &step, dt);
    TestJournalWhere(&s0, &step.State, p, cmd);
    TestWatchAfter(&step, p, cmd, changed);
    *st = step.State;
    test_case_last = step.State;
    test_case_scan++;
    if (isfinite(dt)) test_case_time += dt;
    return step;
}

static int TestStateFinite(const MotionState *s)
{
    return isfinite(s->Position) && isfinite(s->Velocity) && isfinite(s->Acceleration);
}

// ---------------------------------------------------------------------------------------------
// checks, rates and the baseline
// ---------------------------------------------------------------------------------------------

static int test_failures = 0;

// the baseline: every check's last accepted result, tests/baseline/<mode>/<test>.txt, one line each -
// "passed runs exc_max key". a check is compared with its line. quick (the same cases every run):
// exactly - a lower pass rate or a larger worst excess is worse. full (new cases every run): on the
// failure count - more failures than the baseline's rate predicts by over 4 sigma + 3 is worse, and a
// check the baseline never saw fail fails as worse the first time it does. worse is a regression and
// fails whatever the check is (an info line included); not worse but still failing is a known defect -
// it fails too (decided, user: ctest stays red until the core is fixed) and is told apart
#define TEST_BASELINE_MAX 512

typedef struct
{
    char key[160];
    long passed, runs;
    double exc_max;
} TestBaseline;

static TestBaseline test_base[TEST_BASELINE_MAX];
static int test_base_n = 0;
static TestBaseline test_seen[TEST_BASELINE_MAX];
static int test_seen_n = 0;
static int test_known = 0, test_worse = 0, test_better = 0, test_new = 0;

static void TestBaselinePath(char *path, size_t size)
{
    snprintf(path, size, "%s/%s/%s.txt", OTG_BASELINE_DIR, test_full ? "full" : "quick", test_name);
}

static void TestBaselineLoad(void)
{
    char path[512];
    char line[256];
    test_base_n = 0;
    TestBaselinePath(path, sizeof path);
    FILE *f = fopen(path, "r");
    if (f == NULL) return;
    while ((test_base_n < TEST_BASELINE_MAX) && (fgets(line, sizeof line, f) != NULL))
    {
        TestBaseline *b = &test_base[test_base_n];
        int used = 0;
        if (sscanf(line, "%ld %ld %lf %n", &b->passed, &b->runs, &b->exc_max, &used) < 3) continue;
        snprintf(b->key, sizeof b->key, "%s", line + used);
        b->key[strcspn(b->key, "\n")] = '\0';
        test_base_n++;
    }
    fclose(f);
}

// names the test, reads the arguments and loads its baseline; every test calls it first
static void TestBegin(const char *name, int argc, char **argv)
{
    int seeded = 0, trials_given = 0;
    test_name = name;
    test_name_hash = TestHashString(name);
    for (int i = 1; i < argc; i++)
    {
        const char *a = argv[i];
        if (strcmp(a, "--quick") == 0) test_full = 0;
        else if (strcmp(a, "--full") == 0) test_full = 1;
        else if (strncmp(a, "--seed=", 7) == 0) { test_run_seed = strtoull(a + 7, NULL, 0); seeded = 1; }
        else if (strncmp(a, "--trials=", 9) == 0) { test_trials = strtol(a + 9, NULL, 0); trials_given = 1; }
        else if (strncmp(a, "--part=", 7) == 0) test_part_sel = atoi(a + 7);
        else if (strcmp(a, "--parts") == 0) test_part_sel = -2;
        else if (strncmp(a, "--case=", 7) == 0)
        {
            if (sscanf(a + 7, "%d:%d:%ld", &test_part_sel, &test_case_sub, &test_case_index) != 3) { TestUsage(); exit(2); }
        }
        else if (strcmp(a, "--record") == 0) test_record = 1;
        else if (strcmp(a, "--runner") == 0) test_runner = 1;
        else { TestUsage(); exit(2); }
    }
    const char *rec = getenv("OTG_RECORD_BASELINE");
    if ((rec != NULL) && (rec[0] == '1')) test_record = 1;
    if (!trials_given) test_trials = test_full ? TEST_FULL_TRIALS : TEST_QUICK_TRIALS;
    if (test_trials < 1) test_trials = 1;
    if (!seeded) test_run_seed = test_full ? TestFreshSeed() : TEST_QUICK_SEED;
    test_exact = !test_full && (test_trials == TEST_QUICK_TRIALS) && (test_run_seed == TEST_QUICK_SEED) && (test_case_index < 0);
    if (test_case_index >= 0) test_base_n = 0;
    else TestBaselineLoad();
    if (!test_runner && (test_part_sel != -2))
    {
        printf("%s: %s, %ld cases, seed 0x%llx%s\n", name, test_full ? "full" : "quick", test_trials, (unsigned long long)test_run_seed,
               test_exact ? "" : (test_full ? " (rerun with --full --seed=this)" : " (not the quick baseline's run: compared statistically)"));
        if (test_case_index < 0)        // the failure log of this run; a single case rerun prints its journals instead
        {
            const char *dir = getenv("OTG_FAILURE_DIR");
            snprintf(test_fail_path, sizeof test_fail_path, "%s/%s/%s.txt", ((dir != NULL) && (dir[0] != '\0')) ? dir : OTG_FAILURE_DIR, test_full ? "full" : "quick", name);
            test_fail_log = fopen(test_fail_path, "w");
            if (test_fail_log != NULL)
                fprintf(test_fail_log, "%s, %s, %ld cases, seed 0x%llx: every check that failed, with the cases it failed (up to %d each) - how each\n"
                        "case started, what was changed on the way (scan, time, where the axis was, from what to what) and where it broke\n",
                        name, test_full ? "full" : "quick", test_trials, (unsigned long long)test_run_seed, TEST_FAIL_KEEP);
        }
    }
}

static const TestBaseline *TestBaselineFind(const char *key)
{
    for (int i = 0; i < test_base_n; i++)
    {
        if (strcmp(test_base[i].key, key) == 0) return &test_base[i];
    }
    return NULL;
}

// a single expectation, not a rate: failing it is a failure the baseline does not know
#define TEST_EXPECT(cond, ...) \
    do { if (!(cond)) { test_failures++; test_new++; printf("  FAIL  "); printf(__VA_ARGS__); printf("\n"); } \
         else { printf("  ok    "); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define TEST_INFO(...) \
    do { printf("  info  "); printf(__VA_ARGS__); printf("\n"); } while (0)

// one check over many runs - moves, rounds, states. a run passes or fails; one whose excess the
// physics forced (the new parameters cannot stop in time, whatever the core does) passes and is
// counted apart. max and average are taken over the excesses that counted against a run, in the
// unit the check names
typedef struct
{
    long runs;
    long passed;
    long forced;            // passed, but past what was asked because the physics left no choice
    long known;             // passed, past what was asked in a known regime (granularity), counted apart
    long exc_n;             // runs with an excess that failed them
    double exc_max;
    double exc_sum;
    int shown;              // failure details printed so far
    int id;                 // ties the journals of the cases it failed to its report line, 0 until it fails one
} TestRate;

#define TEST_SHOW_MAX 3     // failure details printed per check

// ---------------------------------------------------------------------------------------------
// failure records: the journal of every case a check fails, up to TEST_FAIL_KEEP per check, labelled
// with the check's name once it reports, written at the end of each part to the failure log (run on
// its own) or handed to the runner as "@log" lines
// ---------------------------------------------------------------------------------------------
#define TEST_FAIL_PRINT_LINES 48        // a journal printed under a failing check is cut there

typedef struct
{
    int id;                 // the TestRate's
    int resolved;           // its report line printed: label holds its name
    long failed, runs;      // the check's count, when it reported
    char label[200];
    char *text;
} TestFailRecord;

static TestFailRecord *test_fail = NULL;
static int test_fail_n = 0, test_fail_cap = 0;
static int test_rate_ids = 0;
static int *test_fail_count = NULL;     // per id: cases failed
static int test_fail_count_n = 0;
static long test_fail_written = 0;

static int *TestFailCount(int id)
{
    if (id >= test_fail_count_n)
    {
        const int n = (id + 64) * 2;
        int *grown = (int *)realloc(test_fail_count, (size_t)n * sizeof(int));
        if (grown == NULL) return NULL;
        memset(grown + test_fail_count_n, 0, (size_t)(n - test_fail_count_n) * sizeof(int));
        test_fail_count = grown;
        test_fail_count_n = n;
    }
    return &test_fail_count[id];
}

// the journal as text, every line indented; returns the length written
static size_t TestJournalText(char *b, size_t n)
{
    size_t at = 0;
    for (int i = 0; (i < test_jhead_n) && (at < n); i++) at += (size_t)snprintf(b + at, n - at, "    %s\n", test_jhead[i]);
    if ((test_jtail_n > TEST_JOURNAL_TAIL) && (at < n)) at += (size_t)snprintf(b + at, n - at, "    ... %ld lines left out ...\n", test_jtail_n - TEST_JOURNAL_TAIL);
    const long first = (test_jtail_n > TEST_JOURNAL_TAIL) ? (test_jtail_n - TEST_JOURNAL_TAIL) : 0;
    for (long i = first; (i < test_jtail_n) && (at < n); i++) at += (size_t)snprintf(b + at, n - at, "    %s\n", test_jtail[i % TEST_JOURNAL_TAIL]);
    return (at < n) ? at : n;
}

// a check failed the case running: where the axis was then is kept now, the journal at the end of the
// case - what the test notes after the failure (its own account of it) goes in too
typedef struct
{
    int id;
    double excess;
    long scan;
    double time;
    int started;
    MotionState at;
} TestPendingFail;

#define TEST_PENDING_MAX 16
static TestPendingFail test_pending[TEST_PENDING_MAX];
static int test_pending_n = 0;

static void TestFailCapture(TestRate *t, double excess)
{
    if (t->id == 0) t->id = ++test_rate_ids;
    int *count = TestFailCount(t->id);
    if (count == NULL) return;
    (*count)++;
    if (((*count > TEST_FAIL_KEEP) && (test_case_index < 0)) || (test_pending_n >= TEST_PENDING_MAX)) return;
    TestNote(">>> scan %ld, t %.6g s: a check failed here (excess %.6g), its name is on the FAILED line below", test_case_scan, test_case_time, excess);
    TestPendingFail *f = &test_pending[test_pending_n++];
    f->id = t->id;
    f->excess = excess;
    f->scan = test_case_scan;
    f->time = test_case_time;
    f->started = test_case_started;
    f->at = test_case_last;
}

// the case is over: every check it failed gets a copy of its journal
static void TestCaseClose(void)
{
    if (test_pending_n > 0) TestJournalOpenEnds();
    for (int k = 0; k < test_pending_n; k++)
    {
        const TestPendingFail *f = &test_pending[k];
        if (test_fail_n >= test_fail_cap)
    {
        const int cap = (test_fail_cap + 16) * 2;
        TestFailRecord *grown = (TestFailRecord *)realloc(test_fail, (size_t)cap * sizeof(TestFailRecord));
        if (grown == NULL) return;
        test_fail = grown;
        test_fail_cap = cap;
    }
        {
            const int cap = (test_fail_cap + 16) * 2;
            TestFailRecord *grown = (TestFailRecord *)realloc(test_fail, (size_t)cap * sizeof(TestFailRecord));
            if (grown == NULL) break;
            test_fail = grown;
            test_fail_cap = cap;
        }
        const size_t size = (size_t)(TEST_JOURNAL_HEAD + TEST_JOURNAL_TAIL + 4) * (TEST_JOURNAL_LINE + 8);
        char *text = (char *)malloc(size);
        if (text == NULL) break;
        char state[160];
        TestFmtState(state, sizeof state, &f->at);
        size_t at = 0;
        if (strchr(test_case_id + strcspn(test_case_id, ":") + 1, ':') != NULL)
            at += (size_t)snprintf(text, size, "case %s - rerun it alone: %s %s--seed=0x%llx --case=%s\n", test_case_id, test_name,
                                   test_full ? "--full " : "", (unsigned long long)test_run_seed, test_case_id);
        else
            at += (size_t)snprintf(text, size, "part %d, not a drawn case (a fixed one, see the test)\n", test_part_cur);
        at += TestJournalText(text + at, size - at);
        if (at < size)
            snprintf(text + at, size - at, "    FAILED this check (marked >>> above) after %ld scans, t %.6g s, at %s: excess %.6g\n", f->scan, f->time,
                     f->started ? state : "(no scan run through TestStep)", f->excess);
        TestFailRecord *r = &test_fail[test_fail_n++];
        r->id = f->id;
        r->resolved = 0;
        r->failed = r->runs = 0;
        r->label[0] = '\0';
        r->text = text;
    }
    test_pending_n = 0;
}

// a line out to the failure log: the file when the test runs on its own, the runner otherwise
static void TestLogLine(const char *line)
{
    if (test_runner) printf("@log %s\n", line);
    else if (test_fail_log != NULL) fprintf(test_fail_log, "%s\n", line);
}

static void TestLogText(const char *text)
{
    const char *p = text;
    while (*p != '\0')
    {
        const size_t len = strcspn(p, "\n");
        char line[TEST_JOURNAL_LINE + 64];
        snprintf(line, sizeof line, "%.*s", (int)((len < sizeof line - 1) ? len : sizeof line - 1), p);
        TestLogLine(line);
        p += len;
        if (*p == '\n') p++;
    }
}

// the end of a part: its failure records to the log, grouped by check
static void TestJournalFlush(void)
{
    if (test_fail_n == 0) return;
    char *done = (char *)calloc((size_t)test_fail_n, 1);
    for (int i = 0; i < test_fail_n; i++)
    {
        if ((done != NULL) && done[i]) continue;
        const TestFailRecord *r = &test_fail[i];
        char head[320];
        if (r->resolved) snprintf(head, sizeof head, "=== %s: failed %ld of %ld runs, the first %ld below ===", r->label, r->failed, r->runs, (r->failed < TEST_FAIL_KEEP) ? r->failed : (long)TEST_FAIL_KEEP);
        else snprintf(head, sizeof head, "=== a check of part %d that was never reported ===", test_part_cur);
        TestLogLine("");
        TestLogLine(head);
        for (int j = i; j < test_fail_n; j++)
        {
            const TestFailRecord *q = &test_fail[j];
            const int same = (q->resolved == r->resolved) && (strcmp(q->label, r->label) == 0);
            if (!same || ((done != NULL) && done[j])) continue;
            if (done != NULL) done[j] = 1;
            TestLogText(q->text);
            test_fail_written++;
        }
        if (done == NULL) break;
    }
    for (int i = 0; i < test_fail_n; i++) free(test_fail[i].text);
    free(done);
    test_fail_n = 0;
}

// one run: passed or not, and by how much it went past what was allowed (0 when it did not)
static void TestRateRun(TestRate *t, int passed, double excess)
{
    if (!passed) TestFailCapture(t, excess);
    t->runs++;
    if (passed) t->passed++;
    if (!passed && (excess > 0.0))
    {
        t->exc_n++;
        t->exc_sum += excess;
        if (excess > t->exc_max) t->exc_max = excess;
    }
}

static void TestRateForced(TestRate *t)
{
    t->forced++;
}

// whether one more failure detail may be printed for this check; every detail names its case
static int TestRateShow(TestRate *t)
{
    if (test_case_index >= 0) return 1;
    if (t->shown >= TEST_SHOW_MAX) return 0;
    t->shown++;
    return 1;
}

// the position watch, counted: per case once, when it ends; reported per part
static TestRate test_emerg_rate;                // cases with a position to hold; failed: out of position
static long test_emerg_total = 0;               // in this process
static long test_part_watched = 0, test_part_emerg = 0, test_part_outside = 0, test_part_envelope = 0;
static unsigned int test_part_kinds = 0u;
#define TEST_EMERG_LABEL "EMERGENCY - out of position further than physics forced"

static void TestCaseEnd(void)
{
    if (!test_case_accounted && test_w_watched)
    {
        test_case_accounted = 1;
        test_part_watched++;
        if (test_emerg_kinds != 0u)
        {
            test_part_emerg++;
            test_emerg_total++;
            test_part_kinds |= test_emerg_kinds;
        }
        if (test_outside_kinds != 0u) test_part_outside++;
        if (test_envelope_kinds != 0u) test_part_envelope++;
        TestRateRun(&test_emerg_rate, test_emerg_kinds == 0u, test_emerg_worst);       // keeps the journal when it went out
    }
    TestCaseClose();
    for (int i = 0; (test_emerg_rate.id != 0) && (i < test_fail_n); i++)     // its records are named at once: no report line carries them
    {
        TestFailRecord *r = &test_fail[i];
        if ((r->id != test_emerg_rate.id) || r->resolved) continue;
        r->resolved = 1;
        r->failed = test_emerg_rate.runs - test_emerg_rate.passed;
        r->runs = test_emerg_rate.runs;
        snprintf(r->label, sizeof r->label, "%s", TEST_EMERG_LABEL);
    }
}

// the part's verdict on holding position: every case that had a position to hold
static void TestWatchReport(void)
{
    if (test_part_watched > 0)
    {
        char name[64];
        snprintf(name, sizeof name, "position held, part %d", test_part_cur);
        if (test_part_emerg == 0)
        {
            printf("  ok    %-40s %ld/%ld cases never past their target or a limit further than physics forced, never moved while parked\n",
                   name, test_part_watched, test_part_watched);
        }
        else
        {
            printf("  EMERG %-40s %ld of %ld cases OUT OF POSITION further than physics forced:%s%s%s\n", name, test_part_emerg, test_part_watched,
                   ((test_part_kinds & 1u) != 0u) ? " past the target" : "", ((test_part_kinds & 2u) != 0u) ? " past a software limit" : "",
                   ((test_part_kinds & 4u) != 0u) ? " moved while parked" : "");
            for (int i = 0; i < test_fail_n; i++)       // the first one, how it came about
            {
                const TestFailRecord *r = &test_fail[i];
                if ((r->id != test_emerg_rate.id) || (strcmp(r->label, TEST_EMERG_LABEL) != 0)) continue;
                const size_t first = strcspn(r->text, "\n");
                printf("        how it went out - %.*s:\n", (int)first, r->text);
                const char *q = r->text + first + ((r->text[first] == '\n') ? 1 : 0);
                for (int lines = 0; (*q != '\0') && (lines < TEST_FAIL_PRINT_LINES); lines++)
                {
                    const size_t len = strcspn(q, "\n");
                    printf("      %.*s\n", (int)len, q);
                    q += len;
                    if (*q == '\n') q++;
                }
                if (*q != '\0') printf("          ... the rest in the failure log\n");
                break;
            }
        }
        if (test_part_outside > 0)
            printf("  info  %-40s %ld cases out of position within the granularity band (one constant jerk a scan: J dt^2 T / 4)\n", name, test_part_outside);
        if (test_part_envelope > 0)
            printf("  info  %-40s %ld cases out of position past the band outside the envelope (a jerk ramp under 20 scans)\n", name, test_part_envelope);
    }
    test_part_watched = test_part_emerg = test_part_outside = test_part_envelope = 0;
    test_part_kinds = 0u;
}

// a check's own account of a failure: into the case's journal, and printed for its first few
static void TestDetail(TestRate *t, const char *fmt, ...)
{
    char what[TEST_JOURNAL_LINE];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    TestNote("the check says: %s", what);
    if (TestRateShow(t)) printf("        [case %s] %s\n", test_case_id, what);
}

static void TestRateAdd(TestRate *sum, const TestRate *t)
{
    TestCaseClose();
    if (t->id != 0)     // the failures it kept go with it, to be named when the sum reports
    {
        if (sum->id == 0) sum->id = ++test_rate_ids;
        for (int i = 0; i < test_fail_n; i++)
        {
            if ((test_fail[i].id == t->id) && !test_fail[i].resolved) test_fail[i].id = sum->id;
        }
    }
    sum->runs += t->runs;
    sum->passed += t->passed;
    sum->forced += t->forced;
    sum->known += t->known;
    sum->exc_n += t->exc_n;
    sum->exc_sum += t->exc_sum;
    if (t->exc_max > sum->exc_max) sum->exc_max = t->exc_max;
}

// against the baseline line: worse, better, or neither (see above). an info line the baseline never
// saw fail is given the benefit of one failure per baseline run: a rare event is no regression
static void TestCompare(const TestRate *t, const TestBaseline *b, int must, int *worse, int *better)
{
    *worse = *better = 0;
    if (b == NULL) return;
    if (test_exact)
    {
        const double was = (b->runs > 0) ? ((double)b->passed / (double)b->runs) : 1.0;
        const double now = (t->runs > 0) ? ((double)t->passed / (double)t->runs) : 1.0;
        *worse = (now < was) || (t->exc_max > ((b->exc_max * (1.0 + 1e-9)) + 1e-15));
        *better = !*worse && ((now > was) || (t->exc_max < (b->exc_max * (1.0 - 1e-9))));
        return;
    }
    const long fails = t->runs - t->passed;
    double rate = (b->runs > 0) ? ((double)(b->runs - b->passed) / (double)b->runs) : 0.0;
    if ((rate == 0.0) && !must && (b->runs > 0)) rate = 1.0 / (double)b->runs;
    const double expected = rate * (double)t->runs;
    const double spread = (4.0 * sqrt(expected)) + 3.0;
    if (rate == 0.0) *worse = (fails > 0);
    else *worse = ((double)fails > (expected + spread));
    *better = !*worse && (rate > 0.0) && ((double)fails < (expected - spread));
}

// "ok/FAIL  name: passed/runs unit (rate) what; excess max .. avg .. unit_exc (n runs)[; forced n]".
// must == 0 reports as info: a known defect or a granularity regime, counted but not failed
static void TestRateReport(const char *name, const char *unit, const char *what, const char *unit_exc, const TestRate *t, int must)
{
    const double rate = (t->runs > 0) ? (100.0 * (double)t->passed / (double)t->runs) : 100.0;
    const double avg = (t->exc_n > 0) ? (t->exc_sum / (double)t->exc_n) : 0.0;
    const int ok = (t->passed == t->runs);
    char extra[128] = "";
    int at = 0;

    if (t->forced > 0) at += snprintf(extra + at, sizeof extra - (size_t)at, "; forced %ld", t->forced);
    if (t->known > 0) at += snprintf(extra + at, sizeof extra - (size_t)at, "; granularity %ld", t->known);

    TestCaseClose();
    char key[160];
    snprintf(key, sizeof key, "%s | %s", name, unit_exc);
    const TestBaseline *b = TestBaselineFind(key);
    int worse, better;
    TestCompare(t, b, must, &worse, &better);
    if (worse) snprintf(extra + at, sizeof extra - (size_t)at, "; baseline %ld/%ld max %.3g", b->passed, b->runs, b->exc_max);
    if (test_seen_n < TEST_BASELINE_MAX)
    {
        TestBaseline *r = &test_seen[test_seen_n++];
        snprintf(r->key, sizeof r->key, "%s", key);
        r->passed = t->passed;
        r->runs = t->runs;
        r->exc_max = t->exc_max;
    }

    const char *tag;
    if (worse) { tag = "WORSE"; test_worse++; test_failures++; }
    else if (must && !ok && (b != NULL)) { tag = "KNOWN"; test_known++; test_failures++; }
    else if (must && !ok) { tag = "FAIL "; test_new++; test_failures++; }
    else if (!must) { tag = "info "; }
    else { tag = "ok   "; }
    if (better) test_better++;

    printf("  %s %-40s %ld/%ld %s passed (%.2f %%)%s%s; excess max %.3g avg %.3g %s over %ld%s%s\n",
           tag, name, t->passed, t->runs, unit, rate, (what[0] != '\0') ? " " : "", what,
           t->exc_max, avg, unit_exc, t->exc_n, extra, better ? "; BETTER than the baseline" : "");

    // the cases it failed get its name; the first one is printed here when the check had to pass
    int printed = 0;
    for (int i = 0; (t->id != 0) && (i < test_fail_n); i++)
    {
        TestFailRecord *r = &test_fail[i];
        if ((r->id != t->id) || r->resolved) continue;
        r->resolved = 1;
        r->failed = t->runs - t->passed;
        r->runs = t->runs;
        snprintf(r->label, sizeof r->label, "%s", name);
        if ((must || (test_case_index >= 0)) && (!printed || (test_case_index >= 0)))
        {
            printed = 1;
            const size_t first = strcspn(r->text, "\n");
            printf("        how it failed - %.*s:\n", (int)first, r->text);
            const char *p = r->text + first + ((r->text[first] == '\n') ? 1 : 0);
            for (int lines = 0; (*p != '\0') && (lines < TEST_FAIL_PRINT_LINES); lines++)
            {
                const size_t len = strcspn(p, "\n");
                printf("      %.*s\n", (int)len, p);
                p += len;
                if (*p == '\n') p++;
            }
            if (*p != '\0') printf("          ... the rest in the failure log\n");
        }
    }
}

// the per-scan rules, judged per run: jerk (|jerk| over JerkApplicable, JerkApplicable over the jerk
// the scan came in with or over every jerk the move was given), acceleration (over its parameter and
// not coming back at full jerk), velocity (the settling velocity grown above MaxVelocity), kinematics
// (the state does not follow the jerk handed out) and status (an output not as the contract says)
typedef struct
{
    TestRate jerk;
    TestRate acc;
    TestRate vel;
    TestRate kin;
    TestRate status;
    long nan_runs;
} TestRuleRates;

static int TestRulesJudge(TestRuleRates *t, const TestRules *m)
{
    const int jerk_ok = (m->jerk_over == 0) && (m->raised_beyond == 0) && (m->cap_over == 0);
    const int acc_ok = (m->acc_over == 0) && (m->acc_slow_return == 0);
    const int vel_ok = (m->vel_grow == 0);
    const int kin_ok = (m->kin_bad == 0);
    const int status_ok = (m->status_bad == 0);

    TestRateRun(&t->jerk, jerk_ok, fmax(fmax(m->worst_jerk, m->worst_cap), (m->raised_beyond > 0) ? (m->worst_beyond - 1.0) : 0.0));
    TestRateRun(&t->acc, acc_ok, m->worst_acc);
    TestRateRun(&t->vel, vel_ok, m->worst_vel_grow);
    TestRateRun(&t->kin, kin_ok, m->worst_kin);
    TestRateRun(&t->status, status_ok, (double)m->status_bad);
    return jerk_ok && acc_ok && vel_ok && kin_ok && status_ok;
}

static void TestRuleRatesAdd(TestRuleRates *sum, const TestRuleRates *t)
{
    TestRateAdd(&sum->jerk, &t->jerk);
    TestRateAdd(&sum->acc, &t->acc);
    TestRateAdd(&sum->vel, &t->vel);
    TestRateAdd(&sum->kin, &t->kin);
    TestRateAdd(&sum->status, &t->status);
    sum->nan_runs += t->nan_runs;
}

// the five rule lines, then what is counted but not judged: raw |v|, growth with a ramp under one
// scan (granularity), how often and how far the jerk was raised, the largest velocity step a park
// took. vel_must 0 reports the velocity rule as info: a regime where it is granularity by design
static void TestRuleRatesReportVel(const char *name, const char *unit, const TestRuleRates *t, const TestRules *total, int vel_must)
{
    char line[96];
    snprintf(line, sizeof line, "%s jerk", name);
    TestRateReport(line, unit, "with |jerk| <= JerkApplicable <= the jerk it had", "x param", &t->jerk, 1);
    snprintf(line, sizeof line, "%s acceleration", name);
    TestRateReport(line, unit, "inside the acceleration parameters", "x param", &t->acc, 1);
    snprintf(line, sizeof line, "%s velocity", name);
    TestRateReport(line, unit, "with no settling velocity grown above MaxVelocity", "x param", &t->vel, vel_must);
    snprintf(line, sizeof line, "%s kinematics", name);
    TestRateReport(line, unit, "with the state following the jerk on every scan", "rel", &t->kin, 1);
    snprintf(line, sizeof line, "%s status", name);
    TestRateReport(line, unit, "with every output as the contract says", "scans", &t->status, 1);
    for (int i = 0; i < test_examples_n; i++) printf("        %s\n", test_examples[i]);
    test_examples_n = 0;
    if (t->nan_runs > 0)
    {
        test_failures++;
        test_new++;
        printf("  FAIL  %-40s NaN in %ld %s\n", name, t->nan_runs, unit);
    }
    TEST_INFO("%-40s %ld scans; |v| up to %.4g x MaxVelocity (MaxVelocity lowered forces it); grown with a ramp under one scan %ld scans; jerk raised in %ld scans, up to %.3g x; %ld parks, velocity step up to %.3g",
              name, total->scans, total->worst_vel, total->vel_grow_short, total->jerk_raised, total->worst_raise, total->parks, total->worst_park_dv);
}

static void TestRuleRatesReport(const char *name, const char *unit, const TestRuleRates *t, const TestRules *total)
{
    TestRuleRatesReportVel(name, unit, t, total, 1);
}

// 0 passed; 1 failed on known defects only; 2 a regression or a failure the baseline does not know;
// bit 4 on top: an EMERGENCY, a case out of position further than physics forced
static int TestDone(void)
{
    TestCaseEnd();
    TestWatchReport();
    const int code = ((test_failures == 0) ? 0 : (((test_worse > 0) || (test_new > 0)) ? 2 : 1)) | ((test_emerg_total > 0) ? 4 : 0);
    TestJournalFlush();         // the last part's failures
    if (test_fail_log != NULL)
    {
        if (test_fail_written == 0) fprintf(test_fail_log, "\nno check failed\n");
        fclose(test_fail_log);
        test_fail_log = NULL;
        if (test_fail_written > 0) printf("%s: how every failure came about (%ld cases): %s\n", test_name, test_fail_written, test_fail_path);
    }

    if (test_part_sel == -2)        // --parts: only how many there are
    {
        printf("@parts %d\n", test_part_n);
        return 0;
    }
    if (test_runner)        // the runner collects the results of every part and writes the baseline itself
    {
        for (int i = 0; i < test_seen_n; i++) printf("@seen %ld %ld %.17g %s\n", test_seen[i].passed, test_seen[i].runs, test_seen[i].exc_max, test_seen[i].key);
        printf("@result %d %d %d %d %d %d %ld\n", code, test_known, test_worse, test_new, test_better, test_failures, test_emerg_total);
        return code;
    }
    if (test_record)
    {
        char path[512];
        TestBaselinePath(path, sizeof path);
        const int whole = (test_part_sel == -1) && (test_case_index < 0)
                          && (test_trials == (test_full ? TEST_FULL_TRIALS : TEST_QUICK_TRIALS)) && (test_full || test_exact);
        FILE *f = whole ? fopen(path, "w") : NULL;
        if (f != NULL)
        {
            for (int i = 0; i < test_seen_n; i++) fprintf(f, "%ld %ld %.17g %s\n", test_seen[i].passed, test_seen[i].runs, test_seen[i].exc_max, test_seen[i].key);
            fclose(f);
            printf("%s: baseline recorded, %d checks, %s\n", test_name, test_seen_n, path);
        }
        else
        {
            printf("%s: baseline NOT recorded (%s)\n", test_name, whole ? path : "only a whole run of the mode's own cases is recorded");
        }
    }
    if (test_case_index >= 0)       // one case rerun: no baseline to tell known from new
    {
        const int ok = (test_failures == 0) && (test_emerg_total == 0);
        printf("%s: case %d:%d:%ld %s%s\n", test_name, test_part_sel, test_case_sub, test_case_index, ok ? "passed every check" : "failed, how is printed above",
               (test_emerg_total > 0) ? " - !!! EMERGENCY: out of position further than physics forced" : "");
        return (ok ? 0 : 1) | ((test_emerg_total > 0) ? 4 : 0);
    }
    if (test_emerg_total > 0) printf("%s: !!! EMERGENCY: %ld cases went out of position further than physics forced (exit code bit 4)\n", test_name, test_emerg_total);
    printf("%s: %s (known %d, worse %d, new %d, better %d)\n", test_name,
           ((code & 3) == 0) ? "PASSED" : (((code & 3) == 1) ? "FAILED on known defects" : "FAILED - REGRESSION OR NEW FAILURE"),
           test_known, test_worse, test_new, test_better);
    return code;
}

#endif
