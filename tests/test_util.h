#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include "TrajectoryGenerator.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef OTG_BASELINE_DIR
#define OTG_BASELINE_DIR "baseline"     // CMake points it at tests/baseline in the source tree
#endif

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

// motion parameters drawn independently: velocity ramp v/a and jerk ramp a/j each between the bounds (s)
static void TestRandomParameters(MotionLimits *p, double ramp_v_lo, double ramp_v_hi, double ramp_j_lo, double ramp_j_hi)
{
    MotionLimitsInit(p);
    p->MaxVelocity = TestLogUniform(1.0, 1000.0);
    p->MaxAcceleration = p->MaxVelocity / TestLogUniform(ramp_v_lo, ramp_v_hi);
    p->MaxDeceleration = p->MaxVelocity / TestLogUniform(ramp_v_lo, ramp_v_hi);
    p->Jerk = fmax(p->MaxAcceleration, p->MaxDeceleration) / TestLogUniform(ramp_j_lo, ramp_j_hi);
}

// the in position window has to be wider than what one scan of full jerk moves, or the axis hunts
static void TestWindowFor(MotionLimits *p, double dt)
{
    p->InPositionWindow = fmax(1e-4, 10.0 * p->Jerk * dt * dt * dt);
}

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

// the same for the velocity window: one scan of full jerk changes the velocity by jerk*dt^2/2
static void TestVelocityWindowFor(MotionLimits *p, double dt)
{
    p->InVelocityWindow = fmax(1e-3, 10.0 * p->Jerk * dt * dt);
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
// the hardest jerk the core may use: the parameter, or the JerkApplicable the state carries in
static double TestStopReach(const MotionState *st, const MotionLimits *p, double target)
{
    const double jerk = (isfinite(st->JerkApplicable) && (st->JerkApplicable > p->Jerk)) ? st->JerkApplicable : p->Jerk;
    const double sgn = (target >= st->Position) ? 1.0 : -1.0;
    const double v = sgn * st->Velocity, a = sgn * st->Acceleration;
    const double brake = BrakeDistance(st->Velocity, st->Acceleration, p->MaxDeceleration, jerk);

    if ((v > 0.0) || ((v == 0.0) && (a >= 0.0))) return brake;      // moving, or about to move, towards it
    const double a_turn_sq = (a * a) - (2.0 * jerk * (-v));
    if ((a > 0.0) && (a_turn_sq > 0.0)) return (-brake) + BrakeDistance(0.0, sqrt(a_turn_sq), p->MaxDeceleration, jerk);
    return -brake;
}

// rules every scan has to keep, against the motion parameters in force on that scan
typedef struct
{
    long scans;
    long jerk_over;             // |jerk| above the jerk parameter
    long acc_over;              // acceleration above its parameter and not coming back
    long acc_slow_return;       // above its parameter, coming back, but slower than full jerk
    long zero_crossings;        // known open item: counted, not judged
    long vel_grow;              // settling velocity above MaxVelocity and still growing, jerk ramp one scan or longer
    long vel_grow_short;        // the same with a jerk ramp under one scan: known granularity, counted, not judged
    long jerk_raised;           // scans solved on a JerkApplicable above the jerk parameter
    long raised_beyond;         // ... above every jerk parameter this move was ever given
    double jerk_move_max;       // largest jerk parameter in force since TestNewMove
    double worst_raise;         // JerkApplicable / jerk parameter
    double worst_beyond;        // JerkApplicable / jerk_move_max
    double worst_jerk;          // relative excess
    double worst_acc;
    double worst_vel_grow;      // relative excess of the settling velocity over MaxVelocity where it grew
    double worst_vel;           // |v| / MaxVelocity, whatever the cause
} TestRules;

// where the velocity settles once the acceleration is nulled at full jerk. a full-jerk brake keeps it
// exactly constant, so above MaxVelocity it may only shrink - if it grows the core chose to let it
static double TestSettlingVelocity(MotionState s, double jerk)
{
    return fabs(s.Velocity + ((s.Acceleration * fabs(s.Acceleration)) / (2.0 * jerk)));
}

static void TestRulesAdd(TestRules *sum, const TestRules *r)
{
    sum->scans += r->scans;
    sum->jerk_over += r->jerk_over;
    sum->acc_over += r->acc_over;
    sum->acc_slow_return += r->acc_slow_return;
    sum->zero_crossings += r->zero_crossings;
    sum->vel_grow += r->vel_grow;
    sum->vel_grow_short += r->vel_grow_short;
    sum->jerk_raised += r->jerk_raised;
    sum->raised_beyond += r->raised_beyond;
    sum->worst_raise = fmax(sum->worst_raise, r->worst_raise);
    sum->worst_beyond = fmax(sum->worst_beyond, r->worst_beyond);
    sum->worst_jerk = fmax(sum->worst_jerk, r->worst_jerk);
    sum->worst_acc = fmax(sum->worst_acc, r->worst_acc);
    sum->worst_vel_grow = fmax(sum->worst_vel_grow, r->worst_vel_grow);
    sum->worst_vel = fmax(sum->worst_vel, r->worst_vel);
}

// a new move starts: the largest jerk it was ever given starts again
static void TestNewMove(TestRules *r)
{
    r->jerk_move_max = 0.0;
}

// the jerk is judged against State.JerkApplicable, the bound the core reports it solved the scan
// with; how far that bound was raised above the parameter is counted separately, and so is a raise
// above every jerk the move was ever given - the core is meant to keep an old jerk, not invent one
static void TestCheckScan(TestRules *r, const MotionLimits *p, MotionState s0, const TrajectoryStep *step, double dt)
{
    const MotionState s1 = step->State;
    const double jerk = step->Jerk;
    const double jerk_app = step->State.JerkApplicable;
    r->scans++;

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
    }

    const double ej = (fabs(jerk) / jerk_app) - 1.0;
    if (ej > 1e-9)
    {
        r->jerk_over++;
        if (ej > r->worst_jerk) r->worst_jerk = ej;
    }

    const double v_max = (p->MaxVelocity > 0.0) ? p->MaxVelocity : p->InVelocityWindow;     // a feed hold (0) is judged on the core's own resolution
    const double v_ratio = fabs(s1.Velocity) / v_max;
    if (v_ratio > r->worst_vel) r->worst_vel = v_ratio;

    const double settle0 = TestSettlingVelocity(s0, jerk_app);       // nulled on the jerk the scan was solved with
    const double settle1 = TestSettlingVelocity(s1, jerk_app);
    const double ev = (settle1 / v_max) - 1.0;
    if ((ev > 1e-6) && (settle1 > (settle0 * (1.0 + 1e-9))))
    {
        const double ramp_scans = fmin(p->MaxAcceleration, p->MaxDeceleration) / (jerk_app * dt);      // a raised jerk makes the ramp shorter too
        if (ramp_scans < 1.0)
        {
            r->vel_grow_short++;
        }
        else
        {
            r->vel_grow++;
            if (ev > r->worst_vel_grow) r->worst_vel_grow = ev;
        }
    }

    if ((s0.Velocity * s1.Velocity) < 0.0)
    {
        r->zero_crossings++;        // the speed shrinks then grows inside one scan, which limit applies is ambiguous
        return;
    }

    const double lim = (((s1.Acceleration * s0.Velocity) > 0.0) || (s0.Velocity == 0.0)) ? p->MaxAcceleration : p->MaxDeceleration;
    const double a0 = fabs(s0.Acceleration);
    const double a1 = fabs(s1.Acceleration);

    if (a1 > (lim * (1.0 + 1e-9)))
    {
        if (a1 > (a0 * (1.0 + 1e-12)))
        {
            r->acc_over++;
            if (((a1 / lim) - 1.0) > r->worst_acc) r->worst_acc = (a1 / lim) - 1.0;
        }
        else if (a1 > ((fmax(lim, a0 - (p->Jerk * dt)) * (1.0 + 1e-9)) + 1e-12))
        {
            r->acc_slow_return++;
        }
    }
}

static int test_failures = 0;

// the baseline: every check's last accepted result, tests/baseline/<test>.txt, one line each -
// "passed runs exc_max key". a check is compared with its line: worse is a regression and fails
// whatever the check is (an info line included); not worse but still failing is a known defect -
// it fails too (decided, user: ctest stays red until the core is fixed) and is told apart.
// OTG_RECORD_BASELINE=1 in the environment writes the results of the run as the new baseline
#define TEST_BASELINE_MAX 512

typedef struct
{
    char key[160];
    long passed, runs;
    double exc_max;
} TestBaseline;

static const char *test_name = "";
static TestBaseline test_base[TEST_BASELINE_MAX];
static int test_base_n = 0;
static TestBaseline test_seen[TEST_BASELINE_MAX];
static int test_seen_n = 0;
static int test_known = 0, test_worse = 0, test_better = 0, test_new = 0;

static void TestBaselinePath(char *path, size_t size)
{
    snprintf(path, size, "%s/%s.txt", OTG_BASELINE_DIR, test_name);
}

// names the test and loads its baseline; every test calls it first
static void TestBegin(const char *name)
{
    char path[512];
    char line[256];
    test_name = name;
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

static const TestBaseline *TestBaselineFind(const char *key)
{
    for (int i = 0; i < test_base_n; i++)
    {
        if (strcmp(test_base[i].key, key) == 0) return &test_base[i];
    }
    return NULL;
}

#define TEST_EXPECT(cond, ...) \
    do { if (!(cond)) { test_failures++; printf("  FAIL  "); printf(__VA_ARGS__); printf("\n"); } \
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
} TestRate;

#define TEST_SHOW_MAX 3     // failure details printed per check

// one run: passed or not, and by how much it went past what was allowed (0 when it did not)
static void TestRateRun(TestRate *t, int passed, double excess)
{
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

// whether one more failure detail may be printed for this check
static int TestRateShow(TestRate *t)
{
    if (t->shown >= TEST_SHOW_MAX) return 0;
    t->shown++;
    return 1;
}

static void TestRateAdd(TestRate *sum, const TestRate *t)
{
    sum->runs += t->runs;
    sum->passed += t->passed;
    sum->forced += t->forced;
    sum->known += t->known;
    sum->exc_n += t->exc_n;
    sum->exc_sum += t->exc_sum;
    if (t->exc_max > sum->exc_max) sum->exc_max = t->exc_max;
}

// "ok/FAIL  name: passed/runs unit (rate) what; excess max .. avg .. unit_exc (n runs)[; forced n]".
// must == 0 reports as info: a known defect or a granularity regime, counted but not failed
static void TestRateReport(const char *name, const char *unit, const char *what, const char *unit_exc, const TestRate *t, int must)
{
    const double rate = (t->runs > 0) ? (100.0 * (double)t->passed / (double)t->runs) : 100.0;
    const double avg = (t->exc_n > 0) ? (t->exc_sum / (double)t->exc_n) : 0.0;
    const int ok = (t->passed == t->runs);
    char extra[96] = "";
    int at = 0;

    if (t->forced > 0) at += snprintf(extra + at, sizeof extra - (size_t)at, "; forced %ld", t->forced);
    if (t->known > 0) at += snprintf(extra + at, sizeof extra - (size_t)at, "; granularity %ld", t->known);

    // against the baseline: a lower pass rate or a larger worst excess is worse
    char key[160];
    snprintf(key, sizeof key, "%s | %s", name, unit_exc);
    const TestBaseline *b = TestBaselineFind(key);
    int worse = 0, better = 0;
    if (b != NULL)
    {
        const double was = (b->runs > 0) ? ((double)b->passed / (double)b->runs) : 1.0;
        const double now = (t->runs > 0) ? ((double)t->passed / (double)t->runs) : 1.0;
        worse = (now < was) || (t->exc_max > ((b->exc_max * (1.0 + 1e-9)) + 1e-15));
        better = !worse && ((now > was) || (t->exc_max < (b->exc_max * (1.0 - 1e-9))));
        if (worse) snprintf(extra + at, sizeof extra - (size_t)at, "; baseline %ld/%ld max %.3g", b->passed, b->runs, b->exc_max);
    }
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
}

// the per-scan rules, judged per run: jerk (|jerk| over JerkApplicable, or JerkApplicable over every
// jerk the move was given), acceleration (over its parameter and not coming back at full jerk) and
// velocity (the settling velocity grown above MaxVelocity). excesses are relative to the parameter
typedef struct
{
    TestRate jerk;
    TestRate acc;
    TestRate vel;
    long nan_runs;
} TestRuleRates;

static int TestRulesJudge(TestRuleRates *t, const TestRules *m)
{
    const int jerk_ok = (m->jerk_over == 0) && (m->raised_beyond == 0);
    const int acc_ok = (m->acc_over == 0) && (m->acc_slow_return == 0);
    const int vel_ok = (m->vel_grow == 0);

    TestRateRun(&t->jerk, jerk_ok, fmax(m->worst_jerk, (m->raised_beyond > 0) ? (m->worst_beyond - 1.0) : 0.0));
    TestRateRun(&t->acc, acc_ok, m->worst_acc);
    TestRateRun(&t->vel, vel_ok, m->worst_vel_grow);
    return jerk_ok && acc_ok && vel_ok;
}

static void TestRuleRatesAdd(TestRuleRates *sum, const TestRuleRates *t)
{
    TestRateAdd(&sum->jerk, &t->jerk);
    TestRateAdd(&sum->acc, &t->acc);
    TestRateAdd(&sum->vel, &t->vel);
    sum->nan_runs += t->nan_runs;
}

// the three rule lines, then what is counted but not judged: raw |v|, growth with a ramp under one
// scan (granularity), how often and how far the jerk was raised
static void TestRuleRatesReport(const char *name, const char *unit, const TestRuleRates *t, const TestRules *total)
{
    char line[96];
    snprintf(line, sizeof line, "%s jerk", name);
    TestRateReport(line, unit, "with |jerk| <= JerkApplicable <= a jerk it was given", "x param", &t->jerk, 1);
    snprintf(line, sizeof line, "%s acceleration", name);
    TestRateReport(line, unit, "inside the acceleration parameters", "x param", &t->acc, 1);
    snprintf(line, sizeof line, "%s velocity", name);
    TestRateReport(line, unit, "with no settling velocity grown above MaxVelocity", "x param", &t->vel, 1);
    if (t->nan_runs > 0)
    {
        test_failures++;
        printf("  FAIL  %-40s NaN in %ld %s\n", name, t->nan_runs, unit);
    }
    TEST_INFO("%-40s |v| up to %.4g x MaxVelocity (MaxVelocity lowered forces it); grown with a ramp under one scan %ld scans; jerk raised in %ld scans, up to %.3g x",
              name, total->worst_vel, total->vel_grow_short, total->jerk_raised, total->worst_raise);
}

// 0 passed; 1 failed on known defects only; 2 failed on a regression or a failure the baseline does not know
static int TestDone(const char *name)
{
    const int code = (test_failures == 0) ? 0 : (((test_worse > 0) || (test_new > 0)) ? 2 : 1);
    const char *rec = getenv("OTG_RECORD_BASELINE");

    if ((rec != NULL) && (rec[0] == '1'))
    {
        char path[512];
        TestBaselinePath(path, sizeof path);
        FILE *f = fopen(path, "w");
        if (f != NULL)
        {
            for (int i = 0; i < test_seen_n; i++) fprintf(f, "%ld %ld %.17g %s\n", test_seen[i].passed, test_seen[i].runs, test_seen[i].exc_max, test_seen[i].key);
            fclose(f);
            printf("%s: baseline recorded, %d checks, %s\n", name, test_seen_n, path);
        }
        else
        {
            printf("%s: could not write the baseline %s\n", name, path);
        }
    }
    printf("%s: %s (known %d, worse %d, new %d, better %d)\n", name,
           (code == 0) ? "PASSED" : ((code == 1) ? "FAILED on known defects" : "FAILED - REGRESSION OR NEW FAILURE"),
           test_known, test_worse, test_new, test_better);
    return code;
}

#endif
