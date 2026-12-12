// software limits: an axis never goes further past a limit than its hardest stop already carries it,
// an axis outside a limit drives back to it whatever it is told, and it comes to rest there.
//   behind    the limit is moved behind the axis, which is left outside it (at 900, limit 800), and
//             handed every kind of command: a target beyond, a target between, a target where it
//             stands, a target inside, a jog outwards, a jog of 0, a jog inwards
//   jog       a jog into the limit, and the jog changed on the way: while cruising, as it starts
//             braking for the limit, late in that brake, or standing at it
//   turn      an axis running away from the limit and braking hard, so it turns round with an
//             acceleration still on, told to go to the limit (jog or a target beyond)
//   ahead     the limit moved ahead of a running axis: inside its hardest stop (forced past) or beyond
// expected end: at the limit and standing (a target outside or a jog outwards: InPosition stays 0),
// parked on a target inside, running inwards at the jog, or - a jog of 0 from outside - back inside
// and standing. never InPosition while outside. standing is standing: parked, jerk and acceleration 0
// (a jog at its limit used to hunt there, flipping the jerk every scan, inside both windows)
// every case runs on both sides, the positive limit and its mirror on the negative one
#include "test_util.h"

enum { END_AT_LIMIT, END_AT_TARGET, END_MOVING_IN, END_STANDING_IN };

#define GRANULAR_BAND 1000.0        // a breach up to this many jerk*dt^3 is granularity, see Finish

typedef struct
{
    MotionLimits p;
    MotionState st;
    MotionCommand cmd;
    double dt;
    double side;            // +1: the positive limit is the one under test, -1: the negative one. u = side * x
    double limit_u;         // the limit, in that frame
    double allowed_u;       // furthest out it may get: the limit, or the hardest stop at the change when that is further
    double past;            // furthest beyond allowed_u so far
    int parked_outside, nan;
    TrajectoryStep last;
    TestRules rules;
} Run;

typedef struct
{
    TestRate past;          // not further past a limit than the hardest stop carried it; excess mm, granularity counted apart
    TestRate parked;        // never InPosition outside a limit
    TestRate end;           // ended as expected
    TestRate still;         // standing means standing: no jerk turning over at the end; excess in sign flips
    TestRuleRates rules;
    TestRules total;
} Tally;

static double U(const Run *r)
{
    return r->side * r->st.Position;
}

// a stop at a limit is judged with the same window a stop on a target is: one scan of full jerk
// moves the axis by about jerk*dt^3, below that the end of the move is granularity, not a breach
static double Tol(const Run *r)
{
    return TestPastTol(&r->p);
}

static void SetLimit(Run *r, double limit_u)
{
    r->limit_u = limit_u;
    if (r->side > 0.0) { r->p.PositiveLimit = limit_u; r->p.NegativeLimit = -1e9; }
    else { r->p.NegativeLimit = -limit_u; r->p.PositiveLimit = 1e9; }
}

static void SetPosition(Run *r, double target_u)
{
    r->cmd.Type = MOTION_COMMAND_POSITION;
    r->cmd.Target = r->side * target_u;
}

static void SetJog(Run *r, double vel_u)
{
    r->cmd.Type = MOTION_COMMAND_VELOCITY;
    r->cmd.Target = r->side * vel_u;
}

// how far outwards the hardest stop gets from here, counting the way back out after a turn
static double OutwardReach(const Run *r)
{
    const double v = r->side * r->st.Velocity, a = r->side * r->st.Acceleration;
    const double brake = BrakeDistance(r->st.Velocity, r->st.Acceleration, r->p.MaxDeceleration, r->p.Jerk);

    if ((v > 0.0) || ((v == 0.0) && (a >= 0.0))) return brake;
    const double a_turn_sq = (a * a) - (2.0 * r->p.Jerk * (-v));
    if ((a > 0.0) && (a_turn_sq > 0.0)) return (-brake) + BrakeDistance(0.0, sqrt(a_turn_sq), r->p.MaxDeceleration, r->p.Jerk);
    return -brake;
}

// the limit is what the axis may reach, unless its hardest stop already carries it further
static void Allow(Run *r)
{
    r->allowed_u = fmax(r->limit_u, U(r) + fmax(0.0, OutwardReach(r)));
}

static void Init(Run *r, const MotionLimits *p, double side, double dt)
{
    r->p = *p;
    r->dt = dt;
    r->side = side;
    r->past = 0.0;
    r->parked_outside = 0;
    r->nan = 0;
    r->rules = (TestRules){ 0 };
    r->st = (MotionState){ 0.0, 0.0, 0.0, 0.0 };
    r->last = (TrajectoryStep){ { 0.0, 0.0, 0.0, 0.0 }, 0.0, 0.0, 0, 0 };
}

static int Scan(Run *r)
{
    r->last = TestStep(&r->rules, &r->st, &r->p, &r->cmd, r->dt);
    if (!TestStateFinite(&r->st))
    {
        r->nan = 1;
        return 0;
    }
    const double u = U(r);
    if ((u - r->allowed_u) > r->past) r->past = u - r->allowed_u;
    if (r->last.InPosition && (u > (r->limit_u + Tol(r)))) r->parked_outside = 1;
    return 1;
}

// time it may need from here, generous, then one second watched. a jog runs at its own speed, not
// at MaxVelocity: a slow one used to arrive inside the watched second and fail its end
static double Budget(const Run *r, double dist)
{
    const MotionLimits *p = &r->p;
    const double speed = ((r->cmd.Type == MOTION_COMMAND_VELOCITY) && (r->cmd.Target != 0.0)) ? fmin(p->MaxVelocity, fabs(r->cmd.Target)) : p->MaxVelocity;
    return (dist / speed) + (10.0 * p->MaxVelocity / fmin(p->MaxAcceleration, p->MaxDeceleration))
           + (10.0 * fmax(p->MaxAcceleration, p->MaxDeceleration) / p->Jerk) + (10.0 * fabs(r->st.Acceleration) / p->Jerk) + 2.0;
}

// runs to the end and judges it: nothing past what was allowed, never parked outside, and the end expected
static void Finish(Run *r, Tally *tl, int expect, const char *what)
{
    const double target_u = r->side * r->cmd.Target;
    const double dist = fabs(U(r) - r->limit_u) + ((expect == END_AT_TARGET) ? fabs(target_u - U(r)) : 0.0);
    const long n_run = (long)(Budget(r, dist) / r->dt);
    const long n_watch = (long)(1.0 / r->dt);
    const double win = r->p.InPositionWindow, vwin = r->p.InVelocityWindow, tol = Tol(r);
    int ok = 1;
    long flips = 0;         // jerk sign changes in the watched second: an axis hunting round its goal turns it every scan
    double jerk_prev = 0.0;

    for (long n = 0; (n < n_run) && Scan(r); n++) {}
    for (long n = 0; (n < n_watch) && !r->nan; n++)
    {
        if (!Scan(r)) break;
        const double u = U(r);
        if ((r->last.Jerk * jerk_prev) < 0.0) flips++;
        if (r->last.Jerk != 0.0) jerk_prev = r->last.Jerk;
        if (expect == END_AT_LIMIT)     // standing at the limit, not parked on a target it cannot reach
        {
            if ((u > (r->limit_u + tol)) || (u < (r->limit_u - win)) || (fabs(r->st.Velocity) > vwin) || r->last.InPosition) ok = 0;
        }
        else if (u > (r->limit_u + tol))
        {
            ok = 0;
        }
    }
    if (expect == END_AT_TARGET) ok = ok && r->last.InPosition && (fabs(r->st.Position - r->cmd.Target) <= win);
    if (expect == END_MOVING_IN) ok = ok && r->last.InVelocity && (r->st.Velocity == r->cmd.Target);
    if (expect == END_STANDING_IN) ok = ok && r->last.InVelocity && (r->st.Velocity == 0.0);

    // an end that stands - at a limit, or back inside on a jog of 0 - stands still: parked, the jerk
    // and the acceleration exactly 0. an arrival late in the watched second may turn the jerk a few times
    if ((expect == END_AT_LIMIT) || (expect == END_STANDING_IN))
    {
        const int still = (flips <= 4) && (r->last.Jerk == 0.0) && (r->st.Acceleration == 0.0);
        TestRateRun(&tl->still, still, (double)flips);
    }

    if (r->nan) { tl->rules.nan_runs++; ok = 0; }
    // a breach within GRANULAR_BAND * jerk * dt^3 is scan granularity: measured, every one of them is
    // gone at a 0.1 ms scan (12 .. 109 of that unit at 1 ms); the real ones start at ~2500
    const double band = GRANULAR_BAND * r->p.Jerk * r->dt * r->dt * r->dt;
    const int past_bad = (r->past > fmax(tol, band));
    if ((r->past > tol) && !past_bad) tl->past.known++;
    TestRateRun(&tl->past, !past_bad, r->past);
    TestRateRun(&tl->parked, !r->parked_outside, 0.0);
    TestRateRun(&tl->end, ok, 0.0);
    TestRulesJudge(&tl->rules, &r->rules);
    TestRulesAdd(&tl->total, &r->rules);

    if ((past_bad || r->parked_outside || !ok))
    {
        TestDetail(&tl->end, "%s, side %+.0f: v %.4g a %.4g d %.4g j %.4g | limit %.6g, ended at %.6g v %.4g a %.4g, past %.4g, parked outside %d, InPosition %d InVelocity %d, jerk flips %ld", what, r->side, r->p.MaxVelocity, r->p.MaxAcceleration, r->p.MaxDeceleration, r->p.Jerk,
               r->limit_u, U(r), r->side * r->st.Velocity, r->side * r->st.Acceleration, r->past, r->parked_outside, r->last.InPosition, r->last.InVelocity, flips);
    }
}

static void Report(const char *name, const Tally *tl)
{
    char line[64];
    snprintf(line, sizeof line, "%s past a limit", name);
    TestRateReport(line, "runs", "no further than the hardest stop carried it", "mm", &tl->past, 1);
    snprintf(line, sizeof line, "%s in position", name);
    TestRateReport(line, "runs", "never in position outside a limit", "", &tl->parked, 1);
    snprintf(line, sizeof line, "%s end", name);
    TestRateReport(line, "runs", "ended at the limit, on the target, or jogging inwards", "", &tl->end, 1);
    snprintf(line, sizeof line, "%s still", name);
    TestRateReport(line, "runs", "standing still where they stand: parked, jerk and acceleration 0", "flips", &tl->still, 1);
    TestRuleRatesReport(name, "runs", &tl->rules, &tl->total);
}

static void TallyAdd(Tally *sum, const Tally *tl)
{
    TestRateAdd(&sum->past, &tl->past);
    TestRateAdd(&sum->parked, &tl->parked);
    TestRateAdd(&sum->end, &tl->end);
    TestRateAdd(&sum->still, &tl->still);
    TestRuleRatesAdd(&sum->rules, &tl->rules);
    TestRulesAdd(&sum->total, &tl->total);
}

// a state the parameters allow: its acceleration does not already carry the velocity past MaxVelocity
static MotionState RandomState(const MotionLimits *p)
{
    if (TestUniform() < 0.3) return (MotionState){ 0.0, 0.0, 0.0, 0.0 };
    for (;;)
    {
        const double v = ((2.0 * TestUniform()) - 1.0) * 0.9 * p->MaxVelocity;
        const double a = ((2.0 * TestUniform()) - 1.0) * 0.9 * fmin(p->MaxAcceleration, p->MaxDeceleration);
        const MotionState s = { 0.0, v, a, 0.0 };
        if (TestSettlingVelocity(s, p->Jerk) <= (0.95 * p->MaxVelocity)) return s;
    }
}

static MotionLimits RandomParameters(double dt)
{
    MotionLimits p;
    TestRandomParameters(&p, 0.05, 1.0, 0.03, 0.5);      // jerk ramps of 30 scans and more: the granularity regime is not under test here
    TestWindowFor(&p, dt);
    TestVelocityWindowFor(&p, dt);
    return p;
}

int main(int argc, char **argv)
{
    TestBegin("test_limits", argc, argv);
    TestTitle("software limits (1 ms)");
    const double dt = 1e-3;
    const double SIDES[2] = { 1.0, -1.0 };
    const double total = (7.0 * 2.0 * 60.0) + (4.0 * 7.0 * 2.0 * 10.0) + (2.0 * 2.0 * 150.0) + (2.0 * 2.0 * 150.0);       // the old proportions

    // behind: the limit moved behind the axis, every kind of command
    if (TestPart())
    {
        static const char *CMD[7] = { "target beyond", "target between", "target where it stands", "target inside",
                                      "jog outwards", "jog 0", "jog inwards" };
        Tally all = { 0 };
        const long n_cases = TestShare(60.0, total);
        for (int c = 0; c < 7; c++)
        {
            Tally tl = { 0 };
            for (int sd = 0; sd < 2; sd++)
            for (long i = 0; i < n_cases; i++)
            {
                if (!TestCase((c * 2) + sd, i)) continue;
                const MotionLimits p = RandomParameters(dt);
                Run r;
                Init(&r, &p, SIDES[sd], dt);
                const MotionState s = RandomState(&p);
                r.st = (MotionState){ 0.0, r.side * s.Velocity, r.side * s.Acceleration, 0.0 };
                const double gap = TestLogUniform(1e-3, 2.0) * p.MaxVelocity;      // how far outside it is left
                SetLimit(&r, -gap);
                Allow(&r);

                int expect = END_AT_LIMIT;
                switch (c)
                {
                    case 0: SetPosition(&r, gap + p.MaxVelocity); break;
                    case 1: SetPosition(&r, -0.5 * gap); break;
                    case 2: SetPosition(&r, 0.0); break;
                    case 3: SetPosition(&r, -gap - (TestLogUniform(1e-2, 1.0) * p.MaxVelocity)); expect = END_AT_TARGET; break;
                    case 4: SetJog(&r, 0.5 * p.MaxVelocity); break;
                    case 5: SetJog(&r, 0.0); expect = END_STANDING_IN; break;        // back inside and standing; where inside is not asked
                    default: SetJog(&r, -0.5 * p.MaxVelocity); expect = END_MOVING_IN; break;
                }
                Finish(&r, &tl, expect, CMD[c]);
            }
            char name[64];
            snprintf(name, sizeof name, "behind, %s", CMD[c]);
            TEST_INFO("%-36s %3ld runs: past %ld, in position outside %ld, wrong end %ld", name, tl.end.runs,
                      tl.past.runs - tl.past.passed, tl.parked.runs - tl.parked.passed, tl.end.runs - tl.end.passed);
            TallyAdd(&all, &tl);
        }
        Report("behind:", &all);
    }

    // jog: into the limit, the jog changed on the way
    if (TestPart())
    {
        static const char *WHEN[4] = { "cruising", "as it starts braking", "late in the brake", "standing at the limit" };
        static const char *CMD[7] = { "jog x0.9", "jog x0.5", "jog at MaxVelocity", "jog 0", "jog inwards", "target beyond", "target inside" };
        Tally tl = { 0 };
        int missed = 0;
        const long n_cases = TestShare(10.0, total);
        for (int w = 0; w < 4; w++)
        for (int c = 0; c < 7; c++)
        for (int sd = 0; sd < 2; sd++)
        for (long i = 0; i < n_cases; i++)
        {
            if (!TestCase((((w * 7) + c) * 2) + sd, i)) continue;
            const MotionLimits p = RandomParameters(dt);
            Run r;
            Init(&r, &p, SIDES[sd], dt);
            const double jog = TestLogUniform(0.2, 1.0) * p.MaxVelocity;
            const double room = (BrakeDistance(p.MaxVelocity, 0.0, p.MaxDeceleration, p.Jerk) * TestLogUniform(1.2, 4.0))
                                + (TestLogUniform(0.01, 1.0) * p.MaxVelocity);
            r.st.Position = -r.side * room;
            SetLimit(&r, 0.0);
            Allow(&r);
            SetJog(&r, jog);

            // to the moment, picked from the state
            const long cap = (long)(Budget(&r, room + p.MaxVelocity) / dt);
            int reached = 0;
            for (long n = 0; (n < cap) && Scan(&r); n++)
            {
                const double v = r.side * r.st.Velocity, a = r.side * r.st.Acceleration;
                if (w == 0) reached = (v >= (0.9 * jog)) && (fabs(a) <= (1e-3 * p.MaxAcceleration));
                if (w == 1) reached = (v > 0.0) && (a < 0.0) && (v >= (0.9 * jog));
                if (w == 2) reached = (v > 0.0) && (a < 0.0) && (v <= (0.4 * jog));
                if (w == 3) reached = (fabs(v) <= p.InVelocityWindow) && (U(&r) > -p.InPositionWindow) && (n > 0);
                if (reached) break;
            }
            if (!reached) missed++;
            if (w == 3) for (long n = 0; (n < (long)(0.5 / dt)) && Scan(&r); n++) {}

            int expect = END_AT_LIMIT;
            switch (c)
            {
                case 0: SetJog(&r, 0.9 * jog); break;
                case 1: SetJog(&r, 0.5 * jog); break;
                case 2: SetJog(&r, p.MaxVelocity); break;
                case 3: SetJog(&r, 0.0); expect = END_STANDING_IN; break;
                case 4: SetJog(&r, -0.5 * jog); expect = END_MOVING_IN; break;
                case 5: SetPosition(&r, p.MaxVelocity); break;
                default: SetPosition(&r, U(&r) - (TestLogUniform(0.1, 1.0) * room)); expect = END_AT_TARGET; break;
            }
            char what[96];
            snprintf(what, sizeof what, "jog, %s, %s", WHEN[w], CMD[c]);
            Finish(&r, &tl, expect, what);
        }
        Report("jog:", &tl);
        if (missed > 0) TEST_INFO("jog: the moment was not reached in %d runs (changed when the time ran out)", missed);
    }

    // turn: running away from the limit and braking hard, then sent to it
    if (TestPart())
    {
        Tally tl = { 0 };
        const long n_cases = TestShare(150.0, total);
        for (int c = 0; c < 2; c++)
        for (int sd = 0; sd < 2; sd++)
        for (long i = 0; i < n_cases; i++)
        {
            if (!TestCase((c * 2) + sd, i)) continue;
            const MotionLimits p = RandomParameters(dt);
            Run r;
            Init(&r, &p, SIDES[sd], dt);
            MotionState s;
            for (;;)
            {
                s.Position = 0.0;
                s.Velocity = -TestUniform() * 0.9 * p.MaxVelocity;
                s.Acceleration = TestUniform() * 0.9 * p.MaxDeceleration;
                if (TestSettlingVelocity(s, p.Jerk) <= (0.95 * p.MaxVelocity)) break;
            }
            r.st = (MotionState){ 0.0, r.side * s.Velocity, r.side * s.Acceleration, 0.0 };
            SetLimit(&r, 1e9);
            const double reach = OutwardReach(&r);
            SetLimit(&r, fmax(0.0, reach) + (TestLogUniform(1e-4, 1.0) * p.MaxVelocity));     // the hardest stop short of it: nothing forced
            Allow(&r);
            if (c == 0) SetJog(&r, TestLogUniform(0.2, 1.0) * p.MaxVelocity);
            else SetPosition(&r, r.limit_u + p.MaxVelocity);
            Finish(&r, &tl, END_AT_LIMIT, (c == 0) ? "turn, jog outwards" : "turn, target beyond");
        }
        Report("turn:", &tl);
    }

    // ahead: the limit moved ahead of a running axis
    if (TestPart())
    {
        Tally tl = { 0 };
        int forced = 0;
        const long n_cases = TestShare(150.0, total);
        for (int c = 0; c < 2; c++)
        for (int sd = 0; sd < 2; sd++)
        for (long i = 0; i < n_cases; i++)
        {
            if (!TestCase((c * 2) + sd, i)) continue;
            const MotionLimits p = RandomParameters(dt);
            Run r;
            Init(&r, &p, SIDES[sd], dt);
            SetLimit(&r, 1e9);
            Allow(&r);
            if (c == 0) SetJog(&r, TestLogUniform(0.2, 1.0) * p.MaxVelocity);
            else SetPosition(&r, 1e6);
            const double t_change = TestUniform() * 2.0 * p.MaxVelocity / fmin(p.MaxAcceleration, p.MaxDeceleration);
            for (long n = 0; (n < (long)(t_change / dt)) && Scan(&r); n++) {}

            const double reach = OutwardReach(&r);
            const double k = TestLogUniform(0.2, 3.0);
            SetLimit(&r, U(&r) + (k * reach));
            Allow(&r);
            if (k < 1.0) forced++;
            if (c == 1) SetPosition(&r, r.limit_u + p.MaxVelocity);
            Finish(&r, &tl, END_AT_LIMIT, (k < 1.0) ? "ahead, inside the hardest stop" : "ahead, beyond the hardest stop");
        }
        Report("ahead:", &tl);
        TEST_INFO("ahead: %d of %ld runs had the limit placed inside the hardest stop (allowed past it, up to that stop)", forced, tl.end.runs);
    }

    return TestDone();
}
