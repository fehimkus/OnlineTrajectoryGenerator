// the float filter (src/TrajectoryFilter.h) may not change a bit of what the core hands out. it is only on by
// itself on a cpu whose fpu is single precision, so here a second copy of the core is built with it forced
// on and held against the library: whole scans bit for bit, single questions of the jerk search answer for
// answer, and the bounds it stands on - a brake distance, its slopes - against the double they stand for.
// ordinary moves hardly ever get near where it could go wrong: the states here are put right on the boundaries,
// the target where some jerk of the scan ends it or where its stop does, the acceleration on
// max_dec, the velocity on the edge of over braking
#if !defined(OTG_FLOAT_FILTER)
#define OTG_FLOAT_FILTER 1
#endif
#define GenerateTrajectory FilteredTrajectory
#define BrakeDistance(v, a, d, j) FilteredBrakeDistance(v, a, d, j)       // the function only, a field has the same name
#define MotionConstraintsInit FilteredConstraintsInit
#include "../src/TrajectoryGenerator.c"
#undef GenerateTrajectory
#undef BrakeDistance
#undef MotionConstraintsInit

// the library's own
void MotionConstraintsInit(MotionConstraints *limits);
double BrakeDistance(double cur_vel, double cur_acc, double max_dec, double jerk);
TrajectoryStep GenerateTrajectory(const MotionState *MOTION_RESTRICT state, const MotionConstraints *MOTION_RESTRICT limits,
                                  const MotionCommand *MOTION_RESTRICT command, double deltaTime);

#include "test_util.h"

#define STATES 2000             // states per case

// a factor on a boundary: exactly on it, a few ulp or a random small part off, or anywhere around
static double Near(void)
{
    switch (TestIndex(5))
    {
        case 0: return 1.0;
        case 1: return 1.0 + (TestSign() * TestLogUniform(1e-16, 1e-1));
        case 2: return 1.0 + (TestSign() * TestLogUniform(1e-9, 1e-5));
        case 3: return 1.0 + (TestSign() * (double)TestIndex(4) * ldexp(1.0, -52));
        default: return 0.5 + TestUniform();
    }
}

// how far towards +x the stop of JerkHolds gets from (v, a): the brake, and the way back after a turn
static double Reach(double v, double a, double dec, double jerk)
{
    double reach = BrakeDistance(v, a, dec, jerk);

    if (v >= 0.0) return reach;
    const double acc_turn_sq = (a * a) - ((2.0 * jerk) * (-v));
    reach = -reach;
    if ((a > 0.0) && (acc_turn_sq > 0.0)) reach += BrakeDistance(0.0, sqrt(acc_turn_sq), dec, jerk);
    return reach;
}

typedef struct
{
    MotionState st;
    MotionConstraints p;
    MotionCommand cmd;
    double dt, jerk, dec;       // the pair the last scan ran on
    double dir, vel, acc, diff; // the same in the direction frame, and the way to the target
} Edge;

static Edge DrawEdge(void)
{
    Edge e;
    memset(&e, 0, sizeof e);
    MotionConstraintsInit(&e.p);
    e.dt = TestIndex(3) ? 1e-3 : TestLogUniform(1e-5, 1e-1);
    e.jerk = TestIndex(3) ? TestLogUniform(10.0, 1e6) : TestLogUniform(1e-3, 1e9);
    e.dec = e.jerk * (TestLogUniform(0.05, 1e4) * e.dt);
    e.p.Jerk = e.jerk * (TestIndex(4) ? 1.0 : TestLogUniform(0.001, 1.0));
    e.p.MaxDeceleration = e.dec * (TestIndex(4) ? 1.0 : TestLogUniform(0.001, 1.0));
    e.p.MaxAcceleration = e.dec * TestLogUniform(0.1, 10.0);
    e.st.JerkApplicable = TestIndex(2) ? 0.0 : e.jerk;
    e.st.DecelerationApplicable = TestIndex(2) ? 0.0 : e.dec;
    const double jerk = fmax(e.p.Jerk, e.st.JerkApplicable);
    const double dec = fmax(e.p.MaxDeceleration, e.st.DecelerationApplicable);
    e.jerk = jerk;
    e.dec = dec;

    double a, v;
    switch (TestIndex(8))
    {
        case 0: a = 0.0; break;
        case 1: case 2: a = dec * Near(); break;
        case 3: a = e.p.MaxAcceleration * Near(); break;
        case 4: a = jerk * e.dt * 3.0 * TestUniform(); break;
        case 5: a = dec * TestLogUniform(1e-9, 3.0); break;
        default: a = dec * TestUniform(); break;
    }
    a *= TestSign();
    const double vel_null = (a * a) / (2.0 * jerk), vel_switch = (dec * dec) / jerk;
    switch (TestIndex(8))
    {
        case 0: v = 0.0; break;
        case 1: case 2: v = vel_null * Near(); break;
        case 3: v = vel_switch * Near(); break;
        case 4: v = fabs((vel_switch * Near()) - vel_null); break;
        case 5: v = fabs(a) * e.dt * 2.0 * TestUniform(); break;
        case 6: v = jerk * e.dt * e.dt * TestLogUniform(1e-6, 10.0); break;
        default: v = vel_switch * TestLogUniform(1e-4, 1e4); break;
    }
    v *= TestSign();
    e.st.Velocity = v;
    e.st.Acceleration = a;
    e.st.Position = TestIndex(2) ? 0.0 : TestSign() * TestLogUniform(1e-6, 1e6);
    e.p.MaxVelocity = TestIndex(2) ? ((fabs(v) * TestLogUniform(1.0, 100.0)) + (jerk * e.dt * e.dt)) : ((fabs(v + ((a * fabs(a)) / (2.0 * jerk))) * Near()) + 1e-12);
    if (!TestIndex(50)) e.p.MaxVelocity = 0.0;
    if (TestIndex(2)) e.p.InPositionWindow = jerk * e.dt * e.dt * e.dt * TestLogUniform(1e-6, 2.0);
    if (TestIndex(2)) e.p.InVelocityWindow = jerk * e.dt * e.dt * TestLogUniform(1e-3, 2.0);

    // a jerk this scan could have, and the target where it ends then, or where its stop does
    e.dir = TestSign();
    e.vel = v * e.dir;
    e.acc = a * e.dir;
    double j = jerk * (TestIndex(4) ? ((2.0 * TestUniform()) - 1.0) : TestSign());
    if (!TestIndex(3)) j = dmax(-jerk, dmin(jerk, ((TestSign() * (TestIndex(2) ? dec : e.p.MaxAcceleration)) - e.acc) / e.dt));
    const double acc_end = e.acc + (j * e.dt);
    const double vel_end = e.vel + (e.acc * e.dt) + (0.5 * j * e.dt * e.dt);
    const double pos_end = (e.vel * e.dt) + (0.5 * e.acc * e.dt * e.dt) + ((1.0 / 6.0) * j * e.dt * e.dt * e.dt);
    switch (TestIndex(6))
    {
        case 0: e.diff = pos_end; break;
        case 1: e.diff = pos_end * Near(); break;
        case 2: case 3: e.diff = pos_end + Reach(vel_end, acc_end, dec, jerk); break;
        case 4: e.diff = (pos_end + Reach(vel_end, acc_end, dec, jerk)) * Near(); break;
        default: e.diff = Reach(e.vel, e.acc, dec, jerk) * Near(); break;
    }
    if (!TestIndex(3))
    {
        e.p.NegativeLimit = e.st.Position - (TestIndex(2) ? (fabs(e.diff) * Near()) : TestLogUniform(1e-6, 1e6));
        e.p.PositiveLimit = e.st.Position + (TestIndex(2) ? (fabs(e.diff) * Near()) : TestLogUniform(1e-6, 1e6));
    }
    e.cmd.Type = TestIndex(4) ? MOTION_COMMAND_POSITION : MOTION_COMMAND_VELOCITY;
    e.cmd.Target = (e.cmd.Type == MOTION_COMMAND_POSITION) ? (e.st.Position + (e.dir * e.diff))
                                                           : (TestIndex(4) ? (TestSign() * e.p.MaxVelocity * Near()) : 0.0);
    return e;
}

static void EdgeDetail(TestRate *t, const Edge *e, const char *what)
{
    TestDetail(t, "%s: x %a v %a a %a JerkApplicable %a DecelerationApplicable %a | V %a A %a D %a J %a limits %a %a windows %a %a | command %d %a dt %a",
               what, e->st.Position, e->st.Velocity, e->st.Acceleration, e->st.JerkApplicable, e->st.DecelerationApplicable, e->p.MaxVelocity,
               e->p.MaxAcceleration, e->p.MaxDeceleration, e->p.Jerk, e->p.NegativeLimit, e->p.PositiveLimit, e->p.InPositionWindow,
               e->p.InVelocityWindow, (int)e->cmd.Type, e->cmd.Target, e->dt);
}

static int SameBits(double a, double b)
{
    return (memcmp(&a, &b, sizeof a) == 0);
}

static int SameStep(const TrajectoryStep *a, const TrajectoryStep *b)
{
    return SameBits(a->State.Position, b->State.Position) && SameBits(a->State.Velocity, b->State.Velocity)
        && SameBits(a->State.Acceleration, b->State.Acceleration) && SameBits(a->State.JerkApplicable, b->State.JerkApplicable)
        && SameBits(a->State.DecelerationApplicable, b->State.DecelerationApplicable)
        && SameBits(a->State.LastValidJerkApplicable, b->State.LastValidJerkApplicable)
        && SameBits(a->State.LastValidDecelerationApplicable, b->State.LastValidDecelerationApplicable)
        && (memcmp(&a->State.LastValidLimits, &b->State.LastValidLimits, sizeof(MotionConstraints)) == 0)
        && SameBits(a->Jerk, b->Jerk) && SameBits(a->BrakeDistance, b->BrakeDistance)
        && (a->InPosition == b->InPosition) && (a->InVelocity == b->InVelocity)
        && (a->Error == b->Error) && (a->ErrorId == b->ErrorId) && (a->Warnings == b->Warnings);
}

// the questions of one jerk search, the double's answers driving the bisection as in SearchJerk: wrong ones
static int WrongAnswers(const Edge *e, Edge *kept)
{
    MotionConstraints p = e->p;
    MotionState st = e->st;
    st.Position = 0.0;
    const int has_target = (e->diff >= 0.0) && TestIndex(8);
    const ScanFrame f = MakeFrame(&st, &p, e->dt, e->dir, has_target ? e->diff : -1.0, p.MaxAcceleration, e->dec);
    const BrakeConstants b = MakeBrakeConstants(e->dec, e->jerk);
    const double vel_bound = TestIndex(4) ? p.MaxVelocity : ((TestUniform() - 0.5) * p.MaxVelocity);
    FilterFrame q = MakeFilterFrame(&f, &b, vel_bound);
    double lo = -e->jerk, hi = e->jerk;
    int wrong = 0;

    for (int i = 0; i < 17; i++)
    {
        const double j = (i == 0) ? lo : ((i == 1) ? hi : (0.5 * (lo + hi)));
        const int exact = JerkHolds(&f, &b, j, vel_bound, 0, 0);

        if (JerkHoldsFiltered(&q, &f, &b, j, vel_bound, lo, hi) != exact)
        {
            wrong++;
            *kept = *e;
        }
        if (i < 2) continue;
        if (exact) lo = j; else hi = j;
    }
    return wrong;
}

int main(int argc, char **argv)
{
    TestBegin("test_filter", argc, argv);
    TestTitle("the core with the float filter against the core without it, %d states a case", STATES);

    if (TestPart())     // whole scans, up to 20 in a row
    {
        TestRate rate = { 0 };
        const long n = TestShare(1.0, 4.0);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            long differ = 0;
            Edge first = { 0 };
            for (int k = 0; k < STATES; k++)
            {
                Edge e = DrawEdge();
                for (int s = TestIndex(4) ? 1 : 20; s > 0; s--)
                {
                    const TrajectoryStep a = GenerateTrajectory(&e.st, &e.p, &e.cmd, e.dt);
                    const TrajectoryStep b = FilteredTrajectory(&e.st, &e.p, &e.cmd, e.dt);
                    if (!SameStep(&a, &b) && (differ++ == 0)) first = e;
                    if (a.Error) break;
                    e.st = a.State;
                }
            }
            TestRateRun(&rate, differ == 0, (double)differ);
            if (differ) EdgeDetail(&rate, &first, "first scan that differs");
        }
        TestRateReport("whole scans", "cases", "every output bit the same", "scans", &rate, 1);
    }

    if (TestPart())     // one question at a time: a wrong answer rarely reaches the output
    {
        TestRate rate = { 0 };
        const long n = TestShare(1.0, 4.0);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            long wrong = 0;
            Edge kept = { 0 };
            for (int k = 0; k < STATES; k++)
            {
                const Edge e = DrawEdge();
                wrong += WrongAnswers(&e, &kept);
            }
            TestRateRun(&rate, wrong == 0, (double)wrong);
            if (wrong) EdgeDetail(&rate, &kept, "last question answered wrong");
        }
        TestRateReport("questions of the jerk search", "cases", "every answer the double's", "answers", &rate, 1);
    }

    if (TestPart())     // the brake distance in float: the double inside its bound
    {
        TestRate rate = { 0 };
        const long n = TestShare(1.0, 4.0);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            double worst = 0.0;
            for (int k = 0; k < STATES; k++)
            {
                const Edge e = DrawEdge();
                const double v = fabs(e.vel), a = (e.vel < 0.0) ? -e.acc : e.acc;       // as StopFits asks, running along +
                const double acc = (v == 0.0) ? fabs(a) : a;
                const Approx dec_a = ApproxOf(e.dec), jerk_a = ApproxOf(e.jerk);
                const FilterBrakeSet set = MakeFilterBrake(dec_a, jerk_a, InverseA(dec_a), InverseA(jerk_a));
                const FilterKind kind = (a == 0.0) ? FILTER_CRUISING : ((v == 0.0) ? FILTER_STANDING : ((a > 0.0) ? FILTER_SPEEDING : FILTER_SLOWING));
                const Approx x = FilterBrake(&set, kind, ApproxOf(v), AbsA(ApproxOf(acc)));
                if (x.e < 1e30f) worst = fmax(worst, fabs((double)x.v - BrakeDistance(v, acc, e.dec, e.jerk)) / (double)x.e);
                if ((a > 0.0) && (((a * a) / (2.0 * e.jerk)) > (v * 1.001)) && (v > 0.0) && (a < (1000.0 * e.dec)))       // running away and turning
                {
                    const Approx turned = FilterBrake(&set, FILTER_SPEEDING, ApproxOf(-v), ApproxOf(a));
                    if (turned.e < 1e30f) worst = fmax(worst, fabs((double)turned.v - Reach(-v, a, e.dec, e.jerk)) / (double)turned.e);
                }
            }
            TestRateRun(&rate, worst <= 1.0005, worst - 1.0);       // the slack every comparison leaves is 1.001
        }
        TestRateReport("brake distance", "cases", "the double inside the float's bound", "x bound", &rate, 1);
    }

    if (TestPart())     // the slopes a line is drawn with: the way between two states of the range inside their bounds
    {
        TestRate rate = { 0 };
        const long n = TestShare(1.0, 4.0);
        for (long i = 0; i < n; i++)
        {
            if (!TestCase(0, i)) continue;
            double worst = 0.0;
            for (int k = 0; k < STATES; k++)
            {
                const Edge e = DrawEdge();
                const double wide_v = (fabs(e.vel) + (TestIndex(8) ? 0.0 : ((e.acc * e.acc) / e.jerk))) * TestLogUniform(1e-6, 1.0);
                const double wide_a = (fabs(e.acc) + (TestIndex(4) ? 0.0 : e.dec)) * TestLogUniform(1e-6, 1.0);
                const double v0 = e.vel - (wide_v * TestUniform()), v1 = v0 + wide_v;
                const double a0 = e.acc - (wide_a * TestUniform()), a1 = a0 + wide_a;
                const Approx dec_a = ApproxOf(e.dec), jerk_a = ApproxOf(e.jerk);
                const FilterBrakeSet set = MakeFilterBrake(dec_a, jerk_a, InverseA(dec_a), InverseA(jerk_a));
                Approx by_vel, by_acc;
                if (!FilterBrakeSlopes(&set, RangeA(v0, v1), RangeA(a0, a1), &by_vel, &by_acc)) continue;
                for (int m = 0; m < 4; m++)
                {
                    const double x0 = TestIndex(2) ? (v0 + (TestUniform() * wide_v)) : v0, x1 = TestIndex(4) ? (v0 + (TestUniform() * wide_v)) : x0;
                    const double y0 = TestIndex(2) ? (a0 + (TestUniform() * wide_a)) : a1, y1 = TestIndex(4) ? (a0 + (TestUniform() * wide_a)) : y0;
                    const double r0 = Reach(x0, y0, e.dec, e.jerk), r1 = Reach(x1, y1, e.dec, e.jerk);
                    const double off = fabs((r1 - r0) - (((double)by_vel.v * (x1 - x0)) + ((double)by_acc.v * (y1 - y0))));
                    const double t = fabs(y1) / e.jerk;
                    const double rounding = ldexp(1.0, -46) * (((fabs(r0) + fabs(r1)) + ((fabs(x0) + fabs(x1)) * t)) + (fabs(y1) * t * t));      // of the double distances taken from each other
                    const double bound = ((double)by_vel.e * fabs(x1 - x0)) + ((double)by_acc.e * fabs(y1 - y0)) + rounding;
                    if (bound > 0.0) worst = fmax(worst, off / bound);
                }
            }
            TestRateRun(&rate, worst <= 1.001, worst - 1.0);
        }
        TestRateReport("slopes of the brake distance", "cases", "the way between two states inside their bounds", "x bound", &rate, 1);
    }

    return TestDone();
}
