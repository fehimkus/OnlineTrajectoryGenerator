// BrakeDistance against the numerically integrated optimal brake, in every regime, and at every
// threshold where the formula switches branch. the only independent check of the formulas
#include "test_util.h"

#define REF_STEPS 1e4
#define REL_TOL 1e-9            // exact fractions measure ~1e-10 worst; truncated ones (0.1666667) would be ~2e-7
#define ABS_TOL 1e-12           // mm, for the tiny distances

static const double EPS[] = { -1e-5, -1e-6, -1e-7, -1e-9, 0.0, 1e-9, 1e-7, 1e-6, 1e-5 };

typedef struct
{
    int n, bad, not_finite;
    double worst_abs, worst_rel;
} Score;

static void Judge(Score *s, double v, double a, double max_dec, double jerk)
{
    const double b = BrakeDistance(v, a, max_dec, jerk);
    const double r = TestReferenceBrake(v, a, max_dec, jerk, REF_STEPS);
    const double e = fabs(b - r);

    s->n++;
    if (!isfinite(b) || (b < 0.0)) s->not_finite++;
    if (e > ((REL_TOL * r) + ABS_TOL)) s->bad++;
    if (e > s->worst_abs) s->worst_abs = e;
    if ((r > 0.0) && ((e / r) > s->worst_rel)) s->worst_rel = e / r;
}

static void Report(const char *name, const Score *s)
{
    TEST_EXPECT((s->bad == 0) && (s->not_finite == 0), "%-38s %3d states, off the reference %d, worst %.2e mm (rel %.2e)",
                name, s->n, s->bad + s->not_finite, s->worst_abs, s->worst_rel);
}

int main(void)
{
    printf("brake distance against the integrated optimal brake\n");

    // regimes, realistic states (deceleration up to 1.3x its limit, ramps 2 ms .. 2 s)
    const char *regime[] = { "general (any v, any a)", "|a*v| tiny, neither small", "cruising, a == 0",
                             "standing, v == 0, a != 0", "both tiny" };
    for (int k = 0; k < 5; k++)
    {
        Score s = { 0 };
        TestSeed(100 + (uint64_t)k);
        for (int i = 0; i < 60; i++)
        {
            const double max_dec = TestLogUniform(0.05, 5000.0);
            const double jerk = max_dec / TestLogUniform(2e-3, 2.0);
            const double v_scale = max_dec * TestLogUniform(2e-3, 3.0);
            double v = 0.0, a = 0.0;

            if (k == 0)      { v = TestSign() * TestUniform() * v_scale; a = TestSign() * TestUniform() * 1.3 * max_dec; }
            else if (k == 1) { v = TestSign() * TestLogUniform(1e-3, 1.0); a = TestSign() * TestLogUniform(1e-7, 1e-3); }
            else if (k == 2) { v = TestSign() * TestUniform() * v_scale; a = 0.0; }
            else if (k == 3) { v = 0.0; a = TestSign() * TestUniform() * 1.3 * max_dec; }
            else             { v = TestSign() * TestLogUniform(1e-9, 1e-5); a = TestSign() * TestLogUniform(1e-9, 1e-5); }

            Judge(&s, v, a, max_dec, jerk);
        }
        Report(regime[k], &s);
    }

    // every branch switch, approached from both sides and hit exactly
    const char *site[] = { "speeding up: v1 = max_dec^2/jerk", "slowing: v = critical velocity", "slowing: |a| = max_dec",
                           "slowing: v1 = max_dec^2/(2 jerk)", "cruising: v = max_dec^2/jerk", "standing: v1 = max_dec^2/jerk" };
    for (int k = 0; k < 6; k++)
    {
        Score s = { 0 };
        TestSeed(200 + (uint64_t)k);
        for (int r = 0; r < 8; r++)
        {
            for (int e = 0; e < 9; e++)
            {
                const double max_dec = TestLogUniform(1.0, 100.0);
                const double jerk = max_dec / TestLogUniform(0.02, 0.5);
                const double eps = EPS[e];
                double v = 0.0, a = 0.0;

                if (k == 0)      { a = TestUniform() * 0.5 * max_dec; v = (max_dec * max_dec / jerk) - (a * a / (2.0 * jerk)) + eps; }
                else if (k == 1) { a = -TestLogUniform(0.05, 0.9) * max_dec; v = (a * a / (2.0 * jerk)) + eps; }
                else if (k == 2) { a = -(max_dec + eps); v = (max_dec * max_dec / jerk) * TestLogUniform(1.0, 20.0); }
                else if (k == 3) { a = -TestUniform() * 0.9 * max_dec; const double t1 = (max_dec + a) / jerk;
                                   v = (0.5 * max_dec * max_dec / jerk) + eps + (-a * t1) + (0.5 * jerk * t1 * t1); }
                else if (k == 4) { a = 0.0; v = (max_dec * max_dec / jerk) + eps; }
                else             { v = 0.0; a = sqrt(2.0 * jerk * ((max_dec * max_dec / jerk) + eps)); }

                if (TestUniform() < 0.5) { v = -v; a = -a; }        // both directions
                Judge(&s, v, a, max_dec, jerk);
            }
        }
        Report(site[k], &s);
    }

    // the exact zeros, where an "is it zero" test written as "< 0" would hand back 0
    TEST_EXPECT(BrakeDistance(0.0, 0.0, 100.0, 1000.0) == 0.0, "standing still brakes in 0");
    TEST_EXPECT(BrakeDistance(50.0, 0.0, 100.0, 1000.0) > 0.0, "cruising, a == 0, has a brake distance");
    TEST_EXPECT(BrakeDistance(0.187948, 5.3e-6, 0.2975, 0.1375) > 0.2, "slow axis with a tiny acceleration is not taken for standing still");

    return TestDone("test_brake");
}
