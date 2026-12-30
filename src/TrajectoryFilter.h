// the single precision filter of the two bisections, for a cpu whose fpu does float but not double
// (cortex-m4f, esp32, esp32-s3, esp32-p4). internal: included by TrajectoryGenerator.c only, after
// TrajectoryMath.h, and compiled to nothing anywhere else.
//
// a bisection only asks yes or no questions, does this jerk hold. a double question costs hundreds of
// soft instructions there, the same one in float a few dozen. so it is asked in float first, and the float
// answer is taken only where it is proven to be the double one: every float carries a bound on how
// far it is from the double it stands for, and a comparison counts only when the two sides are further
// apart than their bounds. anywhere else the double is worked out, as if there were no filter. so every
// question gets the double's answer and every bit the core hands out is the same, with it or without it.
//
// the bounds. u = 2^-24 is the rounding of a float (2^-53 of a double). Approx {v, e} means
// |v - the double| <= e, and each operation below keeps that true: the errors that came in, through the
// operation, plus FILTER_ROUND |v| = (1 + 2^-10) u |v| for its own rounding (u for the float's, what is over it
// is 2^19 roundings of the double's), plus FILTER_TINY where a result can underflow (a flushed or subnormal
// float is off by at most 2^-126 = 1.2e-38). the bounds are floats themselves, sums and products of
// positive numbers, so k roundings leave one at least (1 - u)^k of its value: FILTER_SLACK = 1.001 at every
// comparison covers k up to 16000, a brake distance has under 200. an infinity or a NaN on the way (a number
// out of float's range) makes the bound infinite or NaN, and no comparison with one ever counts
#ifndef TRAJECTORY_FILTER_H
#define TRAJECTORY_FILTER_H

// on by itself where the fpu is single precision only; OTG_FLOAT_FILTER forces it on (the tests do, on a
// double fpu too), OTG_NO_FLOAT_FILTER off. float has to be ieee binary32, rounded to nearest
#if !defined(OTG_FLOAT_FILTER) && !defined(OTG_NO_FLOAT_FILTER) && !defined(OTG_DOUBLE_FPU) && !defined(OTG_HARD_DIV) && defined(__GNUC__)
#if (defined(__ARM_FP) && (__ARM_FP & 4)) || (defined(__riscv_flen) && (__riscv_flen == 32)) \
        || (defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__) && defined(__XCHAL_HAVE_FP) && (__XCHAL_HAVE_FP == 1))
#define OTG_FLOAT_FILTER 1
#endif
#endif

#if defined(OTG_FLOAT_FILTER)

#define FILTER_ROUND 5.9662855e-8f      // (1 + 2^-10) 2^-24, one rounding of a float
#define FILTER_TINY 1e-30f              // over any underflow
#define FILTER_SLACK 1.001f             // over the roundings of the bounds themselves
#define FILTER_BRAKE_ROUND 1.4901161e-8f        // 2^-26: over the relative error of a double brake distance, see FilterBrake
#define FILTER_ROOT_ROUND 1e-24f         // over (a few 2^-53)^2: the root of an over braking, relative to a^3 / J^2
#define FILTER_NEAR 3.0517578e-5f       // 2^-15: two brake profiles this close to their switch differ by under 2^-28 of the distance
#define FILTER_EXACT_ROUND 9.094947e-13f        // 2^-40: over the rounding of a margin worked out in double, relative to what went into it
#define FILTER_NO_MARGIN 1e300         // no margin was worked out

typedef struct
{
    float v;        // the value in single precision
    float e;        // how far the double may be from it
} Approx;

static inline float AbsF(float x)
{
#if defined(__GNUC__)
    return __builtin_fabsf(x);
#else
    return (x < 0.0f) ? -x : x;
#endif
}

static inline float dmaxf(float a, float b)
{
    return (a < b) ? b : a;
}

// could be anything: an infinite bound, no comparison with it counts
static inline Approx UnknownA(void)
{
    Approx r;
    r.v = 1e38f;
    r.e = (r.v * r.v);
    return r;
}

static inline Approx ApproxOf(double x)
{
    Approx r;
    r.v = (float)x;
    r.e = (FILTER_ROUND * AbsF(r.v)) + FILTER_TINY;
    return r;
}

static inline Approx AddA(Approx x, Approx y)
{
    Approx r;
    r.v = x.v + y.v;
    r.e = (x.e + y.e) + (FILTER_ROUND * AbsF(r.v));
    return r;
}

static inline Approx SubA(Approx x, Approx y)
{
    Approx r;
    r.v = x.v - y.v;
    r.e = (x.e + y.e) + (FILTER_ROUND * AbsF(r.v));
    return r;
}

// |xy - x'y'| <= (|x| + ex) ey + |y| ex
static inline Approx MulA(Approx x, Approx y)
{
    Approx r;
    r.v = x.v * y.v;
    r.e = ((((AbsF(x.v) + x.e) * y.e) + (AbsF(y.v) * x.e)) + (FILTER_ROUND * AbsF(r.v))) + FILTER_TINY;
    return r;
}

// times a power of two: exact
static inline Approx ScaleA(Approx x, float c)
{
    Approx r;
    r.v = x.v * c;
    r.e = (c * x.e) + FILTER_TINY;
    return r;
}

// times any other positive constant, itself rounded to float: that rounding and the product's
static inline Approx TimesA(Approx x, float c)
{
    Approx r;
    r.v = x.v * c;
    r.e = ((c * x.e) + ((2.0f * FILTER_ROUND) * AbsF(r.v))) + FILTER_TINY;
    return r;
}

static inline Approx AbsA(Approx x)
{
    x.v = AbsF(x.v);
    return x;
}

// |1/x - 1/x'| = ex / (x x') <= 2 ex / x^2 while ex <= x / 2. x positive. a float division may be a routine
// of the compiler's: two roundings are allowed for it
static inline Approx InverseA(Approx x)
{
    Approx r;
    if (!((4.0f * x.e) < x.v))
    {
        return UnknownA();
    }
    r.v = 1.0f / x.v;
    r.e = (((2.0f * x.e) * r.v) * r.v) + (((2.0f * FILTER_ROUND) * r.v) + FILTER_TINY);
    return r;
}

// |sqrt(x) - sqrt(x')| <= ex / sqrt(x). the root itself is the cpu's where the compiler emits it without
// a call; else newton on 1/sqrt from the bits of x, and how far its square is from x goes into the bound:
// whatever the steps left, |s - sqrt(x)| <= |s^2 - x| / s
static inline Approx SqrtA(Approx x)
{
    Approx r;
    if (!((4.0f * x.e) < x.v))      // not known to be above zero
    {
        return UnknownA();
    }
#if !defined(OTG_SOFT_SQRT) && defined(__NO_MATH_ERRNO__) && ((defined(__ARM_FP) && (__ARM_FP & 4)) || (defined(__riscv_flen) && (__riscv_flen >= 32)) || defined(__SSE2__))
    r.v = __builtin_sqrtf(x.v);
    r.e = (x.e / r.v) + (FILTER_ROUND * r.v);
#else
    {
        union { float f; unsigned int u; } g;
        float y;
        g.f = x.v;
        g.u = 0x5F3759DFu - (g.u >> 1);
        y = g.f;
        y = y * (1.5f - (((0.5f * x.v) * y) * y));
        y = y * (1.5f - (((0.5f * x.v) * y) * y));
        y = y * (1.5f - (((0.5f * x.v) * y) * y));
        r.v = x.v * y;
        r.e = ((x.e + (AbsF((r.v * r.v) - x.v) + (FILTER_ROUND * x.v))) / r.v) + ((2.0f * FILTER_ROUND) * r.v);
    }
#endif
    return r;
}

// x is above y, the doubles too. 0 says nothing: below, or too close to tell
static inline int AboveA(Approx x, Approx y)
{
    return ((x.v - y.v) > (FILTER_SLACK * (x.e + y.e)));
}

// the sign of the double: 1, -1, or 0 when it is too close to zero to tell
static inline int SignA(Approx x)
{
    const float e = (FILTER_SLACK * x.e);
    return (x.v > e) ? 1 : ((x.v < -e) ? -1 : 0);
}

// what a brake on (max_dec, jerk) needs, as BrakeConstants
typedef struct
{
    Approx dec;
    Approx jerk;
    Approx two_jerk;
    Approx inv_jerk;
    Approx half_inv_jerk;       // 1 / (2 jerk)
    Approx half_inv_dec;        // 1 / (2 max_dec)
    Approx half_t_dec;          // max_dec / (2 jerk)
    Approx dec_sq_jerk;         // max_dec^2 / jerk: velocity above which a brake from a = 0 reaches max_dec
    Approx x_tail;              // max_dec^3 / (24 jerk^2)
} FilterBrakeSet;

static inline FilterBrakeSet MakeFilterBrake(Approx max_dec, Approx jerk, Approx inv_dec, Approx inv_jerk)
{
    FilterBrakeSet b;
    const Approx t_dec = MulA(max_dec, inv_jerk);
    b.dec = max_dec;
    b.jerk = jerk;
    b.two_jerk = ScaleA(jerk, 2.0f);
    b.inv_jerk = inv_jerk;
    b.half_inv_jerk = ScaleA(inv_jerk, 0.5f);
    b.half_inv_dec = ScaleA(inv_dec, 0.5f);
    b.half_t_dec = ScaleA(t_dec, 0.5f);
    b.dec_sq_jerk = MulA(max_dec, t_dec);
    b.x_tail = TimesA(MulA(b.dec_sq_jerk, t_dec), (float)(1.0 / 24.0));
    return b;
}

// which branch of BrakeBody the state is in, known from the signs
typedef enum
{
    FILTER_SPEEDING,        // acceleration along the velocity
    FILTER_SLOWING,         // against it
    FILTER_CRUISING,        // acceleration exactly 0
    FILTER_STANDING,        // velocity exactly 0, acceleration not
} FilterKind;

// the brake from velocity vel >= 0 with no acceleration on: vel^2 / (2 D) + vel D / (2 J), or
// vel sqrt(vel / J) where max_dec is never reached. the two and their slopes meet at D^2 / J, so near
// it either will do: a relative distance r from the switch is under r^2 of the distance
static inline Approx FilterFromCruise(const FilterBrakeSet *b, Approx vel)
{
    const float off = vel.v - b->dec_sq_jerk.v;
    const float e = FILTER_SLACK * (vel.e + b->dec_sq_jerk.e);

    if (!((AbsF(off) > e) || (e < (FILTER_NEAR * b->dec_sq_jerk.v))))
    {
        return UnknownA();
    }
    if (off > 0.0f)
    {
        return MulA(vel, AddA(MulA(vel, b->half_inv_dec), b->half_t_dec));
    }
    return MulA(vel, SqrtA(MulA(vel, b->inv_jerk)));
}

// BrakeBody in float. each branch is the same distance with its phases added up, so few operations and nearly
// no cancellation. it stands for the double BrakeBody returns, not for the exact distance: the double's own
// error, relative to the distance, is far under FILTER_BRAKE_ROUND = 2^-26 in every branch - it is off by a few
// hundred 2^-53 at most, but for a deceleration many times max_dec (not answered over 2^10) and a velocity that is next
// to nothing of what the brake would take off (over braking, the root t0 it is cut at is off by a few 2^-53 a / J, and
// the distance by the square of that, the velocity being zero there: FILTER_ROOT_ROUND).
// vel >= 0 and acc a magnitude, but for FILTER_SPEEDING, which is one formula of the signs too:
//   acc below zero, under max_dec, with velocity left once it is nulled: the same as FILTER_SLOWING
//   vel below zero, with velocity gained by the time acc is nulled: the way after the turn less the way before it,
//   where JerkHolds asks for the brake to the turn and a second one from there
static inline Approx FilterBrake(const FilterBrakeSet *b, FilterKind kind, Approx vel, Approx acc)
{
    Approx dist;
    float parts = 0.0f;        // what went into it, where it is a difference

    if (kind == FILTER_CRUISING)
    {
        dist = FilterFromCruise(b, vel);
    }
    else
    {
        const Approx t = MulA(acc, b->inv_jerk);         // time to null the acceleration
        const Approx vel_null = ScaleA(MulA(acc, t), 0.5f);      // velocity that takes, a^2 / (2 J)

        if (kind != FILTER_SLOWING)        // null it, then brake: a t^2 / 3 + v t on the way
        {
            const Approx third = MulA(t, TimesA(vel_null, (float)(2.0 / 3.0)));

            if (kind == FILTER_STANDING)
            {
                dist = AddA(third, FilterFromCruise(b, vel_null));
            }
            else
            {
                const Approx way = MulA(vel, t);
                const Approx from = AddA(vel, vel_null);

                if (!((AbsF(acc.v) + (FILTER_SLACK * acc.e)) < b->dec.v) && !((acc.v > (FILTER_SLACK * acc.e)) && ((acc.v < (1024.0f * b->dec.v)) || (vel.v > (FILTER_SLACK * vel.e)))))
                {
                    return UnknownA();
                }
                if ((acc.v < (FILTER_SLACK * acc.e)) && !AboveA(vel, vel_null))
                {
                    return UnknownA();
                }
                dist = AddA(AddA(third, way), FilterFromCruise(b, from));
                parts = AbsF(third.v) + AbsF(way.v);
            }
        }
        else if (AboveA(vel, vel_null))        // slowing down, velocity left once the acceleration is nulled
        {
            if (acc.v > (b->dec.v * (1.0f + (0.5f * FILTER_NEAR))))      // over max_dec: down to it, hold it, release
            {
                if (!AboveA(acc, b->dec) || (acc.v > (1024.0f * b->dec.v)))
                {
                    return UnknownA();
                }
                const Approx r = MulA(SubA(acc, b->dec), b->inv_jerk);         // time down to max_dec
                const Approx x1 = MulA(r, SubA(vel, MulA(r, AddA(TimesA(acc, (float)(1.0 / 3.0)), TimesA(b->dec, (float)(1.0 / 6.0))))));
                const Approx v1 = SubA(vel, MulA(r, ScaleA(AddA(acc, b->dec), 0.5f)));
                dist = AddA(AddA(x1, MulA(MulA(v1, v1), b->half_inv_dec)), b->x_tail);
            }
            else        // under it: the brake from the cruise this one would have started from, less what is behind
            {
                if (!((acc.v + (FILTER_SLACK * (acc.e + b->dec.e))) < (b->dec.v * (1.0f + FILTER_NEAR))))
                {
                    return UnknownA();
                }
                const Approx from = AddA(vel, vel_null);
                dist = SubA(FilterFromCruise(b, from), MulA(t, SubA(from, TimesA(vel_null, (float)(1.0 / 3.0)))));
            }
        }
        else if (AboveA(vel_null, vel))        // over braking: the first v = 0 comes at t0 = 2 v / (a + s), s the acceleration left there
        {
            const Approx s = SqrtA(SubA(MulA(acc, acc), MulA(b->two_jerk, vel)));
            const Approx half_t0 = MulA(vel, InverseA(AddA(acc, s)));
            dist = TimesA(MulA(MulA(half_t0, half_t0), AddA(acc, ScaleA(s, 2.0f))), (float)(2.0 / 3.0));       // t0^2 (a + 2 s) / 6
            dist.e += (FILTER_ROOT_ROUND * (acc.v * (t.v * t.v)));
        }
        else
        {
            return UnknownA();
        }
    }
    dist.e += (FILTER_BRAKE_ROUND * (AbsF(dist.v) + parts));
    return dist;
}

// a range of doubles as one Approx: every value of [lo, hi] is within its bound
static inline Approx RangeA(double lo, double hi)
{
    const float l = (float)lo;
    const float h = (float)hi;
    Approx r;
    r.v = (0.5f * l) + (0.5f * h);
    r.e = ((0.5f * AbsF(h - l)) + ((4.0f * FILTER_ROUND) * (AbsF(l) + AbsF(h)))) + FILTER_TINY;
    return r;
}

// one Approx that holds both
static inline Approx HullA(Approx x, Approx y)
{
    const float half_gap = 0.5f * AbsF(x.v - y.v);
    Approx r;
    r.v = (0.5f * x.v) + (0.5f * y.v);
    r.e = (half_gap + ((x.e > y.e) ? x.e : y.e)) + ((2.0f * FILTER_ROUND) * (AbsF(x.v) + AbsF(y.v)));
    return ((x.e < 1e30f) && (y.e < 1e30f)) ? r : UnknownA();
}

// the slopes of the brake distance over a whole range of states, d/dvel and d/dacc. acc is signed, the axis runs at
// vel > 0 (or, acc > 0, still at vel < 0 but turning). speeding up and slowing down under max_dec are one formula of
// the signed t = a / J: x = v t + a t^2 / 3 + X(v + a t / 2), X the brake from a cruise. an acceleration over max_dec
// by up to r = FILTER_NEAR of it still counts as under: written out, the two slopes are then apart by r^2 D / J at the
// most in d/dvel, under one more rounding, and by 2 r v / J + r^2 a^2 / J^2 in d/dacc, which its bound gets. over braking, t0 the
// time to v = 0: t0 and, by the magnitude, -t0^2 / 2. a range over the edge of over braking gets a bound that
// holds both sides' slopes. 0 when nothing is known
static inline int FilterBrakeSlopes(const FilterBrakeSet *b, Approx vel, Approx acc, Approx *by_vel, Approx *by_acc)
{
    const Approx acc_abs = AbsA(acc);
    const Approx t = MulA(acc, b->inv_jerk);
    const Approx vel_null = ScaleA(MulA(acc, t), 0.5f);      // a^2 / (2 J), of the range: never below zero
    const float acc_low = acc.v - (FILTER_SLACK * acc.e);       // the most it brakes
    const int side = (acc_low >= 0.0f) ? 1 : SignA(SubA(vel, vel_null));      // 1 velocity left once the acceleration is nulled, -1 over braking, 0 both in the range

    if (!(vel.v > (FILTER_SLACK * vel.e)) && !((SignA(acc) > 0) && (SignA(AddA(vel, vel_null)) > 0) && (acc.v < (1024.0f * b->dec.v))))
    {
        return 0;
    }
    if (side >= 0)
    {
        if ((acc_low >= 0.0f) || ((-acc_low) < (b->dec.v * (1.0f + FILTER_NEAR))))
        {
            const Approx from = AddA(vel, vel_null);
            const Approx held = AddA(ScaleA(MulA(from, b->half_inv_dec), 2.0f), b->half_t_dec);        // max_dec reached: w / D + D / (2 J)
            const Approx peak = TimesA(SqrtA(MulA(from, b->inv_jerk)), 1.5f);          // not reached: 3/2 sqrt(w / J)
            const Approx slope = AboveA(from, b->dec_sq_jerk) ? held : (AboveA(b->dec_sq_jerk, from) ? peak : HullA(held, peak));
            const Approx first = MulA(vel, b->inv_jerk);
            const Approx second = MulA(t, t);
            const Approx third = MulA(t, slope);
            *by_vel = AddA(t, slope);
            *by_acc = AddA(AddA(first, second), third);
            by_vel->e += (FILTER_ROUND * (AbsF(t.v) + AbsF(slope.v)));
            by_acc->e += (FILTER_ROUND * ((AbsF(first.v) + AbsF(second.v)) + AbsF(third.v)));

            const float over = ((-acc_low) - b->dec.v) + (FILTER_SLACK * b->dec.e);

            if (over > 0.0f)        // part of the range may be over max_dec
            {
                by_acc->e += ((5.0f * (over * b->half_inv_dec.v)) * ((AbsF(first.v) + first.e) + (second.v + second.e)));
            }
        }
        else if ((SignA(acc) < 0) && AboveA(acc_abs, b->dec) && (acc_abs.v < (1024.0f * b->dec.v)))     // over max_dec
        {
            const Approx r = MulA(SubA(acc_abs, b->dec), b->inv_jerk);
            const Approx v1 = SubA(vel, MulA(r, ScaleA(AddA(acc_abs, b->dec), 0.5f)));
            const Approx held = ScaleA(MulA(v1, b->half_inv_dec), 2.0f);         // time v1 takes on max_dec
            *by_vel = AddA(r, held);
            *by_acc = SubA(MulA(MulA(acc_abs, b->inv_jerk), AddA(held, r)), MulA(vel, b->inv_jerk));          // signed: against the magnitude
        }
        else
        {
            return 0;
        }
    }
    if (side <= 0)
    {
        if (!(SignA(acc) < 0))
        {
            return 0;
        }
        const Approx low = MulA(vel, InverseA(acc_abs));         // t0 = 2 v / (a + s), s from 0 to a: v / a .. a / J
        const Approx t0 = HullA(low, AbsA(t));
        const Approx half_sq = ScaleA(MulA(t0, t0), 0.5f);
        *by_vel = (side < 0) ? t0 : HullA(*by_vel, t0);
        *by_acc = (side < 0) ? half_sq : HullA(*by_acc, half_sq);
    }
    return ((by_vel->e < 1e30f) && (by_acc->e < 1e30f));
}

// how much longer the brake is than one max_dec never cuts: with w the velocity of the cruise it starts from and
// P = sqrt(w J) the deceleration it would peak at, w^2 / (2 D) + w D / (2 J) - w P / J = w (P - D)^2 / (2 J D) while
// D < P, 0 from there on. a square, so nearly exact in float however close D is to P - where the bisection for the
// deceleration ends as a rule. only for a brake that is not over max_dec; 0 says it does not apply
static inline int FilterCut(const FilterBrakeSet *b, FilterKind kind, Approx vel, Approx acc, Approx *cut)
{
    const Approx vel_null = ScaleA(MulA(acc, MulA(acc, b->inv_jerk)), 0.5f);
    const Approx from = (kind == FILTER_CRUISING) ? vel : ((kind == FILTER_STANDING) ? vel_null : AddA(vel, vel_null));
    Approx short_of;

    if ((kind == FILTER_SLOWING) && !(AboveA(vel, vel_null) && AboveA(b->dec, acc)))
    {
        return 0;
    }
    short_of = SubA(SqrtA(MulA(from, b->jerk)), b->dec);

    if (SignA(short_of) < 0)
    {
        cut->v = 0.0f;
        cut->e = 0.0f;
        return 1;
    }
    *cut = MulA(MulA(MulA(short_of, short_of), MulA(from, b->inv_jerk)), b->half_inv_dec);        // about P = D the square's bound holds 0 as well
    return (cut->e < 1e30f);
}

#endif
#endif
