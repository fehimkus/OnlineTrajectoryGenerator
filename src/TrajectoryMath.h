// the arithmetic the trajectory core runs on. internal: included by TrajectoryGenerator.c and
// TrajectoryMath.c only, not part of the interface. the small functions are static inline here so
// they stay one instruction where they are used; the square root and division in integers, which
// only a cpu without a double fpu needs, are in TrajectoryMath.c
#ifndef TRAJECTORY_MATH_H
#define TRAJECTORY_MATH_H

// no library at all: sqrt, fabs and isfinite are written here, every result bit for bit libm's.
// the square root is the cpu's own instruction where gcc / clang know it has one and may emit it
// without a libm call (-fno-math-errno, see Build); OTG_SQRT(x) plugs in another compiler's one;
// everywhere else, or with OTG_SOFT_SQRT, it is computed in integers below (~125 instructions on a
// cortex-m4, newlib's ~1000). division the same way: the cpu's own where it has a double fpu, or with
// OTG_HARD_DIV from the integrator; everywhere else, or with OTG_SOFT_DIV, in integers below, in
// place of the compiler's own soft division (libgcc's ~573 instructions on a cortex-m4). an ieee
// square root and an ieee quotient are correctly rounded, whichever computes them, so all of them
// give the same bits
#if defined(__GNUC__) && (defined(__x86_64__) || defined(__SSE2_MATH__) || defined(__aarch64__) \
        || (defined(__riscv_flen) && (__riscv_flen >= 64)) || (defined(__ARM_FP) && (__ARM_FP & 8)))
#define OTG_DOUBLE_FPU 1        // the cpu divides and roots doubles itself
#endif

#if defined(OTG_DOUBLE_FPU) && defined(__NO_MATH_ERRNO__) && !defined(OTG_SOFT_SQRT) && !defined(OTG_SQRT)
#define OTG_HARD_SQRT 1
#endif

#if defined(OTG_SOFT_DIV) || (!defined(OTG_HARD_DIV) && !defined(OTG_DOUBLE_FPU))
#define OTG_DIV_IN_INTEGERS 1
#endif

// a double and its bits. the bit tests need IEEE 754 binary64: a 32 bit double (avr-gcc) stops here
typedef union
{
    double d;
    unsigned long long u;
} DoubleBits;

typedef char DoubleIs64Bit[((sizeof(double) == 8) && (sizeof(unsigned long long) == 8)) ? 1 : -1];

static inline double Abs(double x)
{
#if defined(__GNUC__)
    return __builtin_fabs(x);       // one andpd, never a call
#else
    DoubleBits b;
    b.d = x;
    b.u &= 0x7FFFFFFFFFFFFFFFull;       // the sign bit off, -0.0 included
    return b.d;
#endif
}

// finite unless every exponent bit is set (an infinity or a NaN). tested on the bits: on a cpu
// without a double fpu both x - x == 0 and gcc's own isfinite cost library calls
static inline int IsFinite(double x)
{
    DoubleBits b;
    b.d = x;
    return (((b.u >> 52) & 0x7FFull) != 0x7FFull);
}

#if !defined(OTG_HARD_SQRT) && !defined(OTG_SQRT)
double SoftSqrt(double x);         // in TrajectoryMath.c
#endif

static inline double Sqrt(double x)
{
#if defined(OTG_HARD_SQRT)
    return __builtin_sqrt(x);       // one sqrtsd / fsqrt, no errno branch, no call
#elif defined(OTG_SQRT)
    return OTG_SQRT(x);     // the integrator's: it must be the ieee one, correctly rounded
#else
    return SoftSqrt(x);
#endif
}

#if defined(OTG_DIV_IN_INTEGERS)
double SoftDiv(double x, double y);        // in TrajectoryMath.c
#endif

static inline double Div(double x, double y)
{
#if defined(OTG_DIV_IN_INTEGERS)
    return SoftDiv(x, y);
#else
    return (x / y);     // one divsd / fdiv
#endif
}

// exact shorthands of a multiply: by 0.5, by 2 and by a direction of +1 or -1. where the cpu multiplies
// doubles they are written out as that multiply; without a double fpu they are done on the bits, the same bits - a
// zero, a subnormal, an infinity, a NaN and the ends of the exponent range are left to the multiply
#if defined(OTG_DOUBLE_FPU) && !defined(OTG_FLOAT_FILTER)
#define Half(x) (0.5 * (x))
#define Twice(x) (2.0 * (x))
#define Along(dir, x) ((dir) * (x))
#else
static inline double Half(double x)
{
    DoubleBits b;
    b.d = x;
    if ((((unsigned int)(b.u >> 52) & 0x7FFu) - 2u) < 0x7FDu)       // exponent 2 .. 2046
    {
        b.u -= 0x0010000000000000ull;
        return b.d;
    }
    return (0.5 * x);
}

static inline double Twice(double x)
{
    DoubleBits b;
    b.d = x;
    if ((((unsigned int)(b.u >> 52) & 0x7FFu) - 1u) < 0x7FDu)       // exponent 1 .. 2045
    {
        b.u += 0x0010000000000000ull;
        return b.d;
    }
    return (2.0 * x);
}

static inline double Along(double dir, double x)
{
    DoubleBits b;
    DoubleBits d;
    b.d = x;
    d.d = dir;
    b.u ^= (d.u & 0x8000000000000000ull);
    return b.d;
}
#endif

// std::min / std::max, written out so the compiler emits a plain minsd / maxsd instead of libm's
// NaN aware fmin / fmax. same result for every value that can reach them
static inline double dmin(double a, double b)
{
    return (b < a) ? b : a;
}

static inline double dmax(double a, double b)
{
    return (a < b) ? b : a;
}

// quadratic equation solver, returns non zero if a real root exists. internal, not in the header
static inline int solveQuadratic(double a, double b, double c, double *x1, double *x2)
{
    double discriminant = b * b - 4 * a * c;    // is there a root

    if (discriminant < 0)
    {
        return 0;       // no real root
    }

    double sqrt_discriminant = Sqrt(discriminant);
    double denom = 2 * a;       // note: no a = 0 check

    *x1 = Div((-b + sqrt_discriminant), denom);     // larger root
    *x2 = Div((-b - sqrt_discriminant), denom);     // smaller root

    return 1;
}

#endif
