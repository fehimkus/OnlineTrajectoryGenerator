#include "TrajectoryMath.h"

// the square root and the division in integers, for a cpu without a double fpu (see TrajectoryMath.h).
// with the cpu's own root and division none of it is compiled

#if !defined(OTG_HARD_SQRT) && !defined(OTG_SQRT)
// 2^16 / sqrt(m) over each 1/64 of m in [2, 4) (i < 64) and [1, 2) (i >= 64): 2 / (sqrt(lo) + sqrt(hi))
// rounded, the first guess of the reciprocal root, off by under 0x1.fdp-9. musl's table
static const unsigned short RsqrtTable[128] =
{
    0xB451, 0xB2F0, 0xB196, 0xB044, 0xAEF9, 0xADB6, 0xAC79, 0xAB43,
    0xAA14, 0xA8EB, 0xA7C8, 0xA6AA, 0xA592, 0xA480, 0xA373, 0xA26B,
    0xA168, 0xA06A, 0x9F70, 0x9E7B, 0x9D8A, 0x9C9D, 0x9BB5, 0x9AD1,
    0x99F0, 0x9913, 0x983A, 0x9765, 0x9693, 0x95C4, 0x94F8, 0x9430,
    0x936B, 0x92A9, 0x91EA, 0x912E, 0x9075, 0x8FBE, 0x8F0A, 0x8E59,
    0x8DAA, 0x8CFE, 0x8C54, 0x8BAC, 0x8B07, 0x8A64, 0x89C4, 0x8925,
    0x8889, 0x87EE, 0x8756, 0x86C0, 0x862B, 0x8599, 0x8508, 0x8479,
    0x83EC, 0x8361, 0x82D8, 0x8250, 0x81C9, 0x8145, 0x80C2, 0x8040,
    0xFF02, 0xFD0E, 0xFB25, 0xF947, 0xF773, 0xF5AA, 0xF3EA, 0xF234,
    0xF087, 0xEEE3, 0xED47, 0xEBB3, 0xEA27, 0xE8A3, 0xE727, 0xE5B2,
    0xE443, 0xE2DC, 0xE17A, 0xE020, 0xDECB, 0xDD7D, 0xDC34, 0xDAF1,
    0xD9B3, 0xD87B, 0xD748, 0xD61A, 0xD4F1, 0xD3CD, 0xD2AD, 0xD192,
    0xD07B, 0xCF69, 0xCE5B, 0xCD51, 0xCC4A, 0xCB48, 0xCA4A, 0xC94F,
    0xC858, 0xC764, 0xC674, 0xC587, 0xC49D, 0xC3B7, 0xC2D4, 0xC1F4,
    0xC116, 0xC03C, 0xBF65, 0xBE90, 0xBDBE, 0xBCEF, 0xBC23, 0xBB59,
    0xBA91, 0xB9CC, 0xB90A, 0xB84A, 0xB78C, 0xB6D0, 0xB617, 0xB560
};
#endif

#if (!defined(OTG_HARD_SQRT) && !defined(OTG_SQRT)) || defined(OTG_DIV_IN_INTEGERS)
// a * b * 2^-32 of two 32 bit numbers, rounded down: one umull on a 32 bit cpu
static inline unsigned long long Mul32(unsigned long long a, unsigned long long b)
{
    return (((a & 0xFFFFFFFFull) * (b & 0xFFFFFFFFull)) >> 32);
}

// a * b * 2^-64 rounded down, up to 3 under: the low product is left out
static inline unsigned long long Mul64(unsigned long long a, unsigned long long b)
{
    const unsigned long long a_hi = (a >> 32);
    const unsigned long long a_lo = (a & 0xFFFFFFFFull);
    const unsigned long long b_hi = (b >> 32);
    const unsigned long long b_lo = (b & 0xFFFFFFFFull);
    return ((a_hi * b_hi) + ((a_hi * b_lo) >> 32) + ((a_lo * b_hi) >> 32));
}
#endif

#if !defined(OTG_HARD_SQRT) && !defined(OTG_SQRT)
// correctly rounded square root in integers, musl's method (Szabolcs Nagy, MIT licence): x = m * 4^e
// with m in [1, 4); a table guess of 1/sqrt(m), two goldschmidt steps in 32 bits and one in 64 put s
// just under sqrt(m), less than one unit of the last place; one exact square decides the rounding
double SoftSqrt(double x)
{
    DoubleBits b;
    b.d = x;

    const int negative = (int)(b.u >> 63);
    int exponent = (int)((b.u >> 52) & 0x7FFull);
    unsigned long long frac = (b.u & 0xFFFFFFFFFFFFFull);

    if ((x == 0.0) || ((exponent == 0x7FF) && ((frac != 0ull) || !negative)))
    {
        return x;       // +-0, NaN and +inf are their own root
    }
    if (negative)
    {
        return (x - x) / (x - x);       // negative or -inf: NaN
    }

    if (exponent == 0)      // subnormal: normalise the fraction, the exponent goes to 1 and below
    {
        exponent = 1;
        while ((frac & (1ull << 52)) == 0ull)
        {
            frac <<= 1;
            exponent--;
        }
        frac &= 0xFFFFFFFFFFFFFull;
    }

    const int odd = (int)((unsigned)exponent & 1u);        // biased exponent odd: m in [1, 2), even: m in [2, 4)
    unsigned long long m = ((frac << 11) | 0x8000000000000000ull);     // m in fixed point 2.62
    if (odd)
    {
        m >>= 1;
    }

    const unsigned long long three = 0xC0000000ull;        // 3 in 2.30
    unsigned long long r = ((unsigned long long)RsqrtTable[((unsigned)odd << 6) | (unsigned)(frac >> 46)] << 16);     // 1/sqrt(m) in 0.32
    unsigned long long s = Mul32((m >> 32), r);         // sqrt(m) in 2.30
    unsigned long long d = Mul32(s, r);
    unsigned long long u = (three - d);
    r = (Mul32(r, u) << 1);         // off by under 0x1.7bp-16
    s = (Mul32(s, u) << 1);
    d = Mul32(s, r);
    u = (three - d);
    r = (Mul32(r, u) << 1);         // off by under 0x1.3704p-29
    r = (r << 32);                  // 0.64: the last step in 64 bits
    s = Mul64(m, r);                // 2.62
    d = Mul64(s, r);
    u = ((three << 32) - d);
    s = Mul64(s, u);                // 3.61, -0x1p-57 < s - sqrt(m) < 0x1.8001p-61
    s = ((s - 2) >> 9);             // 12.52, s < sqrt(m) < s + 0x1.09p-52

    const unsigned long long d0 = ((m << 42) - (s * s));       // 2^104 m - (2^52 s)^2, exact modulo 2^64
    const unsigned long long d1 = (s - d0);                    // below zero when sqrt(m) lies past s + 1/2
    s += (d1 >> 63);                                           // to nearest: a root is never a tie
    b.u = ((s & 0xFFFFFFFFFFFFFull) | ((unsigned long long)((exponent + 1023) >> 1) << 52));
    return b.d;
}
#endif

#if defined(OTG_DIV_IN_INTEGERS)
// 2^16 / m over each 1/128 of m in [1, 2): 2 / (lo + hi) rounded, the first guess of the reciprocal,
// off by under 0x1.fe1p-9
static const unsigned short RecipTable[128] =
{
    0xFF01, 0xFD09, 0xFB19, 0xF930, 0xF74E, 0xF574, 0xF3A1, 0xF1D5,
    0xF00F, 0xEE50, 0xEC98, 0xEAE5, 0xE939, 0xE793, 0xE5F3, 0xE459,
    0xE2C5, 0xE136, 0xDFAC, 0xDE28, 0xDCA9, 0xDB2F, 0xD9BA, 0xD84A,
    0xD6DF, 0xD579, 0xD417, 0xD2BA, 0xD161, 0xD00D, 0xCEBD, 0xCD71,
    0xCC29, 0xCAE6, 0xC9A6, 0xC86A, 0xC733, 0xC5FE, 0xC4CE, 0xC3A1,
    0xC278, 0xC152, 0xC030, 0xBF11, 0xBDF6, 0xBCDD, 0xBBC8, 0xBAB6,
    0xB9A8, 0xB89C, 0xB793, 0xB68D, 0xB58A, 0xB48A, 0xB38D, 0xB292,
    0xB19B, 0xB0A6, 0xAFB3, 0xAEC3, 0xADD6, 0xACEB, 0xAC03, 0xAB1D,
    0xAA39, 0xA958, 0xA879, 0xA79C, 0xA6C2, 0xA5EA, 0xA514, 0xA440,
    0xA36E, 0xA29F, 0xA1D1, 0xA106, 0xA03C, 0x9F74, 0x9EAF, 0x9DEB,
    0x9D29, 0x9C69, 0x9BAB, 0x9AEE, 0x9A34, 0x997B, 0x98C4, 0x980E,
    0x975A, 0x96A8, 0x95F8, 0x9549, 0x949C, 0x93F0, 0x9346, 0x929D,
    0x91F6, 0x9150, 0x90AC, 0x9009, 0x8F68, 0x8EC8, 0x8E29, 0x8D8C,
    0x8CF0, 0x8C56, 0x8BBC, 0x8B24, 0x8A8E, 0x89F8, 0x8964, 0x88D2,
    0x8840, 0x87AF, 0x8720, 0x8692, 0x8605, 0x8579, 0x84EF, 0x8465,
    0x83DD, 0x8356, 0x82CF, 0x824A, 0x81C6, 0x8143, 0x80C1, 0x8040
};

// a * b of two 32 bit numbers, all 64 bits: one umull on a 32 bit cpu
static inline unsigned long long Mul32Full(unsigned long long a, unsigned long long b)
{
    return ((a & 0xFFFFFFFFull) * (b & 0xFFFFFFFFull));
}

// correctly rounded x / y in integers, both normal and the quotient normal: m = y's significand in
// [1, 2); a table guess of 1/m, two newton steps in 32 bits and one in 64 put r within 2^-59 of 1/m,
// x r within one of the quotient's 54 bit integer, one exact remainder puts it on it. a quotient of two 53
// bit significands is never a tie, so its 54th bit alone rounds it. a zero, a subnormal, an infinity
// or NaN, and a quotient that underflows or overflows go to the compiler's own division: the same bits
double SoftDiv(double x, double y)
{
    DoubleBits a;
    DoubleBits b;
    a.d = x;
    b.d = y;

    const int exp_x = (int)((a.u >> 52) & 0x7FFull);
    const int exp_y = (int)((b.u >> 52) & 0x7FFull);

    if ((exp_x == 0) || (exp_x == 0x7FF) || (exp_y == 0) || (exp_y == 0x7FF))
    {
        return x / y;       // a zero, subnormal, infinity or NaN on either side
    }

    const unsigned long long sig_x = ((a.u & 0xFFFFFFFFFFFFFull) | 0x10000000000000ull);       // the significands, 53 bits
    const unsigned long long sig_y = ((b.u & 0xFFFFFFFFFFFFFull) | 0x10000000000000ull);
    const int below = (sig_x < sig_y) ? 1 : 0;      // their quotient in (1/2, 1): one bit further down
    int exponent = ((exp_x - exp_y) + 1023) - below;

    if ((exponent < 1) || (exponent > 2046))
    {
        return x / y;       // underflows to a subnormal or zero, or overflows
    }

    const unsigned long long m = (sig_y >> 21);         // m in 1.31
    unsigned long long r = ((unsigned long long)RecipTable[(unsigned)((sig_y >> 45) & 0x7Full)] << 15);       // 1/m in 1.31
    unsigned long long e = (Mul32Full(m, r) >> 31);     // m r in 1.31, close to 1
    r = (Mul32Full(r, (0x100000000ull - e)) >> 31);     // r (2 - m r): off by under 0x1.fdp-17
    e = (Mul32Full(m, r) >> 31);
    r = (Mul32Full(r, (0x100000000ull - e)) >> 31);     // off by under 0x1.04p-30
    r = (r << 32);                                      // 1.63: the last step in 64 bits
    e = Mul64((sig_y << 11), r);                        // m r in 2.62
    r = (Mul64(r, (0x8000000000000000ull - e)) << 2);   // 1.63, off by under 0x1.e8p-60

    unsigned long long q = (Mul64((sig_x << 11), r) >> (9 - below));        // 2^(53 + below) sig_x / sig_y to the integer, within one
    const unsigned long long rem = ((sig_x << (53 + below)) - (q * sig_y));  // what that leaves, exact modulo 2^64

    if ((rem >> 63) != 0ull)        // one over: the remainder came out below zero
    {
        q--;
    }
    else if (rem >= sig_y)          // one under
    {
        q++;
    }

    q = ((q >> 1) + (q & 1ull));        // to nearest on the 54th bit: never a tie
    if (q == 0x20000000000000ull)       // rounded up to 2: the next binade
    {
        q >>= 1;
        exponent++;
        if (exponent > 2046)
        {
            return x / y;       // overflows
        }
    }
    a.u = (((a.u ^ b.u) & 0x8000000000000000ull) | ((unsigned long long)exponent << 52) | (q & 0xFFFFFFFFFFFFFull));
    return a.d;
}
#endif

typedef int TrajectoryMathNeverEmpty;      // iso c wants something in every file: with a hard root and division nothing above is compiled
