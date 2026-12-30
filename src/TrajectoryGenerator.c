#include "TrajectoryGenerator.h"
#include "TrajectoryMath.h"         // the arithmetic: no library at all, see there
#include "TrajectoryFilter.h"       // the bisections asked in float first, where the fpu is single precision only; nothing anywhere else

#define BISECTION_STEPS 15              // fixed cost, the jerk search runs every scan. internal, not in the header
#define JERK_RAISE_STEPS 20             // doublings tried for J_applicable when the parameter cannot hold the hardest stop: up to 2^20 x

// the jerk search's test, inlined into its loop: measured 8 % off a scan; and the brake tree into its
// two ways. BrakeOn itself is left to the compiler, forcing it in too measured slower. StopFits is kept
// a call: gcc inlined part of it into the scan, and every scan paid ~5 ns, J_applicable asked or not
#if defined(__GNUC__)
#define HOT_INLINE __attribute__((always_inline)) static inline
#define OUT_OF_LINE __attribute__((noinline)) static
#else
#define HOT_INLINE static inline
#define OUT_OF_LINE static
#endif

// zeroes the limits and puts back the two window defaults a C struct cannot carry on its own
void MotionConstraintsInit(MotionConstraints *limits)
{
    limits->MaxVelocity = 0.0;
    limits->MaxAcceleration = 0.0;
    limits->MaxDeceleration = 0.0;
    limits->Jerk = 0.0;
    limits->NegativeLimit = 0.0;
    limits->PositiveLimit = 0.0;
    limits->InPositionWindow = 1e-4;
    limits->InVelocityWindow = 1e-3;
}

// what a brake on (max_dec, jerk) needs that does not depend on the state. the jerk search asks for
// a brake distance on the same pair up to ~17 times a scan, so these are worked out once - each with
// exactly the expression the branches below write out, so the set and the branches give the same bits.
// a division by the jerk or max_dec is a multiply by its reciprocal, worked out once per pair (decided,
// user): without a double fpu a division is a soft call, and this changes the last bits only
typedef struct
{
    double max_dec;
    double jerk;
    double inv_jerk;            // 1 / jerk, 1 / max_dec and 1 / (2 * jerk): every division of the brake a multiply
    double inv_max_dec;
    double inv_two_jerk;
    double dec_sq_jerk;         // velocity above which a brake from a = 0 reaches max_dec
    double half_dec_sq_jerk;    // velocity the final jerk phase takes off, max_dec -> 0
    double t_dec;               // time for the acceleration 0 <-> max_dec
    double x_build;             // the jerk's share of the distance while 0 -> max_dec is built
    double v_build;             // velocity lost while 0 -> max_dec is built
    double x_release;           // distance of the final jerk phase, max_dec -> 0
    double two_jerk;            // 2 * jerk, 0.5 * jerk and jerk / 6: the leading factors of the jerk terms
    double half_jerk;
    double sixth_jerk;
} BrakeConstants;

static inline BrakeConstants MakeBrakeConstants(double max_dec, double jerk)
{
    BrakeConstants b;
    const double inv_jerk = Div(1.0, jerk);
    b.max_dec = max_dec;
    b.jerk = jerk;
    b.inv_jerk = inv_jerk;
    b.inv_max_dec = Div(1.0, max_dec);
#if defined(OTG_FLOAT_FILTER)
    b.two_jerk = Twice(jerk);
    b.inv_two_jerk = Half(inv_jerk);        // a power of two apart: the same bits as 1 / (2 jerk). a scan works out one or two brakes in double here: their other terms where they are used, no set
#else
    b.inv_two_jerk = Div(1.0, (2.0 * jerk));
    b.dec_sq_jerk = ((max_dec * max_dec) * inv_jerk);
    b.half_dec_sq_jerk = ((Half(max_dec) * max_dec) * inv_jerk);
    b.t_dec = (max_dec * inv_jerk);
    b.x_build = ((1.0 / 6.0) * jerk * b.t_dec * b.t_dec * b.t_dec);
    b.v_build = (Half(jerk) * b.t_dec * b.t_dec);
    b.x_release = ((1.0 / 6.0) * max_dec * b.t_dec * b.t_dec);
    b.two_jerk = (2.0 * jerk);
    b.half_jerk = Half(jerk);
    b.sixth_jerk = ((1.0 / 6.0) * jerk);
#endif
    return b;
}

// a term of the brake that depends on the pair alone: from the set when the caller made one (b), else
// worked out where it is used (b null: one brake, or a pair that changes every call). the same
// expression both ways, so the same bits
#define BRAKE_TERM(b, field, expr) (((b) != 0) ? ((b)->field) : (expr))

// distance the axis covers if it starts braking right now, until standstill. magnitude, always
// positive. only needs the state and the two limits the braking phases use, and their reciprocals.
// one tree, inlined into the two ways below; with b a constant there, each comes out as if written
// for its case alone
HOT_INLINE double BrakeBody(const BrakeConstants *b, double max_dec, double jerk, double inv_jerk, double inv_max_dec, double cur_vel, double cur_acc)
{
    const double acc_abs = Abs(cur_acc);
    const double vel_abs = Abs(cur_vel);

    double brake_distance = 0.0;        // distance i would cover if i braked right now
    double t1, t2, t3;          // phase durations
    double x1, x2, x3, x4;      // distance covered in each phase
    double v1, v2, v3;          // velocity at the end of each phase
    double signvelocity;        // jerk is applied opposite to the velocity

    if (cur_acc * cur_vel > 0.0)      // acceleration and velocity same direction ----- so we are speeding up
    {
        // first the speeding up has to be stopped, that is the acceleration has to be zeroed.
        signvelocity = (cur_vel < 0.0) ? 1 : -1;        // velocity direction matters for the jerk
        t1 = (acc_abs * inv_jerk);        // time it takes to zero the current acceleration
        x1 = (cur_vel * t1) + (Half(cur_acc) * t1 * t1) + (signvelocity * (1.0 / 6.0)) * jerk * t1 * t1 * t1;      //distance covered while the acceleration is zeroed
        v1 = cur_vel + (cur_acc * t1) + (Half(signvelocity) * jerk * t1 * t1);      // velocity reached once the acceleration is zero

        const double x1_abs = Abs(x1);     // the braking phases below run on magnitudes, same as the slowing down branch
        const double v1_abs = Abs(v1);

        if (v1_abs > BRAKE_TERM(b, dec_sq_jerk, ((max_dec * max_dec) * inv_jerk)))        // can the velocity reached at zero acceleration be killed without hitting max deceleration?
        {
            t2 = BRAKE_TERM(b, t_dec, (max_dec * inv_jerk));        // time for acceleration 0 -> -max_dec
            x2 = (v1_abs * t2) - BRAKE_TERM(b, x_build, ((1.0 / 6.0) * jerk * t2 * t2 * t2));     // distance covered in this phase
            v2 = v1_abs - BRAKE_TERM(b, v_build, (Half(jerk) * t2 * t2));       // velocity left once we sit on max_dec

            t3 = ((v2 - BRAKE_TERM(b, half_dec_sq_jerk, ((Half(max_dec) * max_dec) * inv_jerk))) * inv_max_dec);     // time spent at constant max_dec
            x3 = (v2 * t3) - (Half(max_dec) * t3 * t3);     // distance covered at constant deceleration
            v3 = v2 - (max_dec * t3);       // velocity left for the final jerk phase

            // Phase 4: acceleration -max_dec -> 0 (with jerk), velocity drops exactly to zero
            x4 = BRAKE_TERM(b, x_release, ((1.0 / 6.0) * max_dec * t2 * t2));

            brake_distance = x1_abs + x2 + x3 + x4;     // trapezoidal profile
        }
        else
        {
            // we never reach max_dec, triangular profile
            t2 = Sqrt((v1_abs * inv_jerk));       // duration of each jerk half
            x2 = v1_abs * t2;       // total distance of both halves

            brake_distance = x1_abs + x2;
        }
    }
    else if (cur_acc * cur_vel < 0.0)     // acceleration and velocity opposite directions ----- so we are slowing down
    {
        // we are already braking, everything below runs on magnitudes so brake_distance comes out positive
        double vel_critic;      // velocity that will be lost while pulling the acceleration to zero
        t3 = (acc_abs * inv_jerk);       // time it takes to zero the acceleration
        vel_critic = (acc_abs * t3) - (BRAKE_TERM(b, half_jerk, Half(jerk)) * t3 * t3);       // velocity calculation, magnitude like vel_abs

        if (vel_abs > vel_critic)       // if the velocity is enough to stop the acceleration
        {
            // we need to decide what kind of acceleration profile it has to draw.
            if (acc_abs < max_dec)
            {
                // we are under the deceleration limit, jerk can still push the deceleration up
                t1 = ((max_dec - acc_abs) * inv_jerk);        // time to raise the deceleration up to max_dec
                v1 = vel_abs - (acc_abs * t1) - (BRAKE_TERM(b, half_jerk, Half(jerk)) * t1 * t1);     // velocity left once we sit on max_dec

                if (v1 > BRAKE_TERM(b, half_dec_sq_jerk, ((Half(max_dec) * max_dec) * inv_jerk)))        // is there velocity left over the final jerk phase?
                {
                    // trapezoidal, max_dec is reached and held for a while
                    x1 = (vel_abs * t1) - (Half(acc_abs) * t1 * t1) - (BRAKE_TERM(b, sixth_jerk, ((1.0 / 6.0) * jerk)) * t1 * t1 * t1);     // distance covered while the deceleration is raised

                    t2 = ((v1 - BRAKE_TERM(b, half_dec_sq_jerk, ((Half(max_dec) * max_dec) * inv_jerk))) * inv_max_dec);     // time spent at constant max_dec
                    x2 = (v1 * t2) - (Half(max_dec) * t2 * t2);     // distance covered at constant deceleration
                    v2 = v1 - (max_dec * t2);       // velocity left for the final jerk phase

                    t3 = BRAKE_TERM(b, t_dec, (max_dec * inv_jerk));        // time for deceleration max_dec -> 0
                    x3 = BRAKE_TERM(b, x_release, ((1.0 / 6.0) * max_dec * t3 * t3));       // velocity drops exactly to zero here

                    brake_distance = x1 + x2 + x3;
                }
                else
                {
                    // triangular, max_dec is never reached, the deceleration peaks below it
                    double acc_peak = Sqrt((jerk * vel_abs) + (Half(acc_abs) * acc_abs));       // highest deceleration this profile reaches

                    t1 = ((acc_peak - acc_abs) * inv_jerk);       // time to raise the deceleration up to the peak
                    x1 = (vel_abs * t1) - (Half(acc_abs) * t1 * t1) - (BRAKE_TERM(b, sixth_jerk, ((1.0 / 6.0) * jerk)) * t1 * t1 * t1);     // distance covered while the deceleration is raised
                    v1 = vel_abs - (acc_abs * t1) - (BRAKE_TERM(b, half_jerk, Half(jerk)) * t1 * t1);     // velocity left at the peak

                    t2 = (acc_peak * inv_jerk);       // time for deceleration acc_peak -> 0
                    x2 = ((1.0 / 6.0) * acc_peak * t2 * t2);      // velocity drops exactly to zero here

                    brake_distance = x1 + x2;
                }
            }
            else if (acc_abs > max_dec)
            {
                // we are over the deceleration limit, jerk has to pull the deceleration back down to max_dec
                t1 = ((acc_abs - max_dec) * inv_jerk);        // time to lower the deceleration down to max_dec
                x1 = (vel_abs * t1) - (Half(acc_abs) * t1 * t1) + (BRAKE_TERM(b, sixth_jerk, ((1.0 / 6.0) * jerk)) * t1 * t1 * t1);        // distance covered while the deceleration is lowered
                v1 = vel_abs - (acc_abs * t1) + (BRAKE_TERM(b, half_jerk, Half(jerk)) * t1 * t1);     // velocity left once we sit on max_dec

                // vel_abs > vel_critic already guarantees v1 > 0.5*max_dec^2/jerk, so max_dec is always held
                t2 = ((v1 - BRAKE_TERM(b, half_dec_sq_jerk, ((Half(max_dec) * max_dec) * inv_jerk))) * inv_max_dec);     // time spent at constant max_dec
                x2 = (v1 * t2) - (Half(max_dec) * t2 * t2);     // distance covered at constant deceleration
                v2 = v1 - (max_dec * t2);       // velocity left for the final jerk phase

                t3 = BRAKE_TERM(b, t_dec, (max_dec * inv_jerk));        // time for deceleration max_dec -> 0
                x3 = BRAKE_TERM(b, x_release, ((1.0 / 6.0) * max_dec * t3 * t3));       // velocity drops exactly to zero here

                brake_distance = x1 + x2 + x3;
            }
            else
            {
                // we already sit exactly on max_dec, no jerk phase needed to get there
                t2 = ((vel_abs - BRAKE_TERM(b, half_dec_sq_jerk, ((Half(max_dec) * max_dec) * inv_jerk))) * inv_max_dec);        // time spent at constant max_dec
                x2 = (vel_abs * t2) - (Half(max_dec) * t2 * t2);        // distance covered at constant deceleration
                v2 = vel_abs - (max_dec * t2);      // velocity left for the final jerk phase

                t3 = BRAKE_TERM(b, t_dec, (max_dec * inv_jerk));        // time for deceleration max_dec -> 0
                x3 = BRAKE_TERM(b, x_release, ((1.0 / 6.0) * max_dec * t3 * t3));       // velocity drops exactly to zero here

                brake_distance = x2 + x3;
            }
        }
        else if (vel_abs < vel_critic)      // if the velocity is NOT enough to stop the acceleration
        {
            // we are over braking, the velocity hits zero before the deceleration can be zeroed
            double t_root1, t_root2;        // 0 = vel_abs - acc_abs*t + 0.5*jerk*t^2
            int solved = solveQuadratic(BRAKE_TERM(b, half_jerk, Half(jerk)), -acc_abs, vel_abs, &t_root1, &t_root2);

            if (solved)
            {
                t1 = dmin(t_root1, t_root2);        // the first time the velocity reaches zero
            }
            else
            {
                t1 = (acc_abs * inv_jerk);        // cannot happen while vel_abs < vel_critic, the discriminant stays positive
            }

            x1 = (vel_abs * t1) - (Half(acc_abs) * t1 * t1) + (BRAKE_TERM(b, sixth_jerk, ((1.0 / 6.0) * jerk)) * t1 * t1 * t1);     // distance covered until standstill

            brake_distance = x1;
        }
        else        // if the velocity is exactly enough to stop the acceleration
        {
            // zeroing the deceleration lands the velocity exactly on zero, nothing else to do
            t1 = (acc_abs * inv_jerk);        // time for deceleration acc_abs -> 0
            x1 = ((1.0 / 6.0) * acc_abs * t1 * t1);       // velocity drops exactly to zero here

            brake_distance = x1;
        }
    }
    else        // velocity or acceleration is zero ----- constant velocity or standing still
    {
        if ((vel_abs == 0.0) && (acc_abs == 0.0))
        {
            // standing still, there is nothing to brake
            brake_distance = 0.0;
        }
        else if (acc_abs == 0.0)
        {
            // constant velocity, the braking profile starts straight from vel_abs
            if (vel_abs > BRAKE_TERM(b, dec_sq_jerk, ((max_dec * max_dec) * inv_jerk)))     // is max_dec reached at all?
            {
                t1 = BRAKE_TERM(b, t_dec, (max_dec * inv_jerk));        // time for acceleration 0 -> -max_dec
                x1 = (vel_abs * t1) - BRAKE_TERM(b, x_build, ((1.0 / 6.0) * jerk * t1 * t1 * t1));        // distance covered while the deceleration is raised
                v1 = vel_abs - BRAKE_TERM(b, v_build, (Half(jerk) * t1 * t1));      // velocity left once we sit on max_dec

                t2 = ((v1 - BRAKE_TERM(b, half_dec_sq_jerk, ((Half(max_dec) * max_dec) * inv_jerk))) * inv_max_dec);     // time spent at constant max_dec
                x2 = (v1 * t2) - (Half(max_dec) * t2 * t2);     // distance covered at constant deceleration

                t3 = BRAKE_TERM(b, t_dec, (max_dec * inv_jerk));        // time for deceleration max_dec -> 0
                x3 = BRAKE_TERM(b, x_release, ((1.0 / 6.0) * max_dec * t3 * t3));       // velocity drops exactly to zero here

                brake_distance = x1 + x2 + x3;      // trapezoidal profile
            }
            else
            {
                // we never reach max_dec, triangular profile
                t1 = Sqrt((vel_abs * inv_jerk));      // duration of each jerk half
                x1 = vel_abs * t1;      // total distance of both halves

                brake_distance = x1;
            }
        }
        else
        {
            // standing still but the acceleration is not zero, the axis is about to run away.
            // the jerk has to kill that acceleration first and the axis picks up velocity on the way
            t1 = (acc_abs * inv_jerk);        // time it takes to zero the current acceleration
            x1 = ((1.0 / 3.0) * acc_abs * t1 * t1);       // distance covered while the acceleration is zeroed
            v1 = (Half(acc_abs) * t1);      // velocity picked up on the way, magnitude

            if (v1 > BRAKE_TERM(b, dec_sq_jerk, ((max_dec * max_dec) * inv_jerk)))      // is max_dec reached at all?
            {
                t2 = BRAKE_TERM(b, t_dec, (max_dec * inv_jerk));        // time for acceleration 0 -> -max_dec
                x2 = (v1 * t2) - BRAKE_TERM(b, x_build, ((1.0 / 6.0) * jerk * t2 * t2 * t2));     // distance covered while the deceleration is raised
                v2 = v1 - BRAKE_TERM(b, v_build, (Half(jerk) * t2 * t2));       // velocity left once we sit on max_dec

                t3 = ((v2 - BRAKE_TERM(b, half_dec_sq_jerk, ((Half(max_dec) * max_dec) * inv_jerk))) * inv_max_dec);     // time spent at constant max_dec
                x3 = (v2 * t3) - (Half(max_dec) * t3 * t3);     // distance covered at constant deceleration

                x4 = BRAKE_TERM(b, x_release, ((1.0 / 6.0) * max_dec * t2 * t2));       // velocity drops exactly to zero here

                brake_distance = x1 + x2 + x3 + x4;     // trapezoidal profile
            }
            else
            {
                // we never reach max_dec, triangular profile
                t2 = Sqrt((v1 * inv_jerk));       // duration of each jerk half
                x2 = v1 * t2;       // total distance of both halves

                brake_distance = x1 + x2;
            }
        }
    }

    (void)v3;       // written by the trapezoidal branch, kept so the phase list stays complete

    return brake_distance;
}

#if defined(OTG_FLOAT_FILTER)
// with the filter neither way below runs often: one copy of the tree for both
OUT_OF_LINE double BrakeWith(double max_dec, double jerk, double inv_jerk, double inv_max_dec, double cur_vel, double cur_acc)
{
    return BrakeBody(0, max_dec, jerk, inv_jerk, inv_max_dec, cur_vel, cur_acc);
}
#endif

// one pair, many states: the jerk search, the park, the entry brake distance. the hot path of the core
static double BrakeOn(const BrakeConstants *b, double cur_vel, double cur_acc)
{
#if defined(OTG_FLOAT_FILTER)
    return BrakeWith(b->max_dec, b->jerk, b->inv_jerk, b->inv_max_dec, cur_vel, cur_acc);
#else
    return BrakeBody(b, b->max_dec, b->jerk, b->inv_jerk, b->inv_max_dec, cur_vel, cur_acc);
#endif
}

// a pair asked once, or one that changes every call (StopFits): the two reciprocals worked out here,
// every other term where its branch needs it - a full set there measured 6 % on the worst scans
static double CalcBrakeDistance(double cur_vel, double cur_acc, double max_dec, double jerk)
{
#if defined(OTG_FLOAT_FILTER)
    return BrakeWith(max_dec, jerk, Div(1.0, jerk), Div(1.0, max_dec), cur_vel, cur_acc);
#else
    return BrakeBody(0, max_dec, jerk, Div(1.0, jerk), Div(1.0, max_dec), cur_vel, cur_acc);
#endif
}

// the external entry
double BrakeDistance(double cur_vel, double cur_acc, double max_dec, double jerk)
{
    return CalcBrakeDistance(cur_vel, cur_acc, max_dec, jerk);
}

// one scan turned into the direction it is solved in: the state in that frame, the bounds on its
// acceleration, the target and the software limits. built once per scan, read by every jerk tried
typedef struct
{
    double cur_pos;             // world coordinates, the sign is put back on the way out
    double dir;                 // the direction the scan is solved in
    double vel_dir;             // velocity in that direction
    double acc_dir;             // acceleration in that direction
    double dt;
    double vel_base;            // leading terms of the end-of-scan polynomials, the same for every jerk tried
    double pos_base;
    double half_dt_sq;          // dt^2 / 2 and dt^3 / 6, the factors of the jerk in the end-of-scan velocity and position
    double sixth_dt_cu;
    double diff_pos;            // distance left to the target, negative when there is no target
    double max_dec;
    double max_vel;             // MaxVelocity: the bound the other way, where a turned axis may not settle past
    double acc_limit_up;        // highest acceleration the scan may end with
    double acc_floor;           // lowest
    int limits_on;
    double neg_limit;
    double pos_limit;
    double breach_now;          // how far outside a software limit the axis already is
    int brake_down;            // the axis moves along the frame, so braking it is a negative jerk
} ScanFrame;

static ScanFrame MakeFrame(const MotionState *state, const MotionConstraints *limits, double deltaTime,
                           double dir, double diff_pos, double max_acc, double max_dec)
{
    ScanFrame f;
    f.cur_pos = state->Position;
    f.dir = dir;
    f.vel_dir = state->Velocity * dir;
    f.acc_dir = state->Acceleration * dir;
    f.dt = deltaTime;

    // loop invariants of the three polynomials. the leading terms split off without regrouping: the
    // originals sum left to right. the powers of dt are regrouped (decided, user): j * (dt^2 / 2) in
    // the search, ((0.5 * j) * dt) * dt in the integration, so the two may differ in the last bit
    f.vel_base = f.vel_dir + (f.acc_dir * deltaTime);
    f.pos_base = (f.vel_dir * deltaTime) + (Half(f.acc_dir) * deltaTime * deltaTime);
    f.half_dt_sq = (Half(deltaTime) * deltaTime);
    f.sixth_dt_cu = ((1.0 / 6.0) * deltaTime * deltaTime * deltaTime);
    f.diff_pos = diff_pos;
    f.max_dec = max_dec;
    f.max_vel = limits->MaxVelocity;

    f.acc_limit_up = (f.vel_dir < 0.0) ? max_dec : max_acc;         // an acceleration along the frame speeds the axis up unless it is still running the other way
    f.acc_floor = -((f.vel_dir > 0.0) ? max_dec : max_acc);         // one against it slows the axis down unless it is still running the other way

    // software limits: the room J_applicable's stop has to them, and how far outside the axis already is.
    // the search does not ask them, they are kept by clamping the goal (Scan)
    f.limits_on = (limits->PositiveLimit > limits->NegativeLimit);
    f.neg_limit = limits->NegativeLimit;
    f.pos_limit = limits->PositiveLimit;
    f.breach_now = f.limits_on ? dmax(0.0, dmax(f.neg_limit - f.cur_pos, f.cur_pos - f.pos_limit)) : 0.0;
    f.brake_down = ((f.vel_dir > 0.0) || ((f.vel_dir == 0.0) && (f.acc_dir > 0.0)));      // standing, the acceleration says which way it is about to go

    return f;
}

// whether the end-of-scan state jerk_try leads to still honours the velocity bound and the target,
// with every brake after it planned on jerk. the software limits are not asked: they are kept by
// clamping the goal (Scan), a test here would fail for a jerk too small and break the search's
// one-interval assumption. the acceleration bounds are not asked either: the search solves them for
// the jerk before it tries one. every quantity is worked out
// only once the tests before it have passed: a jerk that already fails never pays for the rest
// settled: that test was answered already. margin, when asked for: what the stop leaves of the way to the
// target, written only where the brake was worked out
HOT_INLINE int JerkHolds(const ScanFrame *f, const BrakeConstants *b, double jerk_try, double vel_bound, int settled, double *margin)
{
    const double dt = f->dt;
    const double acc_end = f->acc_dir + (jerk_try * dt);
    const double vel_end = f->vel_base + (jerk_try * f->half_dt_sq);
    const int has_target = (f->diff_pos >= 0.0);

    const int settles = settled || ((vel_end + ((acc_end * Abs(acc_end)) * b->inv_two_jerk)) <= vel_bound);       // where the velocity settles once that acceleration is nulled

    if (!settles)
    {
        return 0;
    }
    if (!has_target)        // nothing to stop on, the brake distance is never asked for
    {
        return 1;
    }

    const double pos_end = f->pos_base + (jerk_try * f->sixth_dt_cu);
    const double diff_end = (f->diff_pos - pos_end);        // distance still left to the target after this scan

    if (!(diff_end >= 0.0))     // past the target by the end of the scan: no stop brings that back
    {
        return 0;
    }

    const double brake_end = BrakeOn(b, vel_end, acc_end);
    double reach_end;       // furthest the stop gets towards the target, from pos_end

    if (vel_end >= 0.0)     // running towards the target: the stop ends ahead, a turn after it only goes away
    {
        reach_end = brake_end;
    }
    else        // running away
    {
        const double acc_turn_sq = (acc_end * acc_end) - (b->two_jerk * (-vel_end));      // acceleration left when the velocity reaches zero, squared

        if ((acc_end > 0.0) && (acc_turn_sq > 0.0))       // braked too hard: turns round with an acceleration still on
        {
            reach_end = (-brake_end) + BrakeOn(b, 0.0, Sqrt(acc_turn_sq));      // back from the turn until the acceleration is null and braked
        }
        else        // the stop ends behind with nothing left to turn it round
        {
            reach_end = (-brake_end);
        }
    }

    if (margin != 0)
    {
        *margin = (diff_end - reach_end);
    }
    return (reach_end <= diff_end);
}

#if defined(OTG_FLOAT_FILTER)

// JerkHolds in double, its settling test already answered, kept a call: the few jerks too close to the
// target for the float. margin: the room left over, where the brake was worked out
OUT_OF_LINE int JerkReachesExact(const ScanFrame *f, const BrakeConstants *b, double jerk_try, double *margin)
{
    return JerkHolds(f, b, jerk_try, 0.0, 1, margin);
}

// a margin worked out in double at one jerk of the bracket, and its slope over the whole bracket: by the mean
// value theorem the margin at any other jerk of it is margin - slope * (jerk - at), somewhere in those bounds
typedef struct
{
    int known;
    int sharp;          // the slope is known well: where the line cannot tell, the float cannot either
    Approx at;
    Approx margin;
    Approx slope;
} FilterLine;

// the sign of the margin at jerk: 1 holds, -1 does not, 0 too close to tell
static inline int LineSign(const FilterLine *line, Approx jerk)
{
    return SignA(SubA(line->margin, MulA(line->slope, SubA(jerk, line->at))));
}

// what the filter needs of the frame and the brake pair, once per search
typedef struct
{
    Approx acc_dir;
    Approx vel_base;
    Approx pos_base;
    Approx dt;
    Approx half_dt_sq;
    Approx sixth_dt_cu;
    Approx diff_pos;
    Approx vel_bound;
    FilterBrakeSet brake;
    FilterLine settle;      // vel_bound less the settling velocity
    FilterLine reach;       // the room left to the target less the way the stop gets
    double reach_at;        // the jerk that one was worked out at
} FilterFrame;

static FilterFrame MakeFilterFrame(const ScanFrame *f, const BrakeConstants *b, double vel_bound)
{
    FilterFrame q;
    const Approx dec = ApproxOf(b->max_dec);
    const Approx jerk = ApproxOf(b->jerk);
    q.acc_dir = ApproxOf(f->acc_dir);
    q.vel_base = ApproxOf(f->vel_base);
    q.pos_base = ApproxOf(f->pos_base);
    q.dt = ApproxOf(f->dt);
    q.half_dt_sq = ApproxOf(f->half_dt_sq);
    q.sixth_dt_cu = ApproxOf(f->sixth_dt_cu);
    q.diff_pos = ApproxOf(f->diff_pos);
    q.vel_bound = ApproxOf(vel_bound);
    q.brake = MakeFilterBrake(dec, jerk, InverseA(dec), InverseA(jerk));
    q.settle.known = 0;
    q.reach.known = 0;
    return q;
}

// the settling test of JerkHolds in double, and the line through it for the rest of the bracket [jerk_lo, jerk_hi]
OUT_OF_LINE int SettlesExact(FilterFrame *q, const ScanFrame *f, const BrakeConstants *b, double jerk_try, double vel_bound, double jerk_lo, double jerk_hi)
{
    const double acc_end = f->acc_dir + (jerk_try * f->dt);
    const double vel_end = f->vel_base + (jerk_try * f->half_dt_sq);
    const double settle = (vel_end + ((acc_end * Abs(acc_end)) * b->inv_two_jerk));

    const Approx range = RangeA(jerk_lo, jerk_hi);
    const Approx acc = AbsA(AddA(q->acc_dir, MulA(range, q->dt)));
    q->settle.known = 1;
    q->settle.at = ApproxOf(jerk_try);
    q->settle.margin = ApproxOf(vel_bound - settle);
    q->settle.margin.e += (FILTER_EXACT_ROUND * (((AbsF(q->vel_base.v) + AbsF(range.v * q->half_dt_sq.v)) + AbsF(q->vel_bound.v))
                                                 + (((acc.v * acc.v) + (q->acc_dir.v * q->acc_dir.v)) * q->brake.inv_jerk.v)));
    q->settle.slope = AddA(q->half_dt_sq, MulA(MulA(acc, q->brake.inv_jerk), q->dt));       // d/djerk of vel' + a'|a'| / (2 J)

    return (settle <= vel_bound);
}

// the slope of the target test's margin over the jerks [low, high]: 0 when nothing is known of it
static int ReachSlope(const FilterFrame *q, double low, double high, Approx *slope, Approx *by_vel, Approx *by_acc)
{
    const Approx range = RangeA(low, high);
    const Approx acc = AddA(q->acc_dir, MulA(range, q->dt));
    const Approx vel = AddA(q->vel_base, MulA(range, q->half_dt_sq));

    if (!FilterBrakeSlopes(&q->brake, vel, acc, by_vel, by_acc))
    {
        return 0;
    }
    *slope = AddA(AddA(q->sixth_dt_cu, MulA(q->half_dt_sq, *by_vel)), MulA(q->dt, *by_acc));
    return 1;
}

// the target test of JerkHolds in double, and the line through it
OUT_OF_LINE int ReachesExact(FilterFrame *q, const ScanFrame *f, const BrakeConstants *b, double jerk_try, double jerk_lo, double jerk_hi)
{
    double margin = FILTER_NO_MARGIN;      // stays where the scan itself runs past the target: no margin, so no line
    const int holds = JerkReachesExact(f, b, jerk_try, &margin);
    Approx by_vel;
    Approx by_acc;

    q->reach.known = (margin != FILTER_NO_MARGIN) && ReachSlope(q, jerk_lo, jerk_hi, &q->reach.slope, &by_vel, &by_acc);

    if (q->reach.known)
    {
        const float jerk_abs = dmaxf(AbsF((float)jerk_lo), AbsF((float)jerk_hi));
        q->reach.sharp = (q->reach.slope.e < (0.25f * AbsF(q->reach.slope.v)));
        q->reach.at = ApproxOf(jerk_try);
        q->reach.margin = ApproxOf(margin);
        q->reach.margin.e += (FILTER_EXACT_ROUND * (((2.0f * ((q->diff_pos.v + AbsF(q->pos_base.v)) + (jerk_abs * q->sixth_dt_cu.v))) + AbsF(q->reach.margin.v))
                                                    + (((AbsF(by_vel.v) + by_vel.e) * (AbsF(q->vel_base.v) + (jerk_abs * q->half_dt_sq.v)))
                                                       + ((AbsF(by_acc.v) + by_acc.e) * (AbsF(q->acc_dir.v) + (jerk_abs * q->dt.v))))));
        q->reach_at = jerk_try;
    }
    return holds;
}

// JerkHolds for a jerk inside the bracket [jerk_lo, jerk_hi], each of its tests asked in float first: the same
// answer, always. a test the float cannot settle is worked out in double, and from then on along its line
static int JerkHoldsFiltered(FilterFrame *q, const ScanFrame *f, const BrakeConstants *b, double jerk_try, double vel_bound, double jerk_lo, double jerk_hi)
{
    const Approx jerk = ApproxOf(jerk_try);
    const Approx acc_end = AddA(q->acc_dir, MulA(jerk, q->dt));
    const Approx vel_end = AddA(q->vel_base, MulA(jerk, q->half_dt_sq));
    const Approx acc_abs = AbsA(acc_end);
    int sign;       // 1 the margin asked about is above zero, -1 below, 0 too close to tell

    if (q->settle.known)
    {
        sign = LineSign(&q->settle, jerk);
    }
    else
    {
        sign = SignA(SubA(q->vel_bound, AddA(vel_end, MulA(MulA(acc_end, acc_abs), q->brake.half_inv_jerk))));
    }
    if ((sign < 0) || ((sign == 0) && !SettlesExact(q, f, b, jerk_try, vel_bound, jerk_lo, jerk_hi)))
    {
        return 0;
    }
    if (!(f->diff_pos >= 0.0))      // nothing to stop on
    {
        return 1;
    }

    const Approx diff_end = SubA(q->diff_pos, AddA(q->pos_base, MulA(jerk, q->sixth_dt_cu)));
    const int diff_sign = SignA(diff_end);
    const int vel_sign = SignA(vel_end);
    const int acc_sign = SignA(acc_end);

    if (diff_sign < 0)
    {
        return 0;
    }
    if (q->reach.known && ((diff_sign > 0) || (vel_sign > 0)))       // running towards it a stop that fits ends short of it, and so does the scan
    {
        sign = LineSign(&q->reach, jerk);

        if (sign != 0)
        {
            return (sign > 0);
        }
        if (q->reach.sharp)
        {
            return ReachesExact(q, f, b, jerk_try, jerk_lo, jerk_hi);
        }

        // the bracket reaches over an edge the slope jumps at: its slope between the two jerks alone
        FilterLine between = q->reach;
        Approx by_vel;
        Approx by_acc;

        if (ReachSlope(q, dmin(jerk_try, q->reach_at), dmax(jerk_try, q->reach_at), &between.slope, &by_vel, &by_acc))
        {
            sign = LineSign(&between, jerk);

            if (sign != 0)
            {
                return (sign > 0);
            }
        }
    }
    if (diff_sign > 0)
    {
        Approx reach = UnknownA();      // furthest the stop gets towards the target

        if (acc_sign > 0)       // towards the target: running that way or not yet, the acceleration nulled and then the brake
        {
            const int turned = (vel_sign > 0) ? 1 : SignA(AddA(vel_end, MulA(MulA(acc_abs, acc_abs), q->brake.half_inv_jerk)));

            if (turned < 0)     // the stop ends behind, short of any target ahead
            {
                return 1;
            }
            if (turned > 0)
            {
                reach = FilterBrake(&q->brake, FILTER_SPEEDING, vel_end, acc_end);
            }
        }
        else if (vel_sign > 0)
        {
            reach = FilterBrake(&q->brake, (acc_sign < 0) ? FILTER_SLOWING : FILTER_SPEEDING, vel_end, (acc_sign < 0) ? acc_abs : acc_end);
        }
        else if ((vel_sign < 0) && (acc_sign < 0))      // running away and speeding up
        {
            return 1;
        }
        sign = SignA(SubA(diff_end, reach));

        if (sign != 0)
        {
            return (sign > 0);
        }
    }
    return ReachesExact(q, f, b, jerk_try, jerk_lo, jerk_hi);
}

// whether the smaller root of ScanStep's no-turn quadratic (vel its velocity term) is certainly not inside
// (jerk_bottom, jerk_top]: then solving it in double would change nothing
static int FloorOutside(const FilterFrame *q, Approx vel, double jerk_bottom, double jerk_top)
{
    const Approx dt_sq = ScaleA(q->half_dt_sq, 2.0f);
    const Approx g_b = SubA(MulA(ScaleA(q->acc_dir, 2.0f), q->dt), MulA(q->brake.jerk, dt_sq));
    const Approx g_c = SubA(MulA(q->acc_dir, q->acc_dir), MulA(q->brake.two_jerk, vel));
    const Approx g_disc = SubA(MulA(g_b, g_b), MulA(ScaleA(dt_sq, 4.0f), g_c));
    const int sign = SignA(g_disc);

    if (sign <= 0)
    {
        return (sign < 0);      // no real root
    }
    const Approx minus_root = MulA(AddA(g_b, SqrtA(g_disc)), InverseA(ScaleA(dt_sq, 2.0f)));

    return ((SignA(AddA(minus_root, ApproxOf(jerk_bottom))) > 0)        // the root below the bottom
            || (SignA(AddA(minus_root, ApproxOf(jerk_top))) < 0));      // or above the top
}

#endif

// whether the hardest stop on (max_dec, jerk) keeps to what lies ahead, worked out in the direction the
// axis moves (vel_way >= 0, acc_way positive while it speeds up): the brake within room plus slack, and
// the turn too: braked too hard, it reaches v = 0 with an acceleration still on. running away, the way
// back from there has to stop on the target, diff_pos away (the stop test of JerkHolds); running towards
// it, there may be no way back beyond slack - the turn throws it away from the target. with no target
// (room_behind >= 0) the way back may not run past the software limit behind, room_behind away
OUT_OF_LINE int StopFits(const ScanFrame *f, double vel_way, double acc_way, double max_dec, double jerk, double room, double room_behind, int away, double slack)
{
    const double brake = CalcBrakeDistance(vel_way, acc_way, max_dec, jerk);

    if (brake > (room + slack))     // runs on past what lies ahead
    {
        return 0;
    }
    const double acc_turn_sq = (acc_way * acc_way) - (Twice(jerk) * vel_way);       // acceleration left when the velocity reaches zero, squared

    if ((acc_way < 0.0) && (acc_turn_sq > 0.0) && ((f->diff_pos >= 0.0) || (room_behind >= 0.0)))     // braked too hard: turns round with an acceleration still on
    {
        const double way_back = CalcBrakeDistance(0.0, Sqrt(acc_turn_sq), max_dec, jerk);       // from the turn until that acceleration is null and braked

        if (f->diff_pos < 0.0)      // no target: the way back may not run past the limit behind
        {
            return (((-brake) + way_back) <= (room_behind + slack));
        }
        if (away && (((-brake) + way_back) > (f->diff_pos + slack)))     // running away: the way back cannot stop on the target
        {
            return 0;
        }
        if (!away && (way_back > slack))       // running towards it: turns short of it and runs away again, a stop that is no stop
        {
            return 0;
        }
    }
    return 1;
}

#if defined(OTG_FLOAT_FILTER)

// the stop StopFits is asked about, for the filter: everything but the pair and the slack
typedef struct
{
    FilterKind kind;
    int known;          // the axis moves: the branch of the brake is known from its signs
    Approx vel_way;
    Approx acc_abs;
    Approx room;
    Approx room_behind;
    Approx diff_pos;
    int on_dec;         // a bisection for the deceleration, the jerk and the slack fixed, is running
    int cut_known;      // in it, the room left at one deceleration, and how much max_dec lengthens the brake there
    Approx cut_margin;
    Approx cut_at;
} FilterStop;

static FilterStop MakeFilterStop(const ScanFrame *f, double vel_way, double acc_way, double room, double room_behind)
{
    FilterStop q;
    const double sign = acc_way * vel_way;        // the test the brake branches on
    q.known = ((vel_way != 0.0) || (acc_way != 0.0));
    q.kind = (sign > 0.0) ? FILTER_SPEEDING : ((sign < 0.0) ? FILTER_SLOWING : ((acc_way == 0.0) ? FILTER_CRUISING : FILTER_STANDING));
    q.vel_way = ApproxOf(vel_way);
    q.acc_abs = AbsA(ApproxOf(acc_way));
    q.room = ApproxOf(room);
    q.room_behind = ApproxOf(room_behind);
    q.diff_pos = ApproxOf(f->diff_pos);
    q.on_dec = 0;
    q.cut_known = 0;
    return q;
}

// the brake of StopFits in double against the room. in a bisection for the deceleration it also settles the rest of
// it: from here on only how much max_dec lengthens the brake changes, and that is known closely in float
OUT_OF_LINE int StopsExact(FilterStop *q, const FilterBrakeSet *pair, double vel_way, double acc_way, double max_dec, double jerk, double room, double slack)
{
    const double brake = CalcBrakeDistance(vel_way, acc_way, max_dec, jerk);
    const double ahead = (room + slack);

    if (q->on_dec)
    {
        q->cut_known = FilterCut(pair, q->kind, q->vel_way, q->acc_abs, &q->cut_at);
        q->cut_margin = ApproxOf(ahead - brake);
        q->cut_margin.e += (FILTER_EXACT_ROUND * ((2.0f * ApproxOf(ahead).v) + AbsF(q->cut_margin.v)));
    }
    return !(brake > ahead);
}

// StopFits, asked in float first: the same answer, always
static int StopFitsFiltered(FilterStop *q, const ScanFrame *f, double vel_way, double acc_way, double max_dec, double jerk, double room, double room_behind, int away, double slack)
{
    if (!q->known)
    {
        return StopFits(f, vel_way, acc_way, max_dec, jerk, room, room_behind, away, slack);
    }

    const Approx dec_a = ApproxOf(max_dec);
    const Approx jerk_a = ApproxOf(jerk);
    const Approx slack_a = ApproxOf(slack);
    const FilterBrakeSet pair = MakeFilterBrake(dec_a, jerk_a, InverseA(dec_a), InverseA(jerk_a));
    Approx cut;
    int sign = 0;

    if (q->cut_known && FilterCut(&pair, q->kind, q->vel_way, q->acc_abs, &cut))
    {
        sign = SignA(SubA(q->cut_margin, SubA(cut, q->cut_at)));
    }
    if (sign == 0)
    {
        sign = SignA(SubA(AddA(q->room, slack_a), FilterBrake(&pair, q->kind, q->vel_way, q->acc_abs)));
    }
    if ((sign < 0) || ((sign == 0) && !StopsExact(q, &pair, vel_way, acc_way, max_dec, jerk, room, slack)))      // runs on past what lies ahead
    {
        return 0;
    }
    if (!((acc_way < 0.0) && ((f->diff_pos >= 0.0) || (room_behind >= 0.0))))        // no turn to ask about
    {
        return 1;
    }

    // the way back after a turn. seen from the other side it is a speeding up from a velocity below zero, the
    // turn and all: what it gets past here is that reach, on its own only the part after the turn
    const Approx acc_turn_sq = SubA(MulA(q->acc_abs, q->acc_abs), MulA(pair.two_jerk, q->vel_way));
    const int turns = SignA(acc_turn_sq);

    if (turns < 0)
    {
        return 1;
    }
    if (turns > 0)
    {
        const int no_target = (f->diff_pos < 0.0);
        Approx back = q->vel_way;
        Approx left;        // of the room the way back has

        if (!away && !no_target)      // running towards the target: none but the slack
        {
            left = SubA(slack_a, FilterBrake(&pair, FILTER_STANDING, q->vel_way, SqrtA(acc_turn_sq)));
        }
        else
        {
            back.v = -back.v;
            left = SubA(AddA(no_target ? q->room_behind : q->diff_pos, slack_a), FilterBrake(&pair, FILTER_SPEEDING, back, q->acc_abs));
        }
        sign = SignA(left);

        if (sign != 0)
        {
            return (sign > 0);
        }
    }
    return StopFits(f, vel_way, acc_way, max_dec, jerk, room, room_behind, away, slack);
}

#define STOP_FITS(...) StopFitsFiltered(stop, f, __VA_ARGS__)      // with the stop made for the filter, handed down as stop
#define STOP_PARAM , FilterStop *stop
#define STOP_ARG , stop
#define STOP_ON_DEC(on) (stop->on_dec = (on))
#else
#define STOP_FITS(...) StopFits(f, __VA_ARGS__)
#define STOP_PARAM
#define STOP_ARG
#define STOP_ON_DEC(on) ((void)0)
#endif

// the smallest value in [fails, holds] whose hardest stop keeps to what lies ahead, by bisection: the
// jerk (on_jerk) on the deceleration other, or the deceleration on the jerk other - the brake distance
// and the way back only fall as either grows. bisection's last midpoint below holds is asked first:
// when it fails so does every one below it and holds is the answer - the common case, kept scan after scan
static double LeastFitting(const ScanFrame *f STOP_PARAM, double vel_way, double acc_way, int on_jerk, double fails, double holds,
                           double other, double room, double room_behind, int away)
{
    double last_mid = fails;        // the last midpoint the bisection asks when every one fails

    for (int i = 0; i < BISECTION_STEPS; i++)
    {
        last_mid = Half(last_mid + holds);        // the expression the bisection writes, so the same bits
    }

    STOP_ON_DEC(!on_jerk);

    if (!STOP_FITS(vel_way, acc_way, on_jerk ? other : last_mid, on_jerk ? last_mid : other, room, room_behind, away, 0.0))
    {
        return holds;       // nothing left to bisect
    }

    for (int i = 0; (i < BISECTION_STEPS) && (fails < holds); i++)
    {
        const double mid = Half(fails + holds);

        if (STOP_FITS(vel_way, acc_way, on_jerk ? other : mid, on_jerk ? mid : other, room, room_behind, away, 0.0))
        {
            holds = mid;
        }
        else
        {
            fails = mid;
        }
    }
    return holds;
}

// the jerk the scan is solved with, J_applicable, and through dec_app the deceleration. each is the
// parameter unless a lowered one cannot take over yet. the jerk for the velocity: lowered with an
// acceleration on, nulling it takes longer and the velocity runs on past MaxVelocity - or, braking,
// turns and runs back past it - so it is the smallest jerk that holds MaxVelocity. for the stop
// (decided, user): a lowered Jerk or MaxDeceleration whose hardest stop ends past the target or a
// software limit is not taken over, just enough of the old one - never above what the last scan was
// solved with (jerk_cap, dec_cap) - the jerk giving way first. so the axis keeps what it was moving on for as
// long as the lowered one cannot take over, and never gets one it did not have. worked out in the
// direction the axis moves, not in the frame: in the frame the hardest stop can be either end of the
// search interval. a velocity command is no limit worth a harder jerk, and a miss inside the window
// that decides parking is the scan riding its own boundary, not a value too small
static double ApplicableJerk(const ScanFrame *f, double jerk, double jerk_cap, double dec, double dec_cap, double max_vel, double pos_window, double vel_window, double *dec_app)
{
    *dec_app = dec;

    if ((jerk_cap <= jerk) && (dec_cap <= dec))       // the last scan ran on the parameters, nothing to keep
    {
        return jerk;
    }

    const double way = f->brake_down ? 1.0 : -1.0;        // the way the axis moves, in the frame
    const double vel_way = way * f->vel_dir;               // its speed
    const double acc_way = way * f->acc_dir;               // its acceleration, positive while it speeds up
    double jerk_app = jerk;

    if (jerk_cap > jerk)        // a jerk kept: the velocity it needs
    {
        const double settle = vel_way + Div((acc_way * Abs(acc_way)), Twice(jerk));       // where the velocity settles once the acceleration is nulled on the parameter

        if ((acc_way > 0.0) && (vel_way >= max_vel))       // at or past MaxVelocity and still speeding up: null it as hard as it may
        {
            jerk_app = jerk_cap;
        }
        else if ((acc_way > 0.0) && (settle > (max_vel + vel_window)))     // speeding up, would settle past MaxVelocity
        {
            jerk_app = dmin(jerk_cap, Div((acc_way * acc_way), (2.0 * (max_vel - vel_way))));
        }
        else if ((acc_way < 0.0) && (settle < (-max_vel - vel_window)))    // braking, would turn and settle past MaxVelocity the other way
        {
            jerk_app = dmin(jerk_cap, Div((acc_way * acc_way), (2.0 * (max_vel + vel_way))));
        }
    }

    // stopping: the room ahead in the direction of motion, to the target or a software limit
    int has_room = 0;
    int away = 0;           // running away from the target: the way back after a turn has to fit too
    double room = 0.0;
    double room_behind = -1.0;      // with no target, to the software limit behind; negative: not asked

    if ((f->diff_pos >= 0.0) && (way > 0.0))        // the target lies ahead: clamped into the software limits, so no limit comes first
    {
        has_room = 1;
        room = f->diff_pos;
    }
    else if (f->diff_pos >= 0.0)        // running away from the target, past it or not: every bit of the stop is travel away from it
    {
        has_room = 1;
        away = 1;
        room = 0.0;
    }
    else if (f->limits_on)      // no target: the software limit in the direction of motion, and the one behind for a turn
    {
        const int runs_up = ((way * f->dir) > 0.0);     // towards the positive limit
        const double to_limit = runs_up ? (f->pos_limit - f->cur_pos) : (f->cur_pos - f->neg_limit);
        const double to_behind = runs_up ? (f->cur_pos - f->neg_limit) : (f->pos_limit - f->cur_pos);

        has_room = 1;
        room = dmax(0.0, to_limit);     // outside it and running outwards: every bit of the stop is further out
        room_behind = dmax(0.0, to_behind);
    }

    // a lowered parameter is taken over only once the hardest stop on it keeps the target and the
    // software limits; until then just enough of the old one (decided, user): the smallest jerk that
    // stops it on the new deceleration, and where not even the old jerk does, the old jerk and the
    // smallest deceleration that does - the jerk gives way first
#if defined(OTG_FLOAT_FILTER)
    FilterStop stop_filter = MakeFilterStop(f, vel_way, acc_way, room, room_behind);
    FilterStop *stop = &stop_filter;
#endif

    if (has_room && !STOP_FITS(vel_way, acc_way, dec, jerk_app, room, room_behind, away, pos_window))
    {
        if ((jerk_app >= jerk_cap) || !STOP_FITS(vel_way, acc_way, dec, jerk_cap, room, room_behind, away, 0.0))       // not even the jerk it had stops it on the new deceleration
        {
            jerk_app = jerk_cap;

            if ((dec_cap > dec) && !STOP_FITS(vel_way, acc_way, dec_cap, jerk_cap, room, room_behind, away, 0.0))       // not even the pair it had: the best it has
            {
                *dec_app = dec_cap;
            }
            else if (dec_cap > dec)     // the smallest deceleration that does
            {
                *dec_app = LeastFitting(f STOP_ARG, vel_way, acc_way, 0, dec, dec_cap, jerk_cap, room, room_behind, away);
            }
        }
        else        // the smallest jerk that does
        {
            jerk_app = LeastFitting(f STOP_ARG, vel_way, acc_way, 1, jerk_app, jerk_cap, dec, room, room_behind, away);
        }
    }

    return jerk_app;
}

// a jerk of the search: in float first where the filter is on, the same answer. the bracket it lies in goes
// with it, the lines are drawn over that. between two jerks that end inside the acceleration bounds every
// other one does too (acc_dir + jerk * dt never falls as the jerk grows, rounding included), so with the
// filter on (FILTER_ON) those are not asked again
#if defined(OTG_FLOAT_FILTER)
#define FILTER_ON 1
#define FILTER_PARAM , FilterFrame *filter
#define FILTER_ARG , &filter
#define FLOOR_OUTSIDE(vel, bottom, top) FloorOutside(&filter, ApproxOf(vel), (bottom), (top))
#define JERK_HOLDS(jerk_try) JerkHoldsFiltered(filter, f, b, (jerk_try), vel_bound, jerk_lo, jerk_hi)
#else
#define JERK_HOLDS(jerk_try) JerkHolds(f, b, (jerk_try), vel_bound, 0, 0)
#define FILTER_ON 0
#define FILTER_PARAM
#define FILTER_ARG
#define FLOOR_OUTSIDE(vel, bottom, top) 0
#endif

// whether the scan ends inside the acceleration bounds on this jerk
static inline int AccInside(const ScanFrame *f, double jerk_try)
{
    const double acc_end = f->acc_dir + (jerk_try * f->dt);
    return ((acc_end <= f->acc_limit_up) && (acc_end >= f->acc_floor));
}

// the largest jerk in [jerk_lo, jerk_top] whose end of scan state holds every constraint. feasible
// says whether one did; when none did the caller falls back
static double SearchJerk(const ScanFrame *f, const BrakeConstants *b FILTER_PARAM, double jerk_lo, double jerk_top, double vel_bound, int *feasible)
{
    const double dt = f->dt;
    const double acc_dir = f->acc_dir;
    double jerk_hi = jerk_top;
    int top_inside = 0;     // the top ends inside the acceleration bounds

#if defined(OTG_FLOAT_FILTER)
    filter->settle.known = 0;       // lines of another bracket
    filter->reach.known = 0;
#endif

    *feasible = 0;

    for (int i = 0; i <= BISECTION_STEPS; i++)      // one extra pass: the first tests the bottom itself
    {
        if (i == 1)     // the bottom holds: the top next, it holds wherever every midpoint would
        {
            const double acc_top1 = acc_dir + (jerk_top * dt);

            top_inside = (acc_top1 <= f->acc_limit_up);

            if (top_inside && (acc_top1 >= f->acc_floor) && JERK_HOLDS(jerk_top))
            {
                return jerk_top;
            }
        }

        const double jerk_try = (i == 0) ? jerk_lo : Half(jerk_lo + jerk_hi);      // on the boundary the hardest stop is the only jerk that holds, and a bisection never reaches it
        const int ok = ((FILTER_ON && top_inside) || AccInside(f, jerk_try)) && JERK_HOLDS(jerk_try);

        if (ok)
        {
            jerk_lo = jerk_try;
            *feasible = 1;
        }
        else
        {
            jerk_hi = jerk_try;

            if (i == 0)     // the bottom fails: every later midpoint would be the bottom again, and fail again
            {
                break;
            }
        }
    }

    // every midpoint passed, so the boundary sits above the top of the interval and the top itself is
    // taken. without this the search only ever converges towards it and the jerk output never reads
    // exactly +Jerk, or the acceleration exactly its limit, in the phases where they are saturated
    double jerk_cmd = (jerk_hi >= jerk_top) ? jerk_top : jerk_lo;

    // the bottom failed, but the search assumes it is the easiest jerk of all. outside a software
    // limit it is not: there "closer than it already is" fails for a jerk too small, and only a jerk
    // towards the goal holds. so before falling back, the top is asked too
    if (!(*feasible))
    {
        const double acc_top = acc_dir + (jerk_top * dt);

        if ((acc_top <= f->acc_limit_up) && (acc_top >= f->acc_floor) && JERK_HOLDS(jerk_top))
        {
            jerk_cmd = jerk_top;
            *feasible = 1;
        }
    }

    return jerk_cmd;
}

// the scan both modes share. everything here works in the direction frame the caller picked, and
// the sign is put back on the way out. vel_bound is what the settling velocity may not exceed in
// that frame. jerk is the parameter, b holds J_applicable, and every brake after this scan is
// planned on it. the larger jerk may take the acceleration towards braking, and bring a brake back
// to zero - never build an acceleration that speeds the axis up: that would need it again next scan,
// and the lowered jerk would never take over. the two windows only decide what is reported as a fallback
static TrajectoryStep ScanStep(const ScanFrame *f, const BrakeConstants *b, double vel_bound, double jerk, double vel_window, double pos_window)
{
    const double jerk_app = b->jerk;        // J_applicable
    TrajectoryStep step;
    step.BrakeDistance = 0.0;
    step.InPosition = 0;
    step.InVelocity = 0;
    step.Error = 0;
    step.ErrorId = MOTION_ERROR_NONE;
    step.Warnings = 0u;

    const double dt = f->dt;
    const double vel_dir = f->vel_dir;
    const double acc_dir = f->acc_dir;

    double jerk_down;       // largest negative jerk, as a magnitude
    double jerk_up;         // largest positive jerk

    if (f->brake_down)      // moving along the frame: a negative jerk brakes, a positive one may only release a brake
    {
        jerk_down = jerk_app;
        jerk_up = (acc_dir < 0.0) ? dmax(jerk, dmin(jerk_app, Div((-acc_dir), dt))) : jerk;
    }
    else        // moving against it: the other way round
    {
        jerk_up = jerk_app;
        jerk_down = (acc_dir > 0.0) ? dmax(jerk, dmin(jerk_app, Div(acc_dir, dt))) : jerk;
    }

    // every limit is a statement about the state the axis will be in at the END of this scan, not
    // the one it is in now. tested on the current state every switch lands a scan late, and what one
    // late scan costs cannot be given back - max_acc * deltaTime of velocity at the limit, the
    // matching ground at the target. so the jerk itself is searched: the largest one whose end of
    // scan state still honours every limit

    // the acceleration bounds are the two-sided part of the test: a jerk too small fails acc_floor
    // just as one too large fails acc_limit_up. both are solved for the jerk here, so the search
    // starts inside them and every test left in the loop fails only when the jerk is too large
    const double jerk_bottom = dmax(-jerk_down, Div((f->acc_floor - acc_dir), dt));      // lowest jerk that keeps acc_end >= acc_floor
    const double jerk_top = dmin(jerk_up, Div((f->acc_limit_up - acc_dir), dt));         // highest jerk that keeps acc_end <= acc_limit_up

    // running towards the target, a brake too hard to be released before v = 0 turns the axis short
    // of it and throws it away again - the stop test cannot see that, the brake to the first v = 0 is
    // short. it fails for a jerk too small, so like the acceleration floor it is solved for the jerk:
    // the end of scan acceleration a' = acc_dir + j*dt, braking, may not exceed sqrt(2*jerk_app*v').
    // g(j) = a'^2 - 2*jerk_app*v' falls with j while a' < 0, its smaller root is the lowest jerk with no turn
    double jerk_floor = jerk_bottom;

#if defined(OTG_FLOAT_FILTER)
    FilterFrame filter = MakeFilterFrame(f, b, vel_bound);
#endif

    if ((f->diff_pos >= 0.0) && (vel_dir > 0.0) && !FLOOR_OUTSIDE(f->vel_base, jerk_bottom, jerk_top))
    {
        const double g_a = dt * dt;
        const double g_b = (Twice(acc_dir) * dt) - (jerk_app * dt * dt);
        const double g_c = (acc_dir * acc_dir) - (Twice(jerk_app) * f->vel_base);
        const double g_disc = (g_b * g_b) - (4.0 * g_a * g_c);

        if (g_disc >= 0.0)      // no real root: even a' = 0 leaves the axis running away, nothing to keep here
        {
            const double g_q = (-0.5) * (g_b + ((g_b < 0.0) ? -Sqrt(g_disc) : Sqrt(g_disc)));       // the roots without cancellation: g_q / g_a and g_c / g_q
            const double jerk_noturn = (g_q != 0.0) ? dmin(Div(g_q, g_a), Div(g_c, g_q)) : Div(g_q, g_a);

            if ((jerk_noturn > jerk_bottom) && (jerk_noturn <= jerk_top))       // above the top nothing avoids the turn: left to the search as it is
            {
                jerk_floor = jerk_noturn;
            }
        }
    }

    // the velocity bound the other way: a brake that turns the axis may not leave it settling past
    // MaxVelocity backwards, v' - a'^2/(2*jerk_app) >= -max_vel. it fails for a jerk too small, so it
    // is a floor too, never a test in the loop: the same quadratic with v' + max_vel for v', its smaller
    // root (no-turn is its max_vel = 0 case, always the higher floor, so asked only where that one is not).
    // a braking root above the bottom needs the bottom to end braking already: acc_dir + j*dt never falls
    // as j grows, rounding included, so where the bottom ends speeding up the quadratic is not solved at all
    if ((jerk_floor == jerk_bottom) && ((acc_dir + (jerk_bottom * dt)) <= 0.0) && !FLOOR_OUTSIDE((f->vel_base + f->max_vel), jerk_bottom, jerk_top))
    {
        const double r_a = dt * dt;
        const double r_b = (Twice(acc_dir) * dt) - (jerk_app * dt * dt);
        const double r_c = (acc_dir * acc_dir) - (Twice(jerk_app) * (f->vel_base + f->max_vel));
        const double r_disc = (r_b * r_b) - (4.0 * r_a * r_c);

        if (r_disc >= 0.0)      // no real root: no brake settles inside the bound, nothing to keep here
        {
            const double r_q = (-0.5) * (r_b + ((r_b < 0.0) ? -Sqrt(r_disc) : Sqrt(r_disc)));      // the roots without cancellation
            const double jerk_reverse = (r_q != 0.0) ? dmin(Div(r_q, r_a), Div(r_c, r_q)) : Div(r_q, r_a);

            if ((jerk_reverse > jerk_bottom) && (jerk_reverse <= jerk_top) && ((acc_dir + (jerk_reverse * dt)) <= 0.0))     // a braking root inside the interval
            {
                jerk_floor = jerk_reverse;
            }
        }
    }

    int feasible = 0;
    double jerk_cmd = SearchJerk(f, b FILTER_ARG, jerk_floor, jerk_top, vel_bound, &feasible);

    if ((!feasible) && (jerk_floor > jerk_bottom))     // nothing above the floor holds - the stop needs that brake: position before velocity, the search as it was
    {
        jerk_cmd = SearchJerk(f, b FILTER_ARG, jerk_bottom, jerk_top, vel_bound, &feasible);
    }

    if (!feasible)      // nothing this scan can do keeps the axis inside every limit, so relieve the one that is already broken
    {
        const double settle_now = vel_dir + Div((acc_dir * Abs(acc_dir)), Twice(jerk_app));

        if (settle_now > vel_bound)     // already past the velocity it is allowed to settle at: pull that down, hardest first
        {
            jerk_cmd = -jerk_down;
        }
        else if (vel_dir > 0.0)         // otherwise it is the distance that cannot be held, so brake the motion it has
        {
            // the hardest stop BrakeDistance stands for: build the brake, then release it so the
            // velocity lands on zero with no acceleration left. held to the end, the brake turns the
            // axis round with that acceleration still on and throws it back the other way
            const int release = (acc_dir < 0.0) && (vel_dir <= Div((acc_dir * acc_dir), Twice(jerk_app)));
            jerk_cmd = release ? jerk_up : -jerk_down;
        }
        else if (vel_dir < 0.0)         // the same, the other way
        {
            const int release = (acc_dir > 0.0) && ((-vel_dir) <= Div((acc_dir * acc_dir), Twice(jerk_app)));
            jerk_cmd = release ? -jerk_down : jerk_up;
        }
        else
        {
            jerk_cmd = (acc_dir > 0.0) ? -jerk_down : jerk_up;      // standing still, kill the acceleration
        }
    }

    double acc_next = acc_dir + (jerk_cmd * dt);     // the acceleration this scan ends with
    acc_next = dmax(f->acc_floor, dmin(f->acc_limit_up, acc_next));
    acc_next = dmax(acc_dir - (jerk_down * dt), dmin(acc_dir + (jerk_up * dt), acc_next));     // a state handed in past the limit is walked back at the jerk limit, never jumped
    jerk_cmd = Div((acc_next - acc_dir), dt);        // what really gets integrated, so the polynomials stay exact where the clamp bites

    // an axis riding a bound at full jerk - a release ramp onto MaxVelocity, the hardest stop onto the
    // target - ends every scan on it to rounding and falls back, where the jerk picked is the right one
    // anyway. that tie is not reported: only a jerk that misses a bound by more than its window.
    // reporting only, the jerk is the same either way
    if (!feasible)
    {
        ScanFrame relaxed = *f;
        relaxed.diff_pos = (f->diff_pos >= 0.0) ? (f->diff_pos + pos_window) : f->diff_pos;

        if (!JerkHolds(&relaxed, b, jerk_cmd, (vel_bound + vel_window), 0, 0))
        {
            step.Warnings = MOTION_WARNING_FALLBACK;
        }
    }

    const double vel_next = vel_dir + (acc_dir * dt) + (Half(jerk_cmd) * dt * dt);

    step.State.Position = f->cur_pos + Along(f->dir, ((vel_dir * dt) + (Half(acc_dir) * dt * dt) + ((1.0 / 6.0) * jerk_cmd * dt * dt * dt)));
    step.State.Velocity = Along(f->dir, vel_next);
    step.State.Acceleration = Along(f->dir, acc_next);
    step.Jerk = Along(f->dir, jerk_cmd);
    step.State.JerkApplicable = jerk_app;

    return step;
}

// the four motion parameters, first broken one. MaxVelocity 0 is a feed hold, the others must be above zero
static MotionErrorId MotionParametersError(const MotionConstraints *limits)
{
    if (!(IsFinite(limits->MaxVelocity) && (limits->MaxVelocity >= 0.0)))
    {
        return MOTION_ERROR_MAX_VELOCITY;
    }
    if (!(IsFinite(limits->MaxAcceleration) && (limits->MaxAcceleration > 0.0)))
    {
        return MOTION_ERROR_MAX_ACCELERATION;
    }
    if (!(IsFinite(limits->MaxDeceleration) && (limits->MaxDeceleration > 0.0)))
    {
        return MOTION_ERROR_MAX_DECELERATION;
    }
    if (!(IsFinite(limits->Jerk) && (limits->Jerk > 0.0)))
    {
        return MOTION_ERROR_JERK;
    }
    return MOTION_ERROR_NONE;
}

// the whole set, first broken field. the caller's limits are used exactly as handed in, only checked.
// a NaN software limit has to be caught here: PositiveLimit > NegativeLimit reads it as limits off
static MotionErrorId LimitsError(const MotionConstraints *limits)
{
    const MotionErrorId motion_error = MotionParametersError(limits);

    if (motion_error != MOTION_ERROR_NONE)
    {
        return motion_error;
    }
    if (!(IsFinite(limits->NegativeLimit) && IsFinite(limits->PositiveLimit)))
    {
        return MOTION_ERROR_SOFTWARE_LIMIT;
    }
    if (!(IsFinite(limits->InPositionWindow) && (limits->InPositionWindow > 0.0)
          && IsFinite(limits->InVelocityWindow) && (limits->InVelocityWindow > 0.0)))
    {
        return MOTION_ERROR_WINDOW;
    }
    return MOTION_ERROR_NONE;
}

// the limits a stop runs on when the set handed in is broken: the whole previous set, nothing of the
// broken one. with none yet, what a stop needs - the four motion parameters - if those came in
// valid, software limits off, default windows. 0 when there is nothing to brake on
static int StopLimits(const MotionState *state, const MotionConstraints *limits, MotionConstraints *stop_limits)
{
    if (LimitsError(&state->LastValidLimits) == MOTION_ERROR_NONE)
    {
        *stop_limits = state->LastValidLimits;
        return 1;
    }
    if (MotionParametersError(limits) == MOTION_ERROR_NONE)
    {
        MotionConstraints defaults;
        MotionConstraintsInit(&defaults);
        *stop_limits = *limits;
        stop_limits->NegativeLimit = 0.0;
        stop_limits->PositiveLimit = 0.0;
        stop_limits->InPositionWindow = defaults.InPositionWindow;
        stop_limits->InVelocityWindow = defaults.InVelocityWindow;
        return 1;
    }
    return 0;
}

// a JerkApplicable or DecelerationApplicable the core can use: 0 or above, finite. 0 and anything not
// above the parameter mean the parameter
static int ApplicableUsable(double applicable)
{
    return (IsFinite(applicable) && (applicable >= 0.0));
}

// whether parking may zero a velocity and an acceleration: the jerk alone would bring both to zero
// within PARK_SCANS scans. a rest takes two jerk phases (one way, then back) and a scan draws one
// constant jerk, so a rest under two scans is what the scan cannot draw: the park takes that, no more.
// the shortest rest of (v, a) on jerk J: s = v + a|a|/(2J) the velocity it settles on, T = |a|/J when
// s = 0, else (sgn(s) a + 2 sqrt(a^2/2 + J |s'|)) / J with |s'| = sgn(s) v - written squared, no root
#define PARK_SCANS 2.0

static int RestWithin(double vel, double acc, double jerk, double deltaTime)
{
    const double twice_settle = (Twice(jerk) * vel) + (acc * Abs(acc));       // 2J times the velocity it settles on
    const double limit = ((PARK_SCANS * jerk) * deltaTime);          // J T at T = PARK_SCANS scans
    if (twice_settle == 0.0)        // on the release curve: one phase, |a| / J
    {
        return (Abs(acc) <= limit);
    }
    const double sgn = (twice_settle > 0.0) ? 1.0 : -1.0;
    const double room = limit - (sgn * acc);         // what is left of J T for the root
    return (room >= 0.0) && (((2.0 * (acc * acc)) + ((4.0 * jerk) * (sgn * vel))) <= (room * room));
}

// whether parking may zero the motion at the goal: a rest within PARK_SCANS scans, a velocity so small
// that its scan is lost in the rounding of the position (2^-52 of it) counted as none: the position
// no longer moves, and a state that cannot move cannot be braked any further either
static int ParkStep(const MotionState *state, double jerk, double deltaTime)
{
    const int lost = ((Abs(state->Velocity) * deltaTime) <= (Abs(state->Position) * (1.0 / 4503599627370496.0)));
    return RestWithin(lost ? 0.0 : state->Velocity, state->Acceleration, jerk, deltaTime);
}

// one scan on input already checked: usable limits, a usable command, a finite state, deltaTime >= 0
static TrajectoryStep Scan(const MotionState *MOTION_RESTRICT state,
                           const MotionConstraints *MOTION_RESTRICT limits,
                           const MotionCommand *MOTION_RESTRICT command,
                           double deltaTime)
{
    TrajectoryStep step;
    step.State = *state;        // nothing moves unless the scan below says so
    step.Jerk = 0.0;
    step.BrakeDistance = 0.0;
    step.InPosition = 0;
    step.InVelocity = 0;
    step.Error = 0;
    step.ErrorId = MOTION_ERROR_NONE;
    step.Warnings = 0u;

    unsigned int warnings = 0u;     // what this scan reports besides the fallback, which ScanStep sets

    const double max_acc = limits->MaxAcceleration;
    const double dec_par = limits->MaxDeceleration;

    // no scan to solve, so the jerk is the parameter. the brake distance belongs to the state this
    // scan started with, so it is handed out even when the axis is not walked forward
    if (deltaTime <= 0.0)
    {
        step.BrakeDistance = CalcBrakeDistance(state->Velocity, state->Acceleration, dec_par, limits->Jerk);
        return step;
    }

    double dir;                     // the direction the scan is solved in
    double vel_bound;               // the settling velocity may not pass this, in that frame
    double diff_pos = -1.0;         // distance left to the target, negative when there is no target
    double vel_cmd = 0.0;           // the velocity command, clamped to MaxVelocity
    const int limits_on = (limits->PositiveLimit > limits->NegativeLimit);
    double target = command->Target;        // where a position command stops: inside the software limits

    if (command->Type == MOTION_COMMAND_POSITION)
    {
        // a target past a software limit is the limit. the axis stops there, by the same stop test as
        // on any target - the way back after a turn included - and drives back to it from outside
        // whatever it was told. it is not in position there: the target it was given is not reached
        if (limits_on)
        {
            target = dmax(limits->NegativeLimit, dmin(limits->PositiveLimit, target));
        }

        diff_pos = Abs(target - state->Position);
        dir = (target < state->Position) ? -1.0 : 1.0;
        vel_bound = limits->MaxVelocity;
    }
    else
    {
        vel_cmd = dmax(-limits->MaxVelocity, dmin(limits->MaxVelocity, command->Target));      // a command above the axis limit is not honoured

        if (vel_cmd != command->Target)
        {
            warnings |= MOTION_WARNING_VELOCITY_CLAMPED;
        }

        // solved in the direction the velocity has to move in, so "do not pass the command" stays the
        // same one sided test the position mode uses against max_vel. without software limits there
        // is no target to stop on, so diff_pos stays negative and the axis runs on for ever
        dir = (vel_cmd < state->Velocity) ? -1.0 : 1.0;
        vel_bound = vel_cmd * dir;

        // with software limits a jog is a move to the limit it runs at, the jog speed its velocity
        // bound. far from the limit that is the same jog; near it the stop is the position mode's,
        // turn included, and the command no longer stands in the way of braking for it. a jog of 0
        // outside a limit drives back to the limit it is past and parks on it. the at-velocity park
        // below still applies
        if (limits_on)
        {
            const int hold = (limits->MaxVelocity == 0.0);       // a feed hold may not drive back: it stops where it can and stands there, outside a limit too (decided, user)
            const int beyond_pos = (state->Position > limits->PositiveLimit);
            const int beyond_neg = (state->Position < limits->NegativeLimit);
            int has_goal = 1;
            double goal = 0.0;

            if (vel_cmd > 0.0)          // running at the positive limit
            {
                goal = limits->PositiveLimit;
            }
            else if (vel_cmd < 0.0)     // running at the negative one
            {
                goal = limits->NegativeLimit;
            }
            else if ((!hold) && (beyond_pos || beyond_neg))      // told to stand, but outside: back to the limit it is past
            {
                goal = beyond_pos ? limits->PositiveLimit : limits->NegativeLimit;
            }
            else        // told to stand, inside or on a feed hold: a plain velocity command
            {
                has_goal = 0;
            }

            if (has_goal)
            {
                diff_pos = Abs(goal - state->Position);
                dir = (goal < state->Position) ? -1.0 : 1.0;
                vel_bound = (vel_cmd != 0.0) ? Abs(vel_cmd) : limits->MaxVelocity;
            }
        }
    }

    ScanFrame frame = MakeFrame(state, limits, deltaTime, dir, diff_pos, max_acc, dec_par);
    const double jerk_cap = (IsFinite(state->JerkApplicable) && (state->JerkApplicable > limits->Jerk)) ? state->JerkApplicable : limits->Jerk;       // the jerk the last scan ran on
    const double dec_cap = (IsFinite(state->DecelerationApplicable) && (state->DecelerationApplicable > dec_par)) ? state->DecelerationApplicable : dec_par;       // the deceleration the last scan ran on
    double max_dec = dec_par;       // the deceleration in force: the parameter, or the old one kept
    const double jerk = ApplicableJerk(&frame, limits->Jerk, jerk_cap, dec_par, dec_cap, limits->MaxVelocity, limits->InPositionWindow, limits->InVelocityWindow, &max_dec);       // J_applicable: every brake, bound and park test below runs on it

    if (max_dec != dec_par)     // the old deceleration kept: the acceleration bounds follow it
    {
        frame = MakeFrame(state, limits, deltaTime, dir, diff_pos, max_acc, max_dec);
    }

    const BrakeConstants brake = MakeBrakeConstants(max_dec, jerk);        // every brake this scan plans runs on this pair
    const double brake_distance = BrakeOn(&brake, state->Velocity, state->Acceleration);

    step.State.JerkApplicable = jerk;
    step.State.DecelerationApplicable = max_dec;
    step.BrakeDistance = brake_distance;        // of the state this scan was entered with

    // what the entry state already carries, judged on its hardest stop: J_applicable and max_dec
    {
        const double way = frame.brake_down ? dir : (-dir);       // the way the axis moves, world coordinates

        if ((jerk > limits->Jerk) || (max_dec > dec_par))
        {
            warnings |= MOTION_WARNING_NOT_APPLIED;
        }
        if (target != command->Target)      // only a position command moves its target
        {
            warnings |= MOTION_WARNING_TARGET_CLAMPED;
        }
        else if ((command->Type == MOTION_COMMAND_POSITION) && frame.brake_down
                 && (brake_distance > (diff_pos + limits->InPositionWindow)))      // running towards the target and cannot stop on it
        {
            warnings |= MOTION_WARNING_FORCED_OVERSHOOT;
        }
        if (limits_on)
        {
            const double stop_pos = state->Position + (way * brake_distance);       // where the hardest stop ends

            if (frame.breach_now > limits->InPositionWindow)
            {
                warnings |= MOTION_WARNING_OUTSIDE_LIMIT;
            }
            if ((stop_pos > (limits->PositiveLimit + limits->InPositionWindow))
                || (stop_pos < (limits->NegativeLimit - limits->InPositionWindow)))
            {
                warnings |= MOTION_WARNING_LIMIT_AHEAD;
            }
        }
    }
    step.Warnings = warnings;

    // parked at the goal, whatever the goal is: the target, the limit a target past it is clamped to,
    // the limit a jog runs at, the limit a stand command outside is past. close enough, slow enough to
    // stop inside the window as well, and with a velocity and an acceleration the jerk alone would bring
    // to zero within two scans (ParkStep) - or a velocity whose scan is lost in the rounding of the
    // position, which no longer moves. the window only says close enough: a velocity it would allow (up
    // to (w^2 J)^(1/3)) is braked, and an axis passing through its goal never parks. without a park a
    // discrete scan only hunts round the goal, the jerk flipping sign every scan. a limit is a bound, not
    // a target: inside the limits a stand command has no position goal, it stops where it can
    if ((diff_pos >= 0.0) && (diff_pos < limits->InPositionWindow) && (brake_distance < limits->InPositionWindow)
        && ParkStep(state, jerk, deltaTime))
    {
        if (Abs(state->Velocity) > limits->InVelocityWindow)        // zeroed more velocity than the caller calls standing: the window is under what two scans of jerk zero
        {
            step.Warnings |= MOTION_WARNING_PARK_STEP;
        }
        step.State.Velocity = 0.0;
        step.State.Acceleration = 0.0;

        if (command->Type == MOTION_COMMAND_POSITION)
        {
            step.InPosition = (target == command->Target);     // parked on a limit short of the target is not in position
        }
        else if (vel_cmd == 0.0)        // a stand command parked on the limit it was past: the velocity it was told is reached
        {
            step.InVelocity = 1;
        }
        else        // a jog standing at the limit it runs at: stopped there, its velocity not reached
        {
            step.Warnings |= MOTION_WARNING_AT_LIMIT;
        }
        return step;
    }

    if (command->Type == MOTION_COMMAND_VELOCITY)
    {
        // at velocity: the same idea as the in position window, one axis up. without it the settling
        // velocity only ever converges towards the command and the acceleration never quite reaches
        // zero. it may only be taken while the software limits still allow another scan at that
        // velocity - parking returns early, so anything skipped here is not checked at all. the step
        // it takes is a rest on the command within two scans of jerk, whatever the window
        int may_park = ((Abs(state->Velocity - vel_cmd) < limits->InVelocityWindow)
                        && RestWithin(state->Velocity - vel_cmd, state->Acceleration, jerk, deltaTime));

        if (may_park && limits_on && (limits->MaxVelocity > 0.0))       // a feed hold parks at velocity 0 wherever it stands: it goes nowhere
        {
            const double brake_cmd = BrakeOn(&brake, vel_cmd, 0.0);
            const double stop_pos = state->Position + (vel_cmd * deltaTime) + ((vel_cmd < 0.0) ? -brake_cmd : brake_cmd);
            may_park = ((stop_pos >= limits->NegativeLimit) && (stop_pos <= limits->PositiveLimit));
        }

        if (may_park)
        {
            step.State.Position = state->Position + (vel_cmd * deltaTime);
            step.State.Velocity = vel_cmd;
            step.State.Acceleration = 0.0;
            step.InVelocity = 1;
            return step;
        }
    }

    step = ScanStep(&frame, &brake, vel_bound, limits->Jerk, limits->InVelocityWindow, limits->InPositionWindow);

    // inside the limits the search does not ask them: a goal clamped into them keeps the one ahead.
    // the one behind an axis running away from its goal is clamped the same way: where the stop the
    // scan ends with would pass it, that limit is the goal of this scan, braked to a stand on it
    if (limits_on && (diff_pos >= 0.0) && (frame.breach_now <= 0.0))
    {
        const double vel_end = step.State.Velocity;
        const double acc_end = step.State.Acceleration;
        const double way_end = (vel_end != 0.0) ? ((vel_end > 0.0) ? 1.0 : -1.0) : ((acc_end > 0.0) ? 1.0 : ((acc_end < 0.0) ? -1.0 : 0.0));     // the way it moves at the end of the scan

        if ((way_end * dir) < 0.0)      // running away from its goal
        {
            const double behind = (way_end > 0.0) ? limits->PositiveLimit : limits->NegativeLimit;
            const double stop_end = step.State.Position + (way_end * BrakeOn(&brake, vel_end, acc_end));

            if ((way_end > 0.0) ? (stop_end > behind) : (stop_end < behind))     // the stop would pass the limit behind
            {
                const ScanFrame clamped = MakeFrame(state, limits, deltaTime, way_end, Abs(behind - state->Position), max_acc, max_dec);
                step = ScanStep(&clamped, &brake, 0.0, limits->Jerk, limits->InVelocityWindow, limits->InPositionWindow);
            }
        }
    }
    step.State.DecelerationApplicable = max_dec;
    step.BrakeDistance = brake_distance;
    step.Warnings |= warnings;

    return step;
}

// the stop a broken input gets: a velocity command of 0, on limits that are known good
static const MotionCommand STOP_COMMAND = { MOTION_COMMAND_VELOCITY, 0.0 };

TrajectoryStep GenerateTrajectory(const MotionState *MOTION_RESTRICT state,
                                  const MotionConstraints *MOTION_RESTRICT limits,
                                  const MotionCommand *MOTION_RESTRICT command,
                                  double deltaTime)
{
    const MotionErrorId limits_error = LimitsError(limits);
    MotionErrorId error = MOTION_ERROR_NONE;        // the first input that cannot be used
    MotionConstraints run_limits = *limits;      // the set this scan runs on
    MotionState run_state = *state;         // the state it runs from: JerkApplicable / DecelerationApplicable may be replaced
    const MotionCommand *run_command = command;
    int frozen = 0;

    if (!(IsFinite(state->Position) && IsFinite(state->Velocity) && IsFinite(state->Acceleration)))
    {
        error = MOTION_ERROR_STATE;     // nothing to integrate from
        frozen = 1;
    }
    else if (!(IsFinite(deltaTime) && (deltaTime >= 0.0)))
    {
        error = MOTION_ERROR_DELTA_TIME;        // no time to integrate over
        frozen = 1;
    }
    else if (!ApplicableUsable(state->JerkApplicable) || !ApplicableUsable(state->DecelerationApplicable))
    {
        // the previous one, like any other broken input: what the last good scan was solved with
        error = ApplicableUsable(state->JerkApplicable) ? MOTION_ERROR_DECELERATION_APPLICABLE : MOTION_ERROR_JERK_APPLICABLE;
        run_command = &STOP_COMMAND;

        if (!ApplicableUsable(state->JerkApplicable))
        {
            run_state.JerkApplicable = ApplicableUsable(state->LastValidJerkApplicable) ? state->LastValidJerkApplicable : 0.0;
        }
        if (!ApplicableUsable(state->DecelerationApplicable))
        {
            run_state.DecelerationApplicable = ApplicableUsable(state->LastValidDecelerationApplicable) ? state->LastValidDecelerationApplicable : 0.0;
        }

        if ((limits_error != MOTION_ERROR_NONE) && !StopLimits(state, limits, &run_limits))
        {
            frozen = 1;     // nothing known to brake on
        }
    }
    else if (limits_error != MOTION_ERROR_NONE)
    {
        error = limits_error;
        run_command = &STOP_COMMAND;

        if (!StopLimits(state, limits, &run_limits))
        {
            frozen = 1;     // nothing known to brake on
        }
    }
    else if (limits->MaxVelocity == 0.0)
    {
        run_command = &STOP_COMMAND;        // a feed hold: brake and stand, parked at velocity 0. no error
    }
    else if ((command->Type != MOTION_COMMAND_POSITION) && (command->Type != MOTION_COMMAND_VELOCITY))
    {
        error = MOTION_ERROR_COMMAND_TYPE;
        run_command = &STOP_COMMAND;
    }
    else if (!IsFinite(command->Target))
    {
        error = MOTION_ERROR_COMMAND_TARGET;
        run_command = &STOP_COMMAND;
    }

    TrajectoryStep step;

    if (frozen)
    {
        step.State = *state;
        step.Jerk = 0.0;
        step.BrakeDistance = 0.0;
        step.InPosition = 0;
        step.InVelocity = 0;
        step.Warnings = MOTION_WARNING_FROZEN;
    }
    else
    {
        step = Scan(&run_state, &run_limits, run_command, deltaTime);
    }

    step.State.LastValidLimits = (limits_error == MOTION_ERROR_NONE) ? *limits : state->LastValidLimits;
    step.State.LastValidJerkApplicable = frozen ? state->LastValidJerkApplicable : step.State.JerkApplicable;      // what this scan was solved with is the next one's previous value
    step.State.LastValidDecelerationApplicable = frozen ? state->LastValidDecelerationApplicable : step.State.DecelerationApplicable;
    step.Error = (error != MOTION_ERROR_NONE);
    step.ErrorId = error;

    return step;
}
