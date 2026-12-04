#ifndef TRAJECTORY_GENERATOR_H
#define TRAJECTORY_GENERATOR_H

#ifdef __cplusplus
extern "C" {
#endif

// the compiler is told the four arguments never alias, so nothing has to be reloaded after a write
#if defined(__GNUC__) || defined(__clang__)
#  define MOTION_RESTRICT __restrict
#else
#  define MOTION_RESTRICT
#endif

// what it is not allowed to exceed. all magnitudes except the two position limits
typedef struct
{
    double MaxVelocity;                 // mm/s, 0 is a feed hold: brake and stand
    double MaxAcceleration;             // mm/s^2
    double MaxDeceleration;             // mm/s^2
    double Jerk;                        // mm/s^3
    double NegativeLimit;               // mm, software position limit
    double PositiveLimit;               // mm, ignored together with NegativeLimit when not ordered
    double InPositionWindow;            // mm, the axis is declared to be on the target inside this
    double InVelocityWindow;            // mm/s, the same idea for the velocity mode
} MotionLimits;

// what the axis is doing right now. JerkApplicable is the jerk bound the last scan was solved with:
// fed back with the rest of the state, it is how a jerk lowered mid-move is taken over gradually.
// 0 (or anything not above the Jerk parameter) means the parameter; NaN, infinite or negative is
// broken. LastValidLimits is the last set of limits that was valid as a whole, LastValidJerkApplicable
// the last JerkApplicable: a scan handed a broken one brakes to a stop on the previous one.
// all three are written by the core and handed back by the caller with the rest (st = step.State)
typedef struct
{
    double Position;                    // mm
    double Velocity;                    // mm/s, signed
    double Acceleration;                // mm/s^2, signed
    double JerkApplicable;              // mm/s^3, written by the core, handed back by the caller
    MotionLimits LastValidLimits;       // written by the core, handed back by the caller. zeroed: none yet
    double LastValidJerkApplicable;     // mm/s^3, written by the core, handed back by the caller. 0: the parameter
} MotionState;

// what the axis is being told to do. the unit of Target follows Type: mm for a position command,
// mm/s for a velocity one, which is why it is named here and not left to a bare double
typedef enum
{
    MOTION_COMMAND_POSITION = 0,        // drive to Target and stop on it
    MOTION_COMMAND_VELOCITY = 1,        // drive to Target and hold it - what MC_MoveVelocity and a jog are built on
} MotionCommandKind;

typedef struct
{
    MotionCommandKind Type;
    double Target;                      // mm when Position, mm/s when Velocity
} MotionCommand;

// the input a scan could not use, PLCopen's ErrorID. when several are broken, the first in this order
typedef enum
{
    MOTION_ERROR_NONE = 0,
    MOTION_ERROR_STATE = 1,             // position, velocity or acceleration not finite: nothing can be integrated
    MOTION_ERROR_DELTA_TIME = 2,        // NaN, infinite or negative: no time to integrate over
    MOTION_ERROR_JERK_APPLICABLE = 3,   // State.JerkApplicable NaN, infinite or negative
    MOTION_ERROR_MAX_VELOCITY = 4,      // negative, NaN or infinite. 0 is a feed hold, not an error
    MOTION_ERROR_MAX_ACCELERATION = 5,  // not finite, or not above zero
    MOTION_ERROR_MAX_DECELERATION = 6,  // not finite, or not above zero
    MOTION_ERROR_JERK = 7,              // not finite, or not above zero
    MOTION_ERROR_SOFTWARE_LIMIT = 8,    // NegativeLimit or PositiveLimit not finite
    MOTION_ERROR_WINDOW = 9,            // InPositionWindow or InVelocityWindow not finite, or not above zero
    MOTION_ERROR_COMMAND_TYPE = 10,     // neither MOTION_COMMAND_POSITION nor MOTION_COMMAND_VELOCITY
    MOTION_ERROR_COMMAND_TARGET = 11,   // NaN or infinite
} MotionErrorId;

// what a scan did that a normal step does not, bits of TrajectoryStep.Warnings. several can be set at once
#define MOTION_WARNING_FROZEN           0x01u   // nothing could brake it: the state comes back as it was handed in
#define MOTION_WARNING_FALLBACK         0x02u   // no jerk kept every constraint, the fallback relieved the broken one
#define MOTION_WARNING_FORCED_OVERSHOOT 0x04u   // the hardest stop from the entry state already ends past the target
#define MOTION_WARNING_OUTSIDE_LIMIT    0x08u   // the entry state is outside a software limit
#define MOTION_WARNING_LIMIT_AHEAD      0x10u   // the hardest stop from the entry state ends outside a software limit
#define MOTION_WARNING_TARGET_CLAMPED   0x20u   // the position target lies past a software limit, the limit is the target
#define MOTION_WARNING_VELOCITY_CLAMPED 0x40u   // the velocity command is above MaxVelocity, MaxVelocity is the command
#define MOTION_WARNING_JERK_RAISED      0x80u   // J_applicable is above the Jerk parameter: a lowered jerk not taken over yet

// what the core hands back for one scan
typedef struct
{
    MotionState State;                  // where the axis is at the end of the scan
    double Jerk;                        // what was really applied, signed (mm/s^3)
    double BrakeDistance;               // of the state the scan was entered with, on State.JerkApplicable, magnitude (mm)
    int InPosition;                     // the axis is parked on the target (position mode)
    int InVelocity;                     // the axis is running at the commanded velocity (velocity mode)
    int Error;                          // an input was rejected this scan, ErrorId says which
    MotionErrorId ErrorId;
    unsigned int Warnings;              // MOTION_WARNING_* bits
} TrajectoryStep;

// zeroes the limits and puts back the two window defaults a C struct cannot carry on its own
void MotionLimitsInit(MotionLimits *limits);

// distance the axis covers if it starts braking right now, until standstill. magnitude
double BrakeDistance(double cur_vel, double cur_acc, double max_dec, double jerk);

// One scan of the trajectory core. Pure: it owns nothing, keeps nothing between calls and writes
// nothing back - the caller holds the axis and feeds a fresh command every scan if it wants to.
// Everything a motion layer is (state machine, Done/Busy/Aborted, buffering, blending, feed
// override) belongs to that caller; a feed override is just a scaled MaxVelocity handed in here.
//
// In a velocity command there is no target to stop at, so only the software limits bound the travel:
// with them unset (PositiveLimit <= NegativeLimit) the axis runs on for ever, with them set it comes
// to rest on the limit. A velocity above MaxVelocity is clamped to it.
//
// Input that cannot be used is never taken, and the scan says so in Error / ErrorId:
// - a broken limit set: the axis brakes to a stop (a velocity command of 0) on State.LastValidLimits,
//   the whole previous set. with none yet, on the motion parameters handed in when those four are
//   valid, software limits off; with none of that, it is frozen (MOTION_WARNING_FROZEN)
// - a broken State.JerkApplicable: the same stop, on State.LastValidJerkApplicable (none: the parameter)
// - a broken command: the same stop, on the limits handed in
// - a broken state or scan period: nothing can be integrated, the state comes back as it was (FROZEN)
// The core does not latch: valid input on the next scan is followed again. Holding the axis in an
// error stop until it is reset is the motion layer's job.
TrajectoryStep GenerateTrajectory(const MotionState *MOTION_RESTRICT state,
                                  const MotionLimits *MOTION_RESTRICT limits,
                                  const MotionCommand *MOTION_RESTRICT command,
                                  double deltaTime);

#ifdef __cplusplus
}
#endif

#endif
