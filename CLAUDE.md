# OnlineTrajectoryGenerator — Claude working notes

## Rules for this file

- **Read this file at the start of every session.** Look here before reading any code.
- **Keep it about purpose and method, not history.** Record what the core is, how it works and why it
  is built that way. Do not turn it back into a changelog — dated post-mortems, superseded
  recommendations and measurement dumps do not belong here.
- **Update it at the end of every prompt.** New decisions, new formulas, changes of approach go into
  the matching section. If there is nothing to update, say "no update" rather than skipping silently.
- Everything in this repo is written in **English**: this file, code comments, docs, README.

## What this repo is

**A trajectory core, not a motion controller.** It answers one question, once per scan: given where
the axis is, what it may not exceed, and what it is told to do, what is the state one scan later.

It owns nothing. There is no axis object, nothing is kept between calls, nothing is written back. The
caller holds the axis and calls this every cycle.

**Out of scope, deliberately** — these belong to the motion layer written on top: the state machine,
`Done` / `Busy` / `Active` / `CommandAborted`, the `Error` *state* (ErrorStop, latching, reset),
buffer modes, blending, `MC_Stop` priority. The core only *reports* (`Error` / `ErrorId` /
`Warnings`, see "Broken input and status"). Blending needs nothing extra from the core: handing in a
fresh command on any scan is what it is built for. A feed override is just a scaled `MaxVelocity`
handed in; 0 % is `MaxVelocity = 0`, a feed hold.

**This repo is the core only.** The motion layer / wrapper is written in another repo. Do not add
one here, and do not propose core changes whose only purpose is to serve it.

**Terminology.** `MaxVelocity`, `MaxAcceleration`, `MaxDeceleration` and `Jerk` are **motion
parameters**, not "limits". "Limit" means a position limit (`NegativeLimit` / `PositiveLimit`) —
say it the other way and the user reads axis travel limits. The struct is
named `MotionConstraints` for that reason (renamed from `MotionLimits`, decided, user).

**`deltaTime` is a plain parameter.** Calling the core on a deterministic cycle is the integrator's
responsibility, not the core's.

## Interface

```c
typedef struct { double MaxVelocity, MaxAcceleration, MaxDeceleration, Jerk,
                        NegativeLimit, PositiveLimit, InPositionWindow, InVelocityWindow; } MotionConstraints;
typedef struct { double Position, Velocity, Acceleration, JerkApplicable;
                 MotionConstraints LastValidLimits; double LastValidJerkApplicable;
                 double DecelerationApplicable, LastValidDecelerationApplicable; } MotionState;
typedef enum   { MOTION_COMMAND_POSITION, MOTION_COMMAND_VELOCITY } MotionCommandKind;
typedef struct { MotionCommandKind Type; double Target; } MotionCommand;     // mm, or mm/s
typedef enum   { MOTION_ERROR_NONE, MOTION_ERROR_STATE, MOTION_ERROR_DELTA_TIME, ... } MotionErrorId;
#define MOTION_WARNING_FROZEN / _FALLBACK / _FORCED_OVERSHOOT / _OUTSIDE_LIMIT / _LIMIT_AHEAD /
        _TARGET_CLAMPED / _VELOCITY_CLAMPED / _NOT_APPLIED / _PARK_STEP / _AT_LIMIT    // bits
typedef struct { MotionState State; double Jerk, BrakeDistance; int InPosition, InVelocity;
                 int Error; MotionErrorId ErrorId; unsigned int Warnings; } TrajectoryStep;

void   MotionConstraintsInit(MotionConstraints *limits);      // C structs carry no defaults; restores the two windows
double BrakeDistance(double cur_vel, double cur_acc, double max_dec, double jerk);
TrajectoryStep GenerateTrajectory(const MotionState *, const MotionConstraints *,
                                  const MotionCommand *, double deltaTime);
```

**The core is C99** and links no library, not even libm, so it drops into a controller as it is; the header is
`extern "C"` guarded for C++ callers. The arguments are `__restrict` pointers. A C++ caller has to
value initialise the structs (`MotionState s{};`) — the defaults the C++ version carried are gone,
`MotionConstraintsInit` is what puts the two windows back.

**No library (decided, user).** `sqrt`, `fabs` and `isfinite` are the core's own (`Sqrt`, `Abs`,
`IsFinite`) and give libm's results bit for bit: an IEEE square root is correctly rounded whoever
computes it. `Sqrt` is the CPU's instruction where GCC / Clang know one and `-fno-math-errno` lets
them emit it without a call (x86-64, AArch64, RISC-V with D, ARM with a double FPU; `OTG_HARD_SQRT`);
`OTG_SQRT(x)` plugs in another compiler's instruction; everywhere else, and with `OTG_SOFT_SQRT`, a
root in integers (`SoftSqrt`): musl's method (MIT) - a 128-entry table guess of `1/sqrt(m)`, two
Goldschmidt steps in 32 bits and one in 64, one exact square for the rounding. ~125 instructions on a
Cortex-M4 against newlib's ~1014 and the digit-by-digit root it replaced, ~1875 (that one made the
worst soft-double scans 13-22 % slower than with newlib's; the worst scan runs ~48 roots). The table is
generated (`2 / (sqrt(lo) + sqrt(hi))` rounded, worst error 3.883e-3 < 0x1.fdp-9) and equals musl's.
`IsFinite` tests the exponent bits: on a CPU
without a double FPU both `x - x == 0` and GCC's `__builtin_isfinite` cost library calls. The bit
tests need IEEE binary64, so a 32-bit `double` (avr-gcc) does not compile, on purpose: nothing was
ever verified on one. What is left is the compiler's own runtime, not a library: the soft-float
helpers (`__aeabi_dmul` ...) on a CPU without a double FPU, and `memcpy` for struct copies, which GCC
needs even freestanding. Measured: `SoftSqrt` against the hardware root on 4.3e9 values (any
positive bit pattern, exact squares, +-3 ulp round every rounding tie at both exponent parities,
every subnormal shift; NaN / negative / -0 / inf against the root it replaced) 0 differ, against
newlib on the Cortex-M4 4e6, 0; `quick_test` digit for digit the same on the hardware root and on
`OTG_SOFT_SQRT`.

**Division the same way (decided, user).** Every run-time division is `Div(a, b)`: `/` where the CPU
has a double FPU (`OTG_DOUBLE_FPU`, the CPUs `OTG_HARD_SQRT` knows; `OTG_HARD_DIV` from the integrator
for a compiler the test does not know), everywhere else, and with `OTG_SOFT_DIV`, a quotient in
integers (`SoftDiv`) in place of the compiler's soft division (libgcc's ~573 instructions on a
Cortex-M4, a shift-subtract loop; `SoftDiv` ~141). A 128-entry table guess of `1/m` (`2 / (lo + hi)`
rounded, worst 0x1.fe04p-9), two Newton steps in 32 bits and one in 64 (worst 0x1.fdp-17,
0x1.04p-30, 0x1.e8p-60), `x r` within one of the 54-bit integer quotient (2e8 measured: one over
0.001 %, one under 0.6 %, never two), one exact remainder modulo 2^64 puts it on it, its 54th bit
rounds it: a quotient of two 53-bit significands is never a tie. A zero, subnormal, infinity or NaN
on either side, and a quotient that would underflow or overflow, go to the compiler's own division:
the same bits, rare. On a double FPU `Div` compiles to the very machine code `/` did (objdump: x86
-O2 / -O3, Cortex-M7). Measured: against the hardware division on 4.3e9 pairs (any bit pattern,
normal pairs, quotients placed next to a rounding boundary, structured significands, quotient
exponents at both ends of the normal range) 0 differ, against libgcc on the Cortex-M4 8e6, 0;
`quick_test` and `full_test` digit for digit the same with `OTG_SOFT_DIV` (full seed
`0x7a3c19e5d2b04f61`: every report line and every kept failure journal).

**The arithmetic is its own file (decided, user): `TrajectoryGenerator.c` holds the motion only.**
`TrajectoryMath.h` (internal, not for the caller) has the CPU detection and the small functions
`static inline` (`Abs`, `IsFinite`, `Sqrt`, `Div`, `dmin` / `dmax`, `solveQuadratic`);
`TrajectoryMath.c` has `SoftSqrt` and `SoftDiv` with their tables, and compiles to nothing on a CPU
with a hard root and division. Measured: no bit changed (`quick_test` digit for digit, the M4 bench
sums), x86 and Cortex-M7 machine code the same; on the M4 every scan costs more, mean +2.4-3.7 %,
max +0.9-5.4 % instructions (the table under "Speed" is before the split): a call into another file
loses GCC's same-file register allocation, so the callers save more registers. `solveQuadratic` kept
out of line in the motion file instead measured the same or worse. LTO (`-flto`) more than wins it
back on the M4: mean -4..-8 %, max -2..-6 % (measured on the shortcut search, see "Speed"), bits the
same; including `TrajectoryMath.c` into the motion file not measured. `TrajectoryFilter.h` (internal too)
is the float filter, see "Speed"; it compiles to nothing where it is off.

`MotionState.JerkApplicable` is written by the core and handed back by the caller with the rest of
the state (`st = step.State` does it). It is the jerk bound the last scan was solved with; 0, or
anything not above the `Jerk` parameter, means the parameter; NaN, inf or negative is a broken input
(see "Broken input and status"). The core still keeps
nothing: this is state, like the velocity (decided, user — see "J_applicable").
`MotionState.LastValidLimits` and `LastValidJerkApplicable` are the same kind of state: the last
limit set that was valid as a whole and the JerkApplicable the last scan was solved with, written by
the core and handed back; zeroed means none known yet.
`DecelerationApplicable` and `LastValidDecelerationApplicable` the same way for the deceleration,
`MOTION_WARNING_NOT_APPLIED` in what was `JERK_RAISED`'s bit, `MOTION_ERROR_DECELERATION_APPLICABLE`
= 12 — see "Parameters that would lengthen a stop". The two fields come last in `MotionState`, so a
positional initializer written for the fields before them still means the same.

The command kind is a named enum rather than a bare `double` so the **unit of `Target` is written at
the call site**. Both kinds run through one function split by a single `if`; everything after the
split is shared.

`MotionConstraints` holds whatever constraints are in force for this scan. A motion block folds the
*command's* dynamics and the *axis's* limits into these fields — the core does not care which is
which. The old names,
`MotionLimits` and `MotionLimitsInit`, stay in the header as aliases: CondustryMotion / CondustryCNC,
Advisor and `rt-hw` are written with them. `State.LastValidLimits` and the parameter name `limits` kept
their names.

## Priorities, and where a parameter gives way

**The order (decided, user).** The goal is that no parameter handed in is ever exceeded. Where
physics or the discrete scan makes that impossible, the lower priority gives way, never the higher:
- **Both modes: the software limits are never left.** They are kept by **clamping the command**
  (a target past a limit is the limit, a jog is a move to the limit it runs at), **not by a
  separate equation**. Inside the limits the search asks no limit test; an axis running away from
  its goal towards the limit behind it is clamped too: where the stop the scan ends with would pass
  that limit, the scan is solved again with that limit as its goal (`Scan`, after `ScanStep`). The
  search asks no limit test at all (decided, user): a stand command (velocity 0) outside a limit has
  that limit as its goal and parks on it like every other goal (see "Software limits").
  **A parameter change that would carry the stop past a limit or the target is not taken over**
  (decided, user): see "Parameters that would lengthen a stop" below.
- **Position mode:** position (target) > velocity > accelerations > jerk.
- **Velocity mode:** velocity > accelerations > jerk.

**Where a parameter is not applied or is changed**, each with its strategy (decided unless said):

| what gives way | when | strategy |
|---|---|---|
| `Jerk` (raised) | a lowered jerk would let velocity, target or limit go | J_applicable keeps just enough of the jerk the last scan was solved with; never a jerk the move did not have (the cap); with no target the limit behind a turning axis counts too (below) |
| `MaxDeceleration` (raised) | a lowered deceleration would let target or limit go | just enough of the old one until the handed-in one fits, `MOTION_WARNING_NOT_APPLIED` (below) |
| `MaxAcceleration` | the velocity crosses zero with a deceleration up to `MaxDeceleration` on | tolerated, walked back to `MaxAcceleration` at the jerk limit (the one place the order runs jerk before acceleration: no acceleration step; user, kept again) |
| `MaxAcceleration` / `MaxDeceleration` | lowered under the acceleration on, or a state handed in above it | walked back at the jerk limit, not jumped (same exception, user); a lowered `MaxDeceleration` that would let target or limit go is not taken over at all (row above) |
| `MaxVelocity` | lowered under the velocity, or a state handed in faster | braked down at `MaxDeceleration` and the jerk; the settling velocity never grows |
| target | the hardest stop at the change (on J_applicable) cannot stop short | forced overshoot, then back; `FORCED_OVERSHOOT`. Forced only by a target moved closer or a state handed in, judged on the values in force, never by a parameter change (below) |
| software limit | the hardest stop cannot stop short, or the axis is handed in outside | only as far as that stop; drives back whatever the command; never `InPosition` outside |
| target / velocity command | a target past a limit, a velocity above `MaxVelocity` | clamped: `TARGET_CLAMPED` (`InPosition` 0), `VELOCITY_CLAMPED` |
| `MaxVelocity` = 0 | feed hold | run as a velocity command 0, no error; outside a software limit too it stops where it can and stands there |
| the whole set | broken input | stop on the last valid set / previous JerkApplicable, frozen with none (see "Broken input") |
| velocity, acceleration (a step) | the park: at the goal or at velocity | a rest the jerk alone would finish within two scans (`ParkStep`: up to `|v| = J dt^2` at `a = 0`, `2 J dt^2` with `2 J dt` braking on the release curve), or a velocity lost in the rounding of the position; the window only says close enough (step 3 of "How a scan works"); a velocity zeroed above `InVelocityWindow` is reported, `PARK_STEP` |
| `MaxVelocity` after a turn | a stop on a limit / target turns the axis with acceleration left | the acceleration `A` left at the turn (`A^2 = a^2 - 2Jv`) is the root of both the swing (its distance, `BrakeDistance(0, A)`) and this (its velocity, `a^2/(2J) - v` backwards). Forced by position: accepted (position > velocity), the cap stays. **The search cannot cause it**: it takes the largest feasible jerk, the lightest brake, and the reverse velocity only grows with a harder one — so a reverse floor (applied, see "Why end-of-scan") only ever binds where position forces the brake and yields there; measured a no-op. Where it does come from: the fallback's release decided on the start of the scan (`test_allparams` 2:2:45, outside a limit running outwards), and J_applicable's velocity need in velocity mode with no target (fixed: the limit behind, see J_applicable) |
| anything | jerk ramps under ~20 scans (`TestRampScans`) | granularity: one jerk per scan; the envelope is the motion layer's to check. How far past a goal it carries is `J dt^2 T / 4` at most (`TestGranularity`, see "How to verify") |

### Parameters that would lengthen a stop (decided, user)

Limits exist to stop the axis without passing them, whatever happens; in position mode the target
the same (position > accelerations > jerk). So a handed-in `Jerk` or `MaxDeceleration` — the only
two that lengthen a stop — is **not taken over** while the hardest stop on it, from the scan's
entry state, would end past the target or a software limit. The axis goes on with **just enough of
the old value** (user): the lower priority gives way, but only as far as the stop needs. The old
value whole was decided first and dropped (user): it exceeds the lowered parameter by more than
physics needs; what it bought - the stop running on unchanged, no second bisection, a contract that
checks the deceleration exactly - was not worth that. Running away from the target the room is 0,
so the old values are kept whole until the turn whatever the distance.
- **Judged every scan**, no "stop started" flag (the core keeps nothing): it covers an axis already
  braking and one still cruising whose stop no longer fits. Where the axis finally rests counts: the
  first `v = 0` against the target / the limit ahead, and after a turn the way back
  (`BrakeDistance(0, A)`) against the target / the limit behind. Slack `InPositionWindow`, as
  J_applicable judges the parameter now. Velocity mode: the limits only — a jog's target is the
  limit it runs at; a command of 0 inside checks both, the limit behind included (the case of the
  reversal fixed with it, see J_applicable).
- **Only these two are kept** (user): `MaxVelocity` and `MaxAcceleration` are taken over at once, so
  a feed hold or a lowered override arriving with a lowered deceleration still acts — the whole set
  kept would refuse them. A raised value never lengthens a stop and is taken at once. Windows and
  software limits are taken as now.
- **Order** (the jerk gives way first): both handed-in values fit → both taken; else the smallest
  jerk up to the old one that fits on the new deceleration; where not even the old jerk does, the
  old jerk and the smallest deceleration up to the old one that fits; neither: both old (the
  hardest stop it has). Each by bisection, the jerk's as before (`LeastFitting`).
- **"Old" is the value in force**, never a refused one in between: Jerk 1000 → 500 (refused) → 250:
  the jerk falls from 1000, scan by scan, as far as each stop allows, and is 250 once 250 fits; 500
  plays no part. Never a value the move did not have: the cap is what the last scan ran on, so the
  value in force only ever falls towards the parameter.
- **Taken over on the first scan it fits** (user), on the test that refused it.
- **Still forced**: a limit moved in front of the axis, a target moved closer, a state handed in,
  where not even the old values keep it: the old values (the hardest stop it has), `FORCED_OVERSHOOT`
  / `LIMIT_AHEAD` as now.
- **J_applicable**: unchanged in kind — velocity and stop need both just enough (one rule) — but its
  stop need now runs on the deceleration in force and counts the limit behind a turning axis.

**State, warning, acknowledgement** (the fields left to Claude by the user):
- `MotionState.DecelerationApplicable`: the deceleration the last scan was solved with, written by
  the core and handed back like `JerkApplicable` (`st = step.State`); 0 or not above
  `MaxDeceleration` means the parameter; NaN / inf / negative is broken input, checked right after
  `JerkApplicable`: the stop on `LastValidDecelerationApplicable` (none: the parameter),
  `MOTION_ERROR_DECELERATION_APPLICABLE` appended as 12 so no existing id moves.
- `MotionState.LastValidDecelerationApplicable`: as `LastValidJerkApplicable`.
- `MOTION_WARNING_NOT_APPLIED` ("parameters not applied"), **in what was `JERK_RAISED`'s place, the
  same bit 0x80**, widened to the deceleration: set on every scan where the `Jerk` or `MaxDeceleration` in
  force is not the one handed in. A wrapper testing the bit by value keeps working; the name changes.
  A warning, not `Error`: `Error` means input not usable and stops the axis, here the move goes on.
- **The acknowledgement is reported, not latched** (user): the values in force are
  `State.JerkApplicable` / `State.DecelerationApplicable`; the handed-in values are applied on the
  scan `NOT_APPLIED` falls and both equal what was handed in. No ack input, no latch ("No latch"
  stands): an operator acknowledgement is the motion layer's — it hands the new values in only
  once acknowledged.
- `TrajectoryStep.BrakeDistance` is then on the values in force (both applicable), not the
  `MaxDeceleration` handed in.
- **In the code**: `ApplicableJerk` returns the jerk and writes the deceleration in force;
  `StopFits` takes the pair and, with no target, the room behind; `LeastFitting` is the bisection
  for either value (the last-midpoint shortcut of "Speed" kept). Where the old deceleration is kept
  the frame is rebuilt on it, so the acceleration bounds follow it.
- **Tests with it**: the watch's "forced" on the values in force (`TestStopReach` with
  `DecelerationApplicable`); the acceleration rule on `max(MaxDeceleration, DecelerationApplicable)`
  braking; the contract: `DecelerationApplicable` between the parameter and what the scan came in
  with, `NOT_APPLIED` exactly when either applicable is above its parameter,
  `LastValidDecelerationApplicable` bit for bit, frozen and 0 s scans carry it, the brake distance
  on both values in force. Not yet: a mutation for `mutate.py` (a lowered `MaxDeceleration` taken
  over at once) - its patterns are stale anyway since the no-library change (`sqrt`, `fabs`).
- **Measured** (first on a scratch copy, the repo then digit for digit the same in quick): the three
  reversal cases of Open pass (`test_fuzz` 0:0:20831 and 1:0:2419 on seed `0x216d0c2c05e0df38`,
  1:0:6709 on `0x7a3c19e5d2b04f61`; all three fail on the repo core). Quick: `test_params`
  "deceleration lowered while braking" forced 91 -> 0, `test_dec` "MaxDeceleration down" forced
  41/41/45/35/70 -> 6/5/9/5/55, the contract on every scan; the `WORSE` lines only `test_abuse` info
  lines on short-ramp axes. Full (seed `0x7a3c19e5d2b04f61`): 2 `WORSE` (granularity, failing on
  the repo core too), 40 `BETTER`; `test_allparams` velocity rule (limits+commands / jog / moving
  limits) 12 / 2 / 186 failures against the baseline's 196 / 60 / 419. The 670 kept cases replayed
  at 1 / 10 / 100 sub-steps: 280 kept by info lines only (a rerun passes); 345 fail on both cores
  and are gone at 10x; 29 fail on the copy only and are gone at 10x (16 positions 0.41-0.78 um on
  the 0.4 um tolerance, 13 velocity-rule growths: where the trajectory moved, other cases land on the
  boundary); 5 gone at 100x (`test_vel` feed hold riding a limit 25.7 -> 2.36 -> 0, `test_velocity`
  0.0049 -> 3.5e-5 -> 0 mm/s); 10 `test_scale` at +-1e9 / 1e12 mm, where a finer scan adds rounding;
  1 a test defect (the Fibonacci budget, Open). Not one core error that does not fall with the scan.

## How a scan works

1. **Check the input** (`GenerateTrajectory`, then the body runs in `Scan`): see "Broken input and
   status". The limits are used **exactly as handed in** — never reordered,
   raised or written back. Comparing them with each other is a unit error (mm/s against mm/s²); an
   earlier `OrderLimits` did that and silently raised the acceleration of any axis whose ramp lasted
   over a second (5x, jerk 33x measured). Nothing degenerates with unordered limits.
2. **J_applicable** (`ApplicableJerk`, below), then the **brake distance** of the state the scan was
   entered with, on it, handed out before anything moves. Every later step runs on J_applicable.
3. **Park check.** At the goal (or at velocity) → zero the motion and return. **Every motion ends in
   a park** (decided, user), one test for every goal: a position goal - the target, the limit a
   target past it is clamped to, the limit a jog runs at, the limit a stand command outside is past
   - parks where it is within `InPositionWindow`, its hardest stop within it too, and the motion left
   a rest of two scans at most (below); a velocity goal (the command inside the limits, 0 included)
   where the velocity is within `InVelocityWindow` and its rest on the command two scans at most.
   Flags by what was commanded:
   `InPosition` the commanded target; `InVelocity` the commanded velocity - so a stand command parked
   on its limit sets it, a jog at its limit does not and sets `MOTION_WARNING_AT_LIMIT` (0x200)
   instead, on every scan it stands there. `MOTION_WARNING_PARK_STEP` (0x100) when a park zeroes a
   velocity above `InVelocityWindow` (decided, user: ratio 1 to the caller's own "standing", judged by
   its window like `FALLBACK`); the two-scan rest lets that happen only where the window is under
   what it zeroes, up to `2 J dt^2` (or in the rounding clause), so it also reports that window. Why
   the window and not the step (measured on every quick test with the one-scan bound before it, 104 k
   parks that zero something): `|v| / (J dt^2)` is in (0.5, 1] for about half of them, <= 0.1 for
   ~2 %, exactly 0 for 0.05 %, over 1 for 26 (all `test_scale`, 1e9-1e12 mm, the rounding clause) -
   "v > 0" warns on every park, a fraction of one scan of jerk on half, 1 on almost none;
   `|v| > InVelocityWindow` on 0.6 % of position parks, every one on a window under one scan of jerk.
   The default window (1e-3 mm/s) is under `J dt^2` for any J above 1000 at 1 ms: on the two fixed
   `test_input` axes (J 1e4 / 5e4, default windows) 10 of 16 plain moves report it. **It stays a
   known warning (decided, user)**: `MotionConstraintsInit` keeps 1e-3 mm/s; a wider window is the motion
   layer's to hand in, and the warning tells it so. A limit is a bound,
   not a target: a stand command that crosses its limit inwards stops where it can, it is not driven
   back. An axis passing through its goal never parks: the brake test keeps it out (traced: a target
   put down 0 / 1 / 9.9 mm ahead of an axis at 100 mm/s, brake 10 mm: in the window at full speed, no
   park; past by up to 9.58 mm, back, parked at 0.05-0.16 J dt^2 and 0.33-0.47 J dt, then 1000 scans
   without a bit changed). Without a window the
   axis can never settle: the envelope's slope runs away at the target, so a finite scan only ever
   hunts around it - the shortest rest-to-rest move over `d` on the jerk alone takes
   `4 (d / (2J))^(1/3)` (+J, -J, -J, +J), 1.5 ms for 1 nm at J 1e4: what a scan leaves over is a
   correction shorter than two scans, which one jerk per scan cannot draw. A park branch returns early, so **anything it skips is not checked at all** — it
   must not bypass the software limits. **What a park may zero: a rest within two scans** (`ParkStep`,
   `RestWithin`, `PARK_SCANS`; the user asked for the step bound to follow the scan period, optimally,
   and this is the one chosen on the measurements below). The time the jerk alone needs to bring the
   velocity and the acceleration to zero - `s = v + a|a|/(2J)` the velocity it settles on, `T = |a|/J`
   where `s = 0`, else `T = (sgn(s) a + 2 sqrt(a^2/2 + J sgn(s) v)) / J` (a double integrator's
   minimum time, `-J` then `+J`) - may be at most `2 dt`; at velocity the same with `v - command`.
   Written squared, no root and no division: `room = 2 J dt - sgn(s) a >= 0` and
   `2 a^2 + 4 J sgn(s) v <= room^2`. Why two: a rest takes two jerk phases and a scan draws one
   constant jerk, so a rest under two scans is exactly what the scan cannot draw; the park takes that
   and no more. In the old units: at `a = 0` up to `|v| = J dt^2` (the same as before), standing with
   an acceleration on up to `|a| = 0.83 J dt` (tighter), braking on the release curve (`v = a^2/(2J)`,
   how an axis arrives) up to `|a| = 2 J dt`, `|v| = 2 J dt^2` (looser), speeding up (`v` and `a` the
   same way) less: the old box's corner `(J dt^2, J dt)` needs a 3.45-scan rest and is no longer
   taken. A velocity whose
   scan is lost in the rounding of the position, `|v| dt <= |x| 2^-52`, counts as 0: that position no
   longer moves (at 1e9 mm one ulp is 1.2e-7 mm, and an axis one ulp past its target at 4e-5 mm/s
   never parked). The window only says close enough. Bounded by the window alone the step was up to
   `(w^2 J)^(1/3)` - 19 390 mm/s² in one scan for w = 1 mm, J 1e4, an axis crawling in under that
   velocity - and did not fall with the scan. Before: a box of one scan of jerk, `|v| <= J dt^2` and
   `|a| <= J dt` (decided, user, then replaced by this). Measured on `quick_test`, the rest bound at
   1 / 1.5 / 2 / 3 scans against the box (`PR_K` in a scratch copy): the box is the wrong shape (it
   takes speeding-up states the jerk needs 3.45 scans to stop and cuts braking arrivals at half of
   what two scans allow); 1 and 1.5 scans make moves later (`test_optimal` "ramps to 2 ms" 361 -> 359
   of 364 at 1, up to 1.10 x the shortest move; +-1e9 mm 174 / 178 of 182); 2 scans: `test_optimal`
   the same 3 late moves but the worst excess 0.0199 -> 0.0128, earliest 0.9986 x the shortest move
   (under one scan early), +-1e9 mm 174 -> 180 of 182; 3 scans: 363 / 182 of 364 / 182, but moves end
   up to 1 % before the shortest jerk-limited move allows (0.9900 x, three scans early): the park cuts
   real motion. Two is the last bound under which no move ends more than a scan early in quick. Full
   (seed `0x7a3c19e5d2b04f61`, the earliest move per part, scratch count): 0.76 / 0.92 / 0.75 scans
   early on slow / ordinary 1 ms / ordinary 0.1 ms axes, 1.60 on "ramps to 2 ms" (0.9942 x) - under
   the two scans a park may take, inside the test's 3; the box on that seed ended none of the first
   three early (1.0000 x) and the short ramps at 0.9985 x. Total scans
   in quick -0.002 %, parks +0.01 %; the largest velocity a park zeroes per quick test grows up to
   ~2-4 x (ordinary axes 1 ms 0.029 -> 0.051 mm/s, still under `2 J dt^2`). Nothing else moved.
4. **Search the jerk.** A bisection over `[-Jerk, +Jerk]` for the largest value whose **end-of-scan**
   state still satisfies every constraint:
   - `-acc_limit_down <= a' <= acc_limit_up`
   - `v' + a'|a'| / (2*jerk) <= vel_bound` — where the velocity settles once that acceleration is nulled
   - with a position goal (a target, or a limit as a goal): can still stop on it, counting the way
     back after a turn (below)
   - no limit test: the limits are kept by clamping the goal (see "Priorities")
5. **Fallback** when nothing is feasible: first the top of the interval is tried (it came in for the
   limit test, where outside a limit the bottom was not the easiest jerk; that test is gone, the try
   stays); then relieve the constraint that is
   actually broken. If the settling velocity is already past its bound, pull that down; otherwise
   brake the motion the axis has **the way `BrakeDistance` does**: build the brake, and release it
   once `|v| <= a^2/(2J)` so the velocity lands on zero with no acceleration left. Getting this
   backwards diverges instead of recovering.
6. **Clamp and integrate.** Clamp the acceleration to the limits *and* to the jerk bounds of this
   scan times `deltaTime` (the parameter, or J_applicable on the braking side) of where it was, so a
   state handed in past a limit is walked back rather than jumped. Then integrate
   `x/v/a` with the full polynomials using the jerk actually applied.

### Broken input and status

Input the core cannot use is **never taken** (decided, user). Checked in this order, `ErrorId` names
the first that fails:
- **state** (position, velocity or acceleration not finite) and **`deltaTime`** (NaN, inf, negative):
  nothing can be integrated, the state comes back as handed in, `MOTION_WARNING_FROZEN`.
  `deltaTime == 0` is no error: nothing moves, the brake distance is still handed out.
- **`State.JerkApplicable`** (NaN, inf, negative; 0 is the parameter): like any other parameter
  (decided, user) — the stop, on `State.LastValidJerkApplicable` (none known: the parameter). It
  used to read silently as the parameter.
- **limits**: `MaxVelocity` finite and `>= 0`; the other three finite and `> 0`; both software
  limits finite (a NaN one used to read as "limits off" through `Positive > Negative`); both windows
  finite and `> 0`. A broken set brakes the axis to a stop — a velocity command of 0 — on
  `State.LastValidLimits`, **the whole previous set**, nothing of the broken one (decided, user).
  None known yet: on the four motion parameters handed in if those are valid, software limits off,
  default windows; otherwise frozen. `LastValidLimits` is not updated by a broken set.
- **command** (`Type` unknown, `Target` not finite): the same stop on the limits handed in.
- **`MaxVelocity == 0` is a feed hold, not an error**: the scan runs as a velocity command of 0. It
  was rejected once, and the position froze in one scan with `v` still on (100 mm/s → 1e5 mm/s²,
  measured). Run as a position command with bound 0 it never parked (±1e-6 mm/s for ever, measured):
  the at-velocity park is what lands it.
- **No latch** (decided, user): valid input on the next scan is followed again. Holding the axis in
  an error stop until a reset is the motion layer's job.

`Warnings` (bits, several at once), judged on the entry state's hardest stop (J_applicable, max_dec)
with `InPositionWindow` as tolerance: `FALLBACK`, `FORCED_OVERSHOOT` (running towards the target and
the hardest stop ends past it; not set when the target was clamped — that is `LIMIT_AHEAD`),
`OUTSIDE_LIMIT`, `LIMIT_AHEAD`, `TARGET_CLAMPED`, `VELOCITY_CLAMPED`, `NOT_APPLIED`, `FROZEN`, and
two set by a park, not by the entry state: `PARK_STEP` (0x100, the park zeroed a velocity above
`InVelocityWindow`) and `AT_LIMIT` (0x200, a velocity command standing at the limit it runs at).

**`FALLBACK` is reported only when real.** Measured: an axis riding a bound at full jerk — the release
ramp onto `MaxVelocity`, the hardest stop onto the target — ends every scan on that bound to rounding,
nothing tests feasible, and the fallback picks the right jerk anyway (every release ramp of an
ordinary move ran through it, ~70 scans; on a 4-scan decel ramp most of the braking). So the flag is
set only when the jerk **actually applied** (after the clamp) misses a bound by more than its window
(velocity by `InVelocityWindow`, target and limits by `InPositionWindow`); one extra `JerkHolds`,
fallback scans only, the jerk is unchanged. Asking the hardest jerk instead (the first version) hid
real misses: the fallback does not always pick it (see Open, feed hold at a limit). With that, plain moves report nothing unless they really pass the
target (short ramps at 1 ms: overshoot and `FALLBACK` + `FORCED_OVERSHOOT` together; at 0.1 ms
neither).

Every check outside `test_input` printed digit for digit what it did before (plain moves unchanged).

### Why end-of-scan, and why a search

Every limit is a statement about the state the axis will be in at the **end** of the scan. Tested on
the state it is in now, every switching point lands one cycle late, and what one late cycle costs —
`max_acc * deltaTime` of velocity at the limit, the matching ground at the target — a jerk-limited
axis can never give back.

The search is **not** a lookahead or a buffer, and nothing is precomputed. The jerk is a constant
`±Jerk`; what is unknown is *when inside the scan* it should switch, and that instant almost never
lands on a scan boundary. Applying `+Jerk` for 0.4 of a scan and `0` for the rest raises the
acceleration by the same amount as applying `2000` for the whole scan — so an intermediate value is
how "the switch fell 40 % into this scan" is written down, not a new jerk level. The bisection is a
stopwatch, not a control law. The two acceleration bounds are two-sided (too small a jerk fails
`acc_floor`), so they are solved for the jerk first: the search runs on
`[max(-Jerk, (acc_floor - a)/dt), min(+Jerk, (acc_limit_up - a)/dt)]`. What is left in the loop fails
only when the jerk is too large - the software-limit test that was two-sided is gone (the limits are
clamps, a stand command outside parks on its limit) - so the feasible set is one interval and the search finds its upper end. **Running towards the target, no
turn is a floor too**: with `a' = a + j dt` braking and `v' = v_base + j dt²/2`, the axis turns short
of the target when `g(j) = a'² − 2 J_app v' > 0`. `g` falls with `j` while `a' < 0`, so the smaller
root of the quadratic (taken without cancellation) is the lowest jerk with no turn, and it raises the
bottom of the interval like `acc_floor` (only when it lies inside it). When nothing above that floor
holds — the hardest stop meeting it only to rounding — the search runs again on the old interval, so
plain moves are not touched (`SearchJerk`). **The velocity bound the other way is a floor of the same
kind** (decided, user: two-sided, but never as a test in the loop — that one fails for a jerk too
small and the feasible set turns two-ended): `v' - a'^2/(2 J_app) >= -MaxVelocity` is the no-turn
quadratic with `v_base + MaxVelocity` for `v_base`, its smaller root taken where its `a' <= 0`, asked
only where the no-turn floor is not set (that one, its `MaxVelocity = 0` case, is always higher), and
it yields the same way. Measured a no-op: quick identical line for line, `full_test` on one seed
with not one must-pass check moved (info counters only) — the search takes the lightest feasible
brake, so the floor binds only where the brake is forced and then yields (counted on quick: set on
~0.02 % of scans, yielded or the same jerk in all but bisection-grid differences). ~48 % of scans come out at exactly `±Jerk`, ~51 % at zero, and
only ~0.2 % carry a fractional value — the switching scans. Snapping those to bang-bang brings the
overshoot back, so they are load-bearing.

`BISECTION_STEPS` (internal to the `.c`) is the number of halvings. It saturates around 16; the cost
is under 0.1 µs per scan on this machine (bounding the interval took it from 0.072 to 0.094 µs:
midpoints no longer fail cheaply on the acceleration test, so more of them reach the brake check),
with no allocation, no recursion and no unbounded loop, so the cost is bounded every cycle (not fixed:
the shortcuts, see "Speed"). Because a
bisection only tests midpoints it can never *reach* the top of the interval; when no midpoint failed,
the top itself is applied exactly — `+Jerk`, or the jerk that lands the acceleration exactly on its
parameter. Old and new search measured statistically identical over 4000+ moves per regime.

The loop runs `BISECTION_STEPS + 1` passes: **pass 0 tests the bottom of the interval itself**. When
only the hardest stop still holds, the feasible set is that single point; a bisection on midpoints
never reaches it, every midpoint fails and the fallback takes over exactly where it must not. Cost:
0.085 → 0.10 µs per scan (200k scans, `-O2`).

### J_applicable: when a lowered jerk is taken over

A jerk lowered with an acceleration on cannot be honoured at once without giving something up:
nulling the acceleration takes longer, so the velocity runs on past `MaxVelocity` (`v + a²/(2J)`;
jerk halved at the acceleration peak 1.5x, 10x lower 5.5x), or a braking axis turns and runs back
past it, or the stop runs past the target or a software limit. **Velocity is always critical
(decided, user)**, so the core does not accept a lowered jerk at every moment.

`J_applicable = min(needed, max(Jerk, state.JerkApplicable))`, worked out in the direction the axis
moves (not in the search frame: there the hardest stop can be either end of the interval):
- needed for the velocity: speeding up `a²/(2(V − v))`; braking so hard it would turn past V the
  other way `a²/(2(V + v))`; at or past V and still speeding up: the cap. Closed form.
- needed for the stop: room ahead in the direction of motion to the target or a software limit;
  smallest jerk whose stop fits (`StopFits`), by bisection (it falls as the jerk grows); if not even
  the cap fits, the cap. Running away from the target (past it, or a target given behind) there is
  **no room**: every bit of the brake is travel away from it, and the way back after a turn
  (`BrakeDistance(0, A_turn)`, the stop test of the search) has to stop on the target too. Outside a
  limit and running outwards the room is 0 as well. Without that the jerk fell to the parameter one
  scan past the target and the rest of the overshoot ran on the softer jerk (traced: 52.9 mm against
  39.4 allowed); room 0 alone (no turn) let go at the turn, where the brake to v = 0 is tiny but the
  acceleration left needs the old jerk (traced: 13 mm past, the way back 148 mm on the parameter, 132 mm
  room, 77 mm on the old jerk). Running **towards** the target the turn counts too: a brake too hard
  to be released before `v = 0` (`a² − 2Jv > 0`) is no stop. `BrakeDistance`'s over-braking branch is
  the distance to the *first* `v = 0`, short, and from there the acceleration left throws the axis
  away from the target again. So there may be no way back (`BrakeDistance(0, A_turn)`) beyond the
  slack: the jerk stays at least `a²/(2v)`. Without that the velocity need `a²/(2(V+v))`, the jerk at
  which the turn settles exactly on V, was taken as if it stopped. Traced (`test_fuzz` 1:0:90): 3883
  → 730 four metres short of the target, braking at 5135 at 6313 mm/s; the axis turned at the target,
  ran back up to MaxVelocity and needed ~90 m to stop on 730: 91 m past the target (31 m allowed) and
  44 m past the limit at 30 / 1 / 0.1 ms alike. With the rule it stays on 3883 until 0.6 mm from the
  target and nothing passes the limit. With no target (a velocity command of 0 inside the limits)
  the turn runs towards the limit behind, so its way back may not pass that limit (`room_behind` in
  `StopFits`): without it J_applicable fell to the velocity need `a^2/(2(V+v))`, the turn settled on
  -MaxVelocity and ran into the limit behind (`test_fuzz` full 0:0:20831, seed `0x216d0c2c05e0df38`:
  542 700 mm outside, growing with a finer scan; 1:0:2419; 1:0:6709 on `0x7a3c19e5d2b04f61`; all three
  pass now). The velocity command is not a constraint here: no limit worth a harder jerk.
- the parameter is only judged short when it misses by more than `InVelocityWindow` /
  `InPositionWindow`. Below that it is the scan riding its own boundary (granularity), and raising
  there measured raises in plain moves.

The cap is why the previous jerk lives in `MotionState`. **Measured: stateless does not work** — with
no cap a plain move with no parameter change raised the jerk 1.22x (ordinary) to 183x (short ramps),
and `test_abuse` reached 5.9e13x a jerk the axis never had: "needed" also comes from a target moved
closer, a lowered `MaxDeceleration` or plain granularity, and stateless cannot tell those apart.
With the cap no raise ever exceeds a jerk the move was given (all tests, 0), and plain moves are
**bit-identical** to the core before (same checksum).

In the search J_applicable is used asymmetrically: it may take the acceleration towards braking and
bring a brake back to zero; building an acceleration that speeds the axis up stays at the parameter
(otherwise it is needed again next scan and the lowered jerk never takes over — measured as a
runaway). Future brakes are planned on J_applicable; that would ratchet upwards (the search rides the
new boundary, the next scan needs a hair more) but the cap stops it at the old jerk.

Rejected, measured: raising only on the frame's bottom end (it is speeding up when the axis runs
against the frame — |v| 7518x); planning on the parameter while raising (ratchet gone but raises in
plain moves); a fallback branch "turned past −V: release" (limit breaches up to 6 m); `>=` instead of
`>` in the fallback's first branch (a jog cruising exactly at its command hits the tie and is driven
into the negative limit). Cost 0.057 → 0.060 µs per scan.

### Software limits

The first three rules, measured together on `test_limits` (before → after: further past a limit than the
hardest stop 154+48+181+319 runs, worst 269 mm → 0; InPosition outside a limit 154 → 0; wrong ends
551+45+179+329 → 1):
- **A position target past a limit is the limit.** The core stops there with the target's own stop
  test, the way back after a turn included, and drives back to it from outside whatever it was told.
  `InPosition` stays 0 there: the target given is not reached (decided, user).
- **With limits on, a jog is a move to the limit it runs at**, the jog speed its velocity bound.
  Far from the limit that is the same jog (the at-velocity park still applies, `InVelocity` as
  before); near it the stop is the position mode's, and the command no longer stands in the way of
  braking for it (that was the −100 → −90 jog breaching by 4–108 mm). A jog of 0 outside a limit
  drives back to the limit it is past and parks on it, `InVelocity` set (its command, 0, is reached);
  where it crosses that limit inwards it stops where it can - a limit is a bound, not a target.
- **The fallback releases its brake** (above). Held to v = 0 the brake threw the axis back the
  other way and an axis that could not stop on a target next to a limit swung across the limit for
  ever. It also took the velocity growth in stress / abuse to 0.
- **A velocity command standing at its limit parks like a position command** (the one park of step 3
  of "How a scan works"): the same window test, `v` and `a` zeroed. A jog: neither `InPosition` nor
  `InVelocity`, `AT_LIMIT` set; a jog of 0 that came back from outside: `InVelocity`.
  Without it neither park was asked — the at-velocity one needs `v` on the jog speed, the
  in-position one a position command — and every scan searched a goal ~0 away: the jerk flipped sign
  every scan in every jog standing at a limit (~960/2000 `test_limits` end states, |a| up to 0.85x
  `min(MaxAcc, MaxDec)`; 623/1000 random axes over 1 %). After: 0 and 0. Position, |v| and `InPosition`
  never showed it (it stays inside both windows); `test_limits` "still" does: every end that stands
  must end parked, jerk and acceleration exactly 0, at most 4 jerk sign changes in the watched second
  (the core before: 960 runs, ~700 changes each). A jog of 0 coming back from outside had no park at
  first and hunted at the limit the same way - trapped there: the at-velocity park refuses a stop
  outside the limits, the goal's stop test refuses to cross the limit (scratch, 2 mm outside at
  +50 mm/s: within 4 nm of the limit, 723 jerk flips a second, for ever) - until the limit test
  pushed it over the line (below); since the park is one for every goal it parks there. The at-velocity park, for comparison, is mostly the flag and the exact landing: switched
  off, a 100-scan ramp still lands to 1e-13; 10 / 1 / 0.3-scan ramps hunt with |a| 0.05–0.85 % of A.
- **A feed hold outside a limit stands where it stops (decided, user).** `MaxVelocity` 0 forbids the
  drive back, so in `Scan` the limit is no goal then (`hold`): a plain velocity command of 0, whose
  at-velocity park skips the "inside the limits" test, since at velocity 0 it goes nowhere.
  `InVelocity` 1 as in any feed hold, `OUTSIDE_LIMIT` stays set, the last braking still ends further
  out if physics makes it; released, it drives back to the limit. Before, the limit was its goal with
  velocity bound 0 and neither park applied: the jerk flipped sign every scan (found on the hardware
  rig, 5 stretches in two runs, |a| up to 0.54 rev/s^2). `test_input` "feed hold outside a limit" (5
  entry motions, both sides, both command kinds, half a window and 0.05 x MaxVelocity outside): 64/160
  runs on the core before, 160/160 now; nothing else in `quick_test` moved but park counts.
- **Before the fallback the top is tried.** Outside a limit "closer than it already is" fails for a
  jerk too small, pass 0 fails and the search collapsed onto the bottom; the fallback then "braked"
  a velocity of 1e-13 outwards and the axis crept out at 4e-4 mm/s for ever. That test is gone; the
  try stays.
- **The search asks no limit test** (decided, user: limits by clamps, not by an equation). The test that was there failed for a jerk too small and broke the one-interval search.
  What it still did that no clamp did — an axis running away from its goal towards the limit behind
  it — is a clamp now: after the search, if the stop the scan ends with (end-of-scan position plus
  the brake on J_applicable, in the way it moves) would pass the limit behind, the scan is solved
  again with that limit as the goal and no target, the same `ScanStep` a jog to that limit runs.
  Asked only where the scan has a goal (`diff_pos >= 0`: a position command, a jog to a limit) and
  the axis is inside the limits (`breach_now <= 0`). It
  never fires in the suite or in targeted runs (the search's turn rule and J_applicable already stop
  short of the limit behind); in forced cases it gives what the test gave. Outside a limit the test
  stayed at first (see Open, "The limit test"). Measured: `quick_test` 2 checks better (`test_vel` feed hold
  riding a limit), nothing else moved; `full_test` (seed `0x7a3c19e5d2b04f61`, against the core
  with the test inside too) EMERGENCY 573 unchanged, `test_vel` feed hold riding a limit (limits /
  limits+commands / jog / moving limits) 63 / 139 / 53 / 354 -> 47 / 61 / 25 / 289 runs,
  `test_allparams` limits+commands velocity 11 -> 6, nothing worse. The test removed outright as
  well took those to 0 / 2 / 0 / 10: what is left there is an axis already outside the limit.
  **Then narrowed to a stand command** (a frame flag set in `Scan`, gone since): a position command or a
  jog outside a limit has that limit as its goal, and its stop test brings it back. Asked for them
  as well, the test fought the park of a target clamped onto the limit: `test_limits` full
  3:2:1436 (seed `0xb5d24a11dac2395a`, a 79-scan jerk ramp, window 1e-4 mm) crossed the limit by
  4e-5 mm every 8 scans at 1.5 `J dt^2` and never parked (250 jerk flips a watched second; it parked
  on the core before the one-scan park, and with the test gone). Quick: EMERGENCY 4 -> 3
  (`test_limits` 3:2:12 gone), `test_fuzz` outside velocity 1 -> 0, nothing worse; full (seed
  `0x7a3c19e5d2b04f61`, against the test asked outside for every command) EMERGENCY 573 -> 461
  (`test_limits` 28 -> 0, `test_fuzz` 79 -> 1), `test_allparams` moving limits velocity 189 -> 12,
  `test_vel` moving limits 289 -> 277, no failure count up. **Then removed** (decided, user), with
  the park at the limit for a stand command outside it (step 3 of "How a scan works"): that test was
  all that brought the command in to stand - removed alone, it hunted at the limit for ever
  (`test_limits` behind / jog ~8900 runs, `test_fuzz` ~1020 not at rest, `test_input` 858). Traced
  `test_vel` 1:1:642: a feed hold as the axis arrives at a clamped target on the limit, 0.37 um past
  it (forced); the stand command outside then braked "strictly closer" so hard the velocity turned
  back past `InVelocityWindow`. Quick, against the narrowed test: `test_vel` limits / moving limits
  velocity 1 + 2 -> 0, nothing worse. Full (seed `0x7a3c19e5d2b04f61`, against the narrowed test):
  EMERGENCY 461 -> 460 (`test_fuzz` 1 -> 0), `test_vel` feed hold riding a limit (limits /
  limits+commands / jog / moving limits) 47 / 61 / 25 / 275 -> 0 / 1 / 0 / 10 of 33 334, `test_fuzz`
  outside not at rest 84 -> 0 (info), no failure count up; the contract, the kinematics, the jerk and
  the acceleration rule held on every scan.
Rejected, measured: the release decided on the end of the scan instead of its start (limit breaches
154 → 202 runs, ahead 0 → 226).
Cost: plain moves 0.057 → 0.065 µs per scan (checksum identical), jogging between limits 0.081 →
0.114 µs (the jog now runs the stop test every scan).

### Direction frame

The scan is solved in one direction and the sign is put back on the way out. A position command picks
the frame from the position error, a velocity command from the **velocity** error, and passes "no
target" so only the software limits bound the travel — in velocity mode they are the only thing that
ever stops the axis. Which acceleration limit applies follows the **speed**, not the sign of the
acceleration: `max_acc` while the speed grows, `max_dec` while it shrinks, in both directions.
This is the PLCopen meaning of the parameters and it is decided (user), not an accident.

**At a zero crossing `max_acc` is exceeded, on purpose (decided, user).** A deceleration that was
legally up to `max_dec` one scan earlier is still on when the velocity crosses zero, and from there
it speeds the axis up the other way; the core walks it back to `max_acc` at the jerk limit (the
clamp in step 6). The excess is bounded by `max_dec / max_acc` and only exists when
`max_dec > max_acc`. Reason: the axis was allowed that acceleration a scan ago, and every way to
avoid it costs braking — the speed gained after the turn *is* the excess. Both alternatives were
measured on scratch copies and **rejected**; do not propose them again without new reasons:
- *plan the crossing*: add `acc_end <= max_acc || acc_end^2 - 2*jerk*|v_end| <= max_acc^2` to the
  search, easing the brake just before zero. Crossings over 5x `max_acc` 252 → 13 in stress, scans
  +0.4–0.6 %; the rule can be impossible to meet, and with the fallback's `+Jerk` it then sent an axis
  568 mm past its target, so it also needs the fallback fix (Open).
- *brake a turning axis no harder than `min(max_acc, max_dec)`*: one line, 252 → 7, but braking is
  lost — scans +1.2 % stress / +5.5 % abuse.
Example, `max_acc` 200, `max_dec` 1000, jerk 1e4, 100 mm/s with the target 20 mm behind: as is,
turns at 9.6 mm with 1000 on, 80 ms over `max_acc`, parks at 0.670 s; planned crossing 9.9 mm /
0.835 s; capped braking 26.0 mm / 1.321 s.

### Stopping on the target, including a turn

An axis running away from its target and braking reaches `v = 0` with an acceleration still on if it
braked hard enough: `A^2 = a'^2 - 2*jerk*|v'|`, a turn happens when that is positive. That leftover
acceleration carries it back towards the target, and if it is too large the return cannot stop —
the axis overshoots, turns again with too much acceleration, and swings for ever. The method (the
user's): **cut the jerk early** while running away, so the axis reaches the turn with just the
acceleration that returns it and stops it on the target. It turns round a little further out.

No new function is needed. The way back from the turn — null `A`, then brake — is exactly
`BrakeDistance(0, A)`. So the stop test in the search asks how far *towards* the target the stop
gets, measured from the end of the scan, in three cases:

- running towards it (`v' >= 0`): `BrakeDistance(v', a')` — a turn short of the target is kept out
  by the no-turn floor of the search (see "Why end-of-scan"), not here: it fails for a jerk too small
- running away, braked too hard (`a' > 0` and `A^2 > 0`): `-BrakeDistance(v', a') + BrakeDistance(0, A)`
- running away, nothing left to turn it round: `-BrakeDistance(v', a')`

and passes when the distance left `d' >= 0` and that reach `<= d'`. The search then finds the switch
instant as it does for every other constraint: the result is bang-bang (`+Jerk`, switched to `-Jerk`
inside one scan), which measured faster than a constant reduced jerk (276 ms against 297 ms for
d = 1 mm). The exact condition, written out, is a degree 5/6 polynomial in `A` with one
root (`f(A) = d` is monotone), so it is solved by the search, not in closed form.

Measured: `test_stress` swinging 19 → 0 of 2000 moves, `test_abuse` 121 → 0 of 8640 rounds, scratch
`wall.c` "target at D" 495 → 0 of 2000, `test_moves` ordinary axes 1 unsettled + 2 overshoots
(3.15 mm) → 0. The stop test alone (without pass 0) moved `test_stress` only 19 → 18 — pass 0 is what
makes it work. Limits get the turn by being the target (a clamped target, a jog as a move to the
limit, the limit behind an axis running away from its goal, the limit a stand command outside is
past — see "Software limits"); the search has no limit test of its own.

## Speed

Every speed change but two (the float filter below included) keeps every output bit: checked by a checksum over all outputs of ~1.6 M
scans (plain moves, a parameter storm with limits, a jog, a retarget storm) on x86 and on a soft-double
Cortex-M4 under `qemu-arm` (an ESP32-like FPU: single precision only), and by `quick_test` digit for
digit. Only identical expressions are moved, never regrouped (Code style) - except the reciprocals and
the powers of dt (decided, user), which move the last bits and no check. What is done:
- **`BrakeConstants`**: what a brake on a `(max_dec, jerk)` pair needs that does not depend on the
  state - `1/J`, `1/max_dec`, `1/(2J)`, `max_dec^2/J`, `0.5 max_dec^2/J`, `max_dec/J`, the build and
  release terms of the trapezoid, `2J`, `J/2`, `J/6` - worked out once per pair (`MakeBrakeConstants`).
  A scan makes one set on J_applicable; the search, the park and the entry brake distance all use it
  (`BrakeOn`). **One tree, two ways**: `BrakeBody` writes each term as `BRAKE_TERM(b, field,
  expression)`, the set's field or, with `b` null, the expression the branch always wrote, inlined into
  `BrakeOn` (a set) and `CalcBrakeDistance` (no set: one brake, or `StopFits`, whose jerk changes every
  call; it works out the two reciprocals itself). A full set per `StopFits` call cost 3 divisions where
  the branch taken needs fewer: the worst scans of the parameter storm +6 % (x86 p99).
- **Reciprocals and the powers of dt (decided, user)**: every division of the brake by `jerk` or
  `max_dec`, and the settle test's by `2J`, is a multiply by the set's reciprocal; the search's
  end-of-scan state takes `dt^2/2` and `dt^3/6` from the frame, worked out once per scan. The
  integration keeps its own grouping, so the state the search predicted and the one integrated may
  differ in the last bit. Measured against the exact core: `full_test` (seed `0x7a3c19e5d2b04f61`)
  140 diff lines (info counts, and the first failing case some checks print), one info check +1
  case, four checks better, nothing else; `quick_test` 18 info lines
  (scan and park counts), every check the same; the four bench scenarios keep position, velocity,
  acceleration, jerk and `InPosition` bit for bit over 1.6 M scans, the handed-out brake distance
  differs on 6-20 % of scans by at most 24 ulp (5.8e-11 mm, relative 2.8e-15). The trajectory moves
  only where a search test sits within rounding of its boundary and flips. `OTG_SOFT_SQRT` +
  `OTG_SOFT_DIV` give `quick_test` digit for digit what the hardware gives.
- **Fewer jerks tried (decided, user)**: three shortcuts, below.
- **`JerkHolds`** inlined into the search (`HOT_INLINE`, `always_inline` on GNU C; `BrakeOn` forced in
  too measured slower) and lazy: position, the target test, the turn are worked out only once the tests
  before them passed; a jerk that ends past the target fails before any brake distance.
- **`StopFits` out of line** (`OUT_OF_LINE`, `noinline` on GNU C): GCC inlined part of it into the
  scan and every scan paid ~5 ns, plain moves included, where it never runs.
- **The reverse floor** is not solved where the bottom of the interval ends speeding up:
  `acc + j*dt` never falls as `j` grows, rounding included, so no braking root lies above it.
- **`SoftSqrt`** and **`SoftDiv`** (see "No library").
- **LTO** (`OTG_LTO`, on, GCC only): see "The arithmetic is its own file". The tests are not built
  with it, so it never moves a test result; bits the same (x86 dump, M4 sums). Not with clang: its
  LTO objects need an LTO-aware link of every program using them (lld or the gold plugin), and the
  tests' plain link failed ("file format not recognized"); GCC's driver always loads its plugin.

**Cycle time is the worst scan, not the mean** - measure the distribution per call. x86: every call
timed with the TSC, pinned (`taskset`: this CPU has P and E cores, unpinned runs spread 10-20 %),
median of 5 interleaved runs. Soft double: instructions per call counted under `qemu-arm -cpu
cortex-m4` with a plugin (qemu's wall clock says nothing about cost; counting `__aeabi_*` calls missed
the square root). Neither tool is in the repo. Before this work -> now (x86: the core without LTO,
the previous core measured the same session at +2..+4 % of the first column's session; M4: with LTO):

| scenario | x86 ns mean | x86 ns p99 | M4 instructions mean | M4 instructions max |
|---|---|---|---|---|
| plain moves | 147 -> 118 | 222 -> 186 | 96 699 -> 35 570 | 194 132 -> 63 498 |
| parameter storm + limits | 182 -> 94 | 415 -> 363 | 113 658 -> 21 237 | 317 894 -> 134 803 |
| jog between limits | 72 -> 55 | 253 -> 92 | 32 429 -> 8 707 | 204 753 -> 39 340 |
| retarget storm | 193 -> 73 | 253 -> 178 | 138 108 -> 17 701 | 219 417 -> 88 993 |

Against the core just before the shortcuts (the same session): M4 mean -33/-67/-53/-77 %, max
-30/-18/-61/-26 %; x86 mean -11/-44/-16/-58 %, p99 -13/-13/-60/-27 %; built under LTO together with
its caller the x86 core gains another -13..-38 % mean (inlined into the caller's loop). `SoftDiv`
alone took the M4 30-31 % off the mean and 32-36 % off the worst scans, no scan costlier (800 000
compared one by one); x86 is untouched (the same machine code).

**The weight is the soft double, not the algorithm.** The same scenarios on a Cortex-M7 with a double
FPU (`-mfpu=fpv5-d16`, `qemu-arm -cpu cortex-m7`): 1 012–2 011 instructions mean, 2 301–5 224 max
(before the shortcuts 1 255–3 117 / 3 618–5 940, of them 23–94 / up to 263 `vdiv.f64` + `vsqrt.f64`,
counted by opcode: this qemu has no ARM disassembler) - 9-18x fewer than the M4 (33-45x before
`SoftDiv`). The reciprocals gain nothing there: the division is the FPU's. A scan's work is bounded,
not fixed: at most 20 trials in the search and 18 in J_applicable's bisection, each a brake distance.
The M7 runs the x86 bits over 6000 jog scans, and the M4 too once handed the same input bits: the
scenarios' own checksum differs between x86 and the M4 because newlib's soft-double `exp` / `log` in
the bench draws a parameter 2 ulp apart, not because of the core.

**Where the soft double went** (M4, the core before the shortcuts and the reciprocals; instructions
per function, plugin by address range), share of the worst 1 % of scans: `dmul` 27-30 % (~45
instructions a call), `dadd` 20-23 % (~62), compares 18-21 % (~16, but 1000-1600 of them a worst scan),
`SoftDiv` 15-18 % (~141, 106-214 a worst scan), `SoftSqrt` 4-5 % (~83), the core's own code ~9 %.
Before `SoftDiv`, libgcc's division alone was 40-47 %. The parameter storm's worst 1 % were all 17
`StopFits` calls (J_applicable's bisection). ESP32's soft double (Xtensa libgcc) is not measured: no
Xtensa toolchain here. **By the core function that asked** (the same core, the soft double charged to
its caller): the brake distance 37-49 % of the mean scan and 52-65 % of the worst 1 % (69 % of the
storm's worst scan, most of it `StopFits`); the search's own work per trial (the end-of-scan state,
the tests, the floors) 35-43 % mean, 15-41 % worst; everything else in `GenerateTrajectory` 10-26 %
mean, 5-9 % worst. Both large parts scale with the trials, not with one formula. The search's own
part is trying a jerk, not choosing it (the next one is one add and one multiply): soft multiplies
26-33 %, adds 27-33 %, compares 20-24 %, the settle test's division by `two_jerk` 7-11 %, its own
instructions ~10 %.

Rejected, measured: a branch-free bisection update (slower with `JerkHolds` inlined), `-O3` (no
gain), `-Os` (+3 %), function alignment (no effect).

**x86 build flags**, the core and its caller (the bench) built together, GCC 14, every one bit for bit
the same (dump of every output over 1.6 M scans): `-O2 -flto` against `-O2` mean -15/-24/-38/-29 %
(plain / storm / jog / retarget), p99 -7..-24 %; `-O3 -flto` 1-4 points more; `-march=native` on
top 1-5 more (this CPU only); PGO (trained on quick `test_fuzz`, `test_stress`, `test_retarget`) only
plain p99 (-17 %), elsewhere the same or worse; `-funroll-loops` nothing. clang 19, the same way:
without LTO 11-22 % faster than GCC's `-O2`; with LTO GCC is ahead - best GCC `-O3 -flto
-march=native` mean 92 / 67 / 31 / 49 ns, best clang (the same + PGO) 92 / 69 / 35 / 55 ns, clang
ahead only on the storm's p99 (300 against 319 ns); ThinLTO about no LTO. Every clang build bit for
bit, `quick_test` digit for digit the GCC one. The bench calls the core in a tight loop, where
inlining pays most; a 1 ms cycle likely gains less (not measured).

**Fewer jerks tried: the shortcuts (decided, user).** Where the trials went, the four bench
scenarios: the answer is the top of the interval in 18-89 % of searches (every midpoint holds, each
pays a full brake, a turn two), the bottom alone 3-49 %, nothing in 44 % of the parameter storm's
scans - and there pass 0 failed and the loop asked **that same bottom 15 more times**. Three shortcuts,
the same answer as bisection wherever the test is monotone in the jerk: stop when pass 0 fails (exact
always: every later midpoint is the bottom again); ask the top right after the bottom (holds: every
midpoint would); in `ApplicableJerk` ask bisection's last midpoint below the cap first (fails: the cap
is the answer - the jerk is kept, scan after scan). Alone, against the core before: all four scenarios
bit for bit, `quick_test` the same in every check, and so is `full_test` (seed `0x7a3c19e5d2b04f61`:
7 info lines move, parks +1..+237 in 10^8, scans -4 / -10, the short-ramp regimes and single parks);
in quick one info line moves (2 parks of 1.36 M), from 11 scans in the whole suite where the test is
not monotone (0.3-0.9 um from the target on a ~2-scan ramp: a jerk just below the top turns the
velocity inside the scan, the top does not). M4 instructions: mean -19 / -63 / -46 / -74 % (plain,
storm, jog, retarget), p99 -26 / -40 / -72 / -48 %, max -17 / -8 / -53 / -12 %. Worst case in trials:
search 35 -> 20, `ApplicableJerk` 17 -> 18; the storm's worst scans are `ApplicableJerk`'s bisection
with a moved root, untouched.
**A smarter root finder cannot lower the worst case**: bisection is minmax optimal, ITP (interpolate,
truncate, project) matches it plus `n0` (with `n0 = 0` it is bisection, bit for bit). Measured with
`n0 = 1` on a margin version of each test: 3-5 trials typical, worst 19 per search; M4 mean below the
shortcuts in plain (31 k), max above the core before them (104 k). Three traps found: (1) ITP lands on
the boundary exactly and removes the slack bisection's grid leaves - a release ramp riding the settling
bound then falls to the fallback's tie by rounding ~900 scans later and passes the velocity command
(`test_velocity` 1:0:135, 9 x the window); returning bisection's grid answer (one more trial when a
grid point lies in the bracket) cures it and keeps `test_scale` units; (2) the stop test's turn
condition jumps at its root (the way back from 0 to the brake's slack), so interpolation stalls -
`2 J v - a^2` as its margin is continuous; (3) huge brackets (cap 10^4 x the parameter) and curved
margins keep the worst at the bound, Illinois and 1/J interpolation measured no help there.
Fewer steps (the only way to lower the guaranteed worst case) change results: 12 steps one must-pass
velocity failure in `quick_test` (5.5e-6 x), and in `full_test` 101 checks worse, 13 tests a
regression, velocity failures where there were none (`test_moves` 0 -> 3); 10 steps 23 checks worse
in quick; 8 in `ApplicableJerk` alone 11 checks worse / 4 better by 1-2 cases.

### The float filter (`src/TrajectoryFilter.h`; asked for by the user: only if no bit changes)

On a CPU whose FPU is single precision only (Cortex-M4F, ESP32, ESP32-S3, ESP32-P4) the yes / no
questions of the two bisections (does this jerk hold, does this stop fit) and the two floors are asked
in float first. **Every float carries a bound on how far the double may be from it** (`Approx {v, e}`:
the errors that came in, through the operation, plus its own rounding), and a comparison counts only
where the two sides are further apart than their bounds; anywhere else the double is worked out as
before. So every question gets the double's answer, the bisection takes the same path and every output
bit is the same - no assumption that a test is monotone, no tolerance picked by hand. This replaced
the researched "float guide" (a band picked by hand, exact only for monotone tests).
- **Gate**: on by itself where the compiler says single precision FPU (`__ARM_FP`, `__riscv_flen`,
  `__XCHAL_HAVE_FP`), off on a double FPU, no FPU, ESP32-S2 / C3. `OTG_FLOAT_FILTER` forces it on
  (the CMake option too: every test through it), `OTG_NO_FLOAT_FILTER` off. With it off the core
  compiles to the machine code it had (GCC -O2 / -O3 / -march=native, Cortex-M7: identical; clang
  orders it differently, the bits the same over 3.5e8 scans).
- **The brake in float** (`FilterBrake`): the same distance per branch with its phases added up, few
  operations, nearly no cancellation. It stands for the double's value: that one is off the exact
  distance by under 0.0087 x 2^-40 relative (measured against `__float128`), the bound allows 2^-26.
- **A line for the end of a bisection** (`FilterLine`): there the float cannot tell the two sides
  apart. After one double evaluation the margin at any other jerk of the bracket is margin - slope x
  (jerk - at), the slope enclosed over the whole bracket (mean value theorem, `FilterBrakeSlopes`).
  For the deceleration `FilterCut`: what max_dec lengthens the brake by is `w (P - D)^2 / (2 J D)`.
- **`Half` / `Twice` / `Along`**: x 0.5, x 2, x +-1 on the bits, exact; macros of the old expressions
  on a double FPU. They are in on every CPU without one, filter or not (M3 / ESP32-S2: -2 %).
- **Two bugs found while proving it, both invisible to the whole suite** (1.3e9 questions of
  `quick_test`, 0 wrong): a line drawn with margin 0 where the scan itself ends past the target (no
  margin was worked out), and the slope's bound missing `2 r v / J` where the acceleration is over max_dec
  by a relative r <= 2^-15. Ordinary moves do not get near the boundaries; `test_filter` puts every
  state on one and catches both. **A change here is verified with `test_filter`, not with the moves.**

Verified: `test_filter`'s kind of states, 2.9e9 scans / 1.4e10 jerk questions, GCC, clang and the
integer root / division: 0 bits, 0 answers differ. The bounds against the double and `__float128`,
7.2e8 states with the inputs moved inside their bounds: 0 outside. `quick_test` with the filter on:
the report and every failure journal digit for digit the same. The real target code on 2.8e5 scans
recorded on x86, 0 differ: Cortex-M4F and ESP32-P4 / C3 (`qemu-arm`, `qemu-riscv32`), ESP32 / S3 / S2
(`qemu-xtensa -cpu de233_fpu`, `muluh`, which that core lacks, sent through an equivalent).
`full_test` four times (seeds `0x1f0c6a92d37be845`, `0xa94e07d1b86c253f`, `0x5b27e8f4093ad61c`,
`0xe370bd1956f28ac7`), every scan solved by the core before and by the filtered one: 2.53e11 scans, 0
differ; in the fourth every answer of the filter asked in double too: 2.4e11 jerk, 1.5e9 stop, 3.5e10
floor questions, 0 wrong. What failed in those runs is not the filter's, see Open.
None of these harnesses are in the repo but `test_filter`.

Instructions per scan, 60 000 scans a scenario, LTO, the core before -> now:

| Cortex-M4F | mean | p99 | max |
|---|---|---|---|
| plain moves | 29 527 -> 13 794 | 69 707 -> 20 844 | 71 494 -> 68 261 |
| parameter storm + limits | 24 631 -> 14 325 | 80 972 -> 31 271 | 131 607 -> 58 610 |
| jog between limits | 15 147 -> 9 839 | 66 276 -> 20 562 | 72 878 -> 61 051 |
| retarget storm | 23 798 -> 11 664 | 83 027 -> 20 040 | 84 944 -> 47 737 |

The worst scan of all four 131 607 -> 68 261 (-48 %); a max is now a scan where several questions sit
on their boundary, 1-3 in 60 000. Cost: code +12.8 kB on the ESP32 (21.7 -> 34.5 kB), +10.5 kB on the
M4; stack +0.8 kB (measured on the ESP32, the bench's own frames included: 2416 -> 3264 bytes).

**On a real ESP32** (ESP32-D0WD-V3, GCC 14, `-O2 -flto`, code in RAM, interrupts off; cycles of every call
by CCOUNT, 6 000 scans a scenario, the core of commit 28a1d1d -> now; scenarios of its own, not the M4's):

| ESP32 cycles | mean | p99 | max |
|---|---|---|---|
| plain moves | 33 973 -> 15 553 | 94 720 -> 31 744 | 95 299 -> 81 431 |
| parameter storm + limits | 33 284 -> 19 940 | 112 128 -> 43 520 | 178 493 -> 97 376 |
| jog between limits | 15 542 -> 11 845 | 33 792 -> 20 992 | 71 497 -> 26 667 |
| retarget storm | 34 647 -> 16 765 | 113 152 -> 34 304 | 113 487 -> 96 118 |
| random states | 38 213 -> 21 256 | 132 608 -> 65 024 | 187 078 -> 94 424 |

The worst scan 187 078 -> 97 376 cycles, 780 -> 406 us at 240 MHz; over 150 000 scans with other seeds the
new core's worst was 125 683 (524 us; the old core not timed on those). `OTG_NO_FLOAT_FILTER` there: 32 066 /
31 195 / 14 800 / 32 888 / 36 060 mean, so nearly all of it is the filter. A hash of every output, chip
against x86, old core and new: the same in every scenario, 150 000 more scans with other seeds too. Not
measured: running from flash through the cache (slower where it misses), with interrupts and Wi-Fi on.
The program was loaded into RAM only (`esptool load-ram`, nothing flashed); it is not in the repo.
An ESP8266 has no FPU: the filter is off there, not run.

Rejected, measured: a slope for a pair of (max_dec, jerk) in `StopFits` (no gain); int64 compares of the
double (superseded); stopping on a fraction of the windows (quick 167 checks worse); probing 0 / the
previous jerk first (<= 3 points, max up to +43 %); the filter where the FPU is not single precision
(M3: its float is soft too, x86 / M7: slower).

## Brake distance

An if/else tree over the state, on magnitudes, returning a positive distance. Branches:
`cur_acc * cur_vel > 0` (speeding up: null the acceleration first, then brake from there), `< 0`
(slowing down: raise or lower the deceleration to `max_dec`, hold, release), and the cases where
either is zero. Each branch splits trapezoidal / triangular on whether `max_dec` is reached.

Phase naming: 1 = jerk zeroes the current acceleration, 2 = jerk takes it to `-max_dec`, 3 = constant
`-max_dec`, 4 = jerk brings it back to zero with the velocity landing on zero.

Useful closed forms: the `a = 0` trapezoid collapses to `v^2/(2*max_dec) + v*max_dec/(2*jerk)`; the
triangular case to `v^1.5 / sqrt(jerk)`; the split sits at `max_dec^3 / jerk^2`. Triangular peak
deceleration is `sqrt(jerk*v + 0.5*a^2)`, and a final jerk phase always collapses to `a*t^2/6`.

**No tolerance.** Branches are picked on exact signs (`a*v > 0`, `< 0`, `== 0.0`) and split points
on exact comparisons. Every formula is continuous as `a` or `v` goes to zero and across each
trapezoid / triangle split, so no band is needed. An absolute tolerance was there once and was a
bug: `a*v` is in mm²/s³, and a state with `|a*v| < 1e-6` but neither value small (v=0.188, a=5.3e-6)
fell into the "standing, acceleration on" branch and got 5e-15 instead of 0.2197 mm. Do not bring
one back, and **never test "is zero" with `< 0`**: the cruising case (a == 0) then gets brake
distance 0. Checked site by site with states placed at each threshold and at ±1e-9 … ±1e-5 around
it: only the `a*v` sign test changed a result (0.083 mm → 3e-8); every split-point comparison gives
the same answer with or without the band, and the `vel_dir` sign test in `ScanStep` leaves the
zero-crossing excursion unchanged.

**It is exact** — `tests/test_brake` checks it against the integrated optimal brake in five regimes
(general, `|a*v|` tiny, cruising, standing with acceleration, both tiny) and at every branch switch
from both sides, both directions: worst relative error ~1e-10, worst 4e-11 mm. The test tolerance is
1e-9 relative, tight enough that truncated constants (`0.1666667`, ~2e-7) fail it. Treat it as the
reference, not as something to re-derive.

**It carries no direction.** The stop test in the search adds the direction and the way back after
a turn itself (see "Stopping on the target"); the limits get it by being the target (see
"Software limits").

## How to verify a change

Claims here are measured, never estimated. Several plausible-sounding fixes were adopted and then
backed out because measurement contradicted them — assume the same will happen again.

- **Run `quick_test` first** (`build/tests/quick_test`, ~6 s on 20 threads, ~90 s of CPU). The
  suite has two modes (decided, user), and two runners built from `tests/runner.c`:
  - `quick_test`: **1000 cases per test**, every case drawn from a fixed seed — the same cases on
    every run and every platform, compared with `tests/baseline/quick` **exactly**. The local check
    after a change, and what `mutate.py`, `matrix.sh` and `coverage.sh` run. `ctest` runs the same
    quick tests one by one; every test also runs on its own (`build/tests/test_moves`).
  - `full_test`: **200 000 random cases per test**, a new seed every run (printed; `--seed=X` repeats
    the run), compared with `tests/baseline/full` **statistically**. The search for what the fixed
    cases do not hit; ~19 min on 20 threads (~5 h of CPU), the longest part ~12 min
    (`test_stress` position 7–10 triggers; the runner prints the five longest).
  A case is the unit a test reports: a move, a round, a chain, a run, a state. Every test is split
  into **parts** (`TestPart()`: sections whose report lines stand on their own, no totals across
  them); the runners run each part as a child process, as many at once as there are cores, and print
  the reports in test order. Every case seeds the generator from (run seed, test, part, stream,
  index) (`TestCase()`), so it depends on nothing before it: a failure prints `[case P:S:I]`, and
  `build/tests/<test> --full --seed=X --case=P:S:I` reruns that one case in milliseconds. Cases are
  split over a test's sections in fixed proportions (`TestShare()`).
  What the tests do: `test_brake`: brake distance against the reference, five regimes and every
  branch switch from both sides; every state also mirrored, `(-v, -a)` bit for bit the same.
  `test_moves`: the review cases, independent-parameter sweeps (a parked axis is watched 100 more
  scans: the state may not change a bit, `InPosition` on every one), mirror pairs from any state with
  either command kind and the software limits mirrored too, velocity commands, unusable input, and
  **purity**: a run interleaved with calls for other axes (any input, broken ones included, any
  period) is the same run bit for bit, the same call twice answers the same, and no call writes into
  what it was handed. `test_params`: motion parameters changed mid-move. `test_stress`: moves with
  1–10 random triggers (a trigger scales motion parameters x0.2..x5 and/or hands in a new command),
  1 ms; parts: position / velocity commands x 1–3 / 4–10 triggers. `test_abuse`: three rounds per
  script (burst and settle; new command and burst; another burst without waiting, then settle), the
  burst moments picked from the state (standing, speeding up, cruising, braking, near the target, just
  parked); quick: the matrix — 5 named axes and a grid of 144 (MaxVelocity 1..1000, ramps v/a and v/d
  0.05 / 0.5 / 3 s, jerk ramps 0.02..1 s) x 24 parameter patterns x 6 moments x 3 burst gaps x 2
  modes — sampled evenly; full: every script drawn (a listed pattern or each parameter x0.1..x10,
  the moments, gaps 1..100 ms, the commands) on the named axes and on random ones. A round counts as
  a forced overshoot when the hardest stop at the last change already passes the target.
  `test_limits`: software limits, both sides — the limit moved behind the axis (left outside it)
  under seven commands, a jog into the limit changed on the way, an axis running away and braking
  hard (the old scratch `wall.c`), the limit moved ahead of a running axis; every end that stands has
  to stand still ("still": parked, jerk and acceleration 0). `test_input`: NaN / inf / out-of-range
  command, scan period, software limit and state; a feed hold outside a limit (parked where it stops,
  not a bit moving, then released back to the limit); feed hold (`MaxVelocity` 0 mid-move: no error,
  rules, within its brake distance, standing exactly); a broken field of the limit set mid-move at
  three moments (reported with the right `ErrorId`, stopped on the previous set, that set carried on
  unchanged); no valid set known (frozen, or braked on the motion parameters when only a limit is
  broken); one constructed case per warning bit, `PARK_STEP` and `AT_LIMIT` included, and a command
  of 0 parked on its limit with `InVelocity`; plain moves report nothing unless they overshoot, or
  `PARK_STEP` on a velocity window under what a park may zero, `2 J dt^2` (the two fixed axes, default windows; info); a
  broken `JerkApplicable` gives exactly the stop on the previous one. Two fixed axes, then random
  ones (each its own stream of the run seed). `test_vel`, `test_acc`, `test_dec`, `test_jerk`,
  `test_allparams` (shared code in `test_random.h`): motion parameters redrawn on a **Fibonacci
  clock** — from a random moment of each move, changes 1, 1, 2, 3, 5, 8 … scans apart (~22 per move,
  up to ~30 s), each drawn from the move's base value, never compounded: one parameter raised
  x1..x100 or lowered x0.01..x1, or all four x0.01..x100 (user). Each runs six ways, one part each:
  plain, with software limits (target sometimes beyond one), limits plus a new target at ~30 % of the
  changes, a jog between the limits (speed and direction redrawn at ~30 %), limits moved at ~30 %
  (sometimes past the axis, which is left outside), and a velocity command with no limits (redrawn
  at ~30 %; between two changes the velocity may pass the command, clamped to MaxVelocity, only as far
  as the state's settling velocity at the change carried it, and it has to land exactly on it).
  `test_vel` also draws `MaxVelocity` = 0 (feed hold) at ~10 % of its lowerings, released to the base
  when the clock runs out. `test_velocity`: velocity commands, no limits. One order lower than a
  position move, so the shortest change is closed: `dv/A + A/J` (`dv >= A^2/J`) else `2 sqrt(dv/J)`,
  on MaxAcceleration while the speed grows and MaxDeceleration while it shrinks. Same-sign changes
  within 0.5 % + 3 scans of it (misses rerun at a tenth of the scan); crossing zero between one
  phase of the whole change on the larger acceleration and the two phases braking then speeding up;
  any start state with an acceleration on, a new command mid-change, per-scan jitter — every one
  lands exactly, holds, and never passes the command unless forced. `test_optimal`: rest-to-rest
  move time against the closed-form shortest jerk-limited move (phase from 0 to v: `T = v/A + A/J` if
  `v >= A^2/J` else `2 sqrt(v/J)`, distance `v T / 2`; peak velocity by bisection when MaxVelocity is
  not reached) — within 0.5 % + 3 scans, and never shorter; a miss is rerun at a tenth of the scan and
  counted as granularity if it is gone there. `test_scan`: overshoot at 1 ms must at least halve at
  0.1 ms; per-scan jitter 0.5–1.5 ms and 0.1–3 ms; period steps 1 → 4 → 0.25 → 1 ms. `test_scale`:
  the same move from ±1e3 / ±1e6 / ±1e9 mm parks in the window, in time, no further past; units
  scaled x1e-6 .. x1e6 give the same move to rounding; 1e12 mm is reported (a double carries ~2e-4 mm
  there, past the default window). `test_retarget`: motion parameters fixed, only the position target
  moves; a case is a chain — from rest, 10..1000 changes (log-uniform), each stepping the target
  0.001–1 mm (log-uniform, either sign) 1–100 scans apart, then a wait that has to park; the five
  named axes of `test_abuse` and random axes. Per change: the rules, never past the target further
  than the hardest stop at the change. `test_filter`: the
  core with the float filter forced on (a copy of its own, compiled into the test) against the library -
  whole scans bit for bit, single questions of the jerk search, the float brake's bound and the slopes'
  bounds, 2000 states a case, every state on a boundary. `test_fuzz`: axes over nine decades (MaxVelocity 1e-3..1e6),
  any start state (outside the limits, up to 3 x MaxVelocity, up to 3 x the acceleration parameter
  that applies, a raised JerkApplicable carried in), any command. **Inside the envelope** (jerk ramp —
  `TestRampScans`, below — of 20..100 scans, fixed or jittering period) everything must hold and every case
  must come to rest; **outside** it (down to a scan several ramps long) jerk, acceleration,
  kinematics and the contract must hold, the velocity rule and coming to rest are `info` (see Open);
  plus single scans from such states, the period sometimes 0. A start state whose own acceleration
  carries the velocity past 4 x MaxVelocity is not drawn: that is physics, and the way back takes
  days of scans. Every wait in every test counts, besides the way to the goal, the brake that still
  runs away from it and the way back (`TestStopReach`). Time in every test is scans, never the wall clock.
- **The contract, every scan of every test** (`TestCheckScan` in `test_util.h`, written from the
  header and this file, not from the core). The input is classified the way `GenerateTrajectory`
  documents it (the first broken input in `ErrorId`'s order; a broken state or period frozen; a
  broken `JerkApplicable`, limit set or command a stop on the previous `JerkApplicable` / last valid
  set / motion parameters; `MaxVelocity` 0 a stop with no error), then: `Error` / `ErrorId`;
  `LastValidLimits`, `LastValidJerkApplicable` and `LastValidDecelerationApplicable` (bit for bit);
  `DecelerationApplicable` like `JerkApplicable` below; a frozen scan hands the state back
  as it came, a 0 s scan moves nothing and hands out the brake distance on the parameter;
  `JerkApplicable` between the parameter and the jerk the scan came in with (never a jerk it did not
  have — per scan, not only per move); `BrakeDistance` exactly `BrakeDistance(v0, a0,
  DecelerationApplicable, JerkApplicable)`; `Warnings` (FALLBACK aside) exactly as defined; whether the scan parks — at
  the goal (a target, the limit a jog runs at or a command of 0 came back to), at velocity —
  predicted from the documented park conditions, the state the park leaves, the flags it sets
  (`InPosition` / `InVelocity`, `PARK_STEP`, `AT_LIMIT`); on every other scan the state follows
  the jerk handed out (**kinematics**: x, v, a integrated from the entry state to 64 ulp of the terms).
  Two more rule lines per group: `kinematics` and `status`; the first examples are printed with their
  case. At a zero crossing the acceleration is judged against `max(MaxAcceleration, MaxDeceleration)`:
  the decided excess may pass `MaxAcceleration` there, not the larger of the two.
- **The position watch - the red flag of red flags (decided, user)** (`TestWatchBefore` /
  `TestWatchAfter` in `TestStep`, so every scan of every test): a position command may take the axis
  past its target, and nothing may take it past a software limit, further than the hardest stop at
  the last change (target, parameters, limits or a state put in) already carried it (`TestStopReach`,
  on the jerk the state carries; already past the target, how far past it is plus the brake still
  running out, `TestStopPast` - a parameter changed after a forced overshoot forces more of it) plus
  `TestPastTol` = `max(InPositionWindow, 0.0004 mm)` (decided, user: rounding up to that is fine; every
  overshoot / breach check of every test uses it) and the rounding a double carries at that position; and an axis parked in position may not move at all while nothing changes (parked scans
  are run and checked, never skipped). A breach is an **EMERGENCY**: tagged `EMERG`, never a known
  defect, never compared with the baseline; the test and the runners exit with bit 4 set (0 passed,
  1 known defects only, 2 a regression or new failure, | 4 an emergency). A breach within the
  **granularity band** is counted apart (`info`), not an emergency, and so is one past it on a jerk
  ramp under 20 scans - see the next item. **The jerk ramp is one definition
  for every test** (`TestRampScans` in `test_util.h`): the largest acceleration the axis can reach —
  `min(MaxAcceleration, MaxDeceleration)`, or `sqrt(MaxVelocity * J)` where the velocity is reached
  first (triangular) — over the jerk the core runs on, `max(Jerk, JerkApplicable)`, in scans. Judged
  on the parameter alone it missed two ways (replayed, see "Scan scaling"): a JerkApplicable kept
  after `MaxDeceleration` dropped made a brake ramp of 0.14 ms that the parameter put at 20+ scans,
  and an axis whose velocity ramp was 1.4 scans counted as inside on a 38-scan acceleration ramp.
  `test_input` (its plain moves), the Fibonacci tests' velocity rule (`ShortRamp`), `test_fuzz` (its
  inside / outside draw and its single scans) and the velocity rule's "under one scan" use it;
  `test_abuse` counts a swing outside the envelope as granularity. The watch asks it once more: a
  stop past the band on a ramp under 20 scans is counted apart (the band below). Every part reports
  "position held" (`ok` or `EMERG` with the first case's journal). Broken input and a feed hold hold
  no position and are not watched.
- **The granularity band - one tolerance for the scan, from the scan period (user: "an optimal
  tolerance for granularity, tied to the cycle time")** (`TestGranularity`, `TestStopTime`,
  `TestCaseGranularity` in `test_util.h`). How far past where physics forced it a stop may end only
  because a scan draws one constant jerk: `J dt^2 T / 4`, `T` the hardest stop's duration, on the
  largest jerk and deceleration the state carries, the largest `J dt^2 T` since the target (the
  limits) were set, scan by scan on that scan's own period. Why: a jerk switch that falls inside a
  scan is drawn as one constant jerk with the same acceleration change, which ends the scan with up to
  `J dt^2 u (1 - u) / 2 <= J dt^2 / 8` more velocity than the switch would (`u` where in the scan the
  switch falls); on a stop that rides its hardest boundary nothing can brake it off sooner, so it costs
  that times the distance per velocity of the stop, at most `T`; a stop has two such switches (onto
  the deceleration, onto the release): `J dt^2 T / 4`. It falls with the square of the scan. On top,
  the rounding a double carries: `eps |x| (16 + T/dt)`, the position rounded once a scan of the stop
  (at 1e12 mm with a 2000-scan stop that is what reaches 40 eps). Measured: every one of the 460
  EMERGENCY cases of `full_test` (seed `0x7a3c19e5d2b04f61`, all granularity in the 1 / 10 / 100
  sub-step replay) at most `0.110 J dt^2 T` past (median 0.078, p99 0.100); of every quick case past
  its target (1420) or a limit (428), inside the 20-scan envelope and outside it, none past the window,
  the rounding and `J dt^2 T / 8` (higher ratios only nanometres past, under the window); the 1e12 mm
  cases at most 0.06 of the rounding term. Two limit cases looked like more on a fixed 0.4 um and did
  not fall with the scan: both are inside their window, which `StopFits` lets a stop use by design. Tried against it: `J dt^3`
  (spread 25x between median and worst), `D dt^2` (700x), `v dt` (67x); `J dt^2 T` 1.4x. The band
  replaced every other granularity rule of the position checks: the watch's 20-scan envelope (an
  overshoot outside it was not judged at all; now the band judges it first, and only past the band
  does the envelope count it apart - quick found none above it),
  the limit band `1000 J dt^3` (the watch, `test_limits`, `test_input`'s broken input and feed hold),
  and the "a jerk ramp under 20 scans" exemption of `test_params`, `test_stress`, `test_retarget`,
  `test_abuse`, `test_scan` (jitter) and the Fibonacci tests' overshoot and breach. Within it a case
  is counted as `granularity`, not failed. Quick, against the core before: EMERGENCY 3 -> 0, tests
  passing 13 -> 16 of 18 (`test_params`, `test_stress`, `test_scan` jitter / steps), nothing worse.
  **The watch keeps the 20-scan envelope beside the band** (`test_w_short`, `TestRampShort` on the
  jerk the core runs on, any scan since the target / the limits were set): past the band on a ramp
  under 20 scans is counted apart (`info`, "past the band outside the envelope"), not an emergency.
  The derivation needs a ramp of many scans - one switch inside a scan, the acceleration in between
  drawn exactly - and under a few scans the scan draws neither. Full (seed `0x7a3c19e5d2b04f61`,
  against the run before the band): EMERGENCY 460 -> 14 on the band alone, all 14 outside the
  envelope (`test_fuzz` "fuzz outside, one period per case" 12, ramps ~2 scans at periods to 75 ms,
  0.002-3171 mm past; `test_abuse` 2:0:17158 and `test_allparams` 4:2:20184, both a JerkApplicable
  kept far above the parameter, ramps ~0.5 scan, 2.3 um / 0.12 um past the band) and all 14 gone at
  10 sub-steps; inside the envelope none past the band, in the watch or in any test's own position
  check. With the envelope 0. Per check: `test_params` 7 lines, `test_scan` jitter / steps (921
  runs), `test_stress` 1-3 / 4-6 triggers, `test_vel` limits+commands up, `test_acc` / `test_dec`
  (`WORSE`) to `ok`; `test_stress` 7-10 triggers 58 -> 1 (excess 0: its velocity rule), `test_optimal`
  "ramps to 2 ms" 336 -> 291, `test_scale` +-1e9 448 -> 376; nothing worse.
- **How a failure came about** (user): every case keeps a journal (`test_util.h`, written by `TestStep`
  itself, so every test gets it): the start (state, motion parameters, software limits, command,
  period); every change the test makes on the way — on which scan, at what time, where the axis was
  (x, v, a, JerkApplicable), which field from what to what (`MaxVelocity 100 -> 20`, `command position
  50 -> 80`, the period, a state put in by hand); when it went past its target or a software limit,
  at what velocity and acceleration, how far and on which scan it turned; the first scan each rule
  broke, with the values; the test's own account (`TestDetail`); and where the axis was when the check
  failed. A check that fails a case keeps a copy (taken when the case ends, `TestCaseClose`), named
  when the check reports. The report prints the first one under every failing must-pass check, and
  `build/test-failures/<quick|full>/<test>.txt` gets up to `TEST_FAIL_KEEP` (20) per check, grouped by
  check, each with the command that reruns that case alone (`OTG_FAILURE_DIR` moves the directory).
  A long case keeps its first 40 and last 24 journal lines.
- **Report format, every test** (`TestRate` / `TestRuleRates` in `test_util.h`): each check is
  `passed/runs (rate)` per run — move, round, state, case (user) — with the max and average excess
  over the runs it failed, in the unit printed; the first `TEST_SHOW_MAX` failures of a check per part
  are printed with their state and case. A run past its target or a limit by no more than the
  hardest stop at the last change carried it (on the jerk the core may use, `TestStopReach`) passes
  and is counted as `forced`; one past that by no more than the granularity band (above) is counted
  as `granularity`, not failed. The per-scan rules (jerk, acceleration, velocity, kinematics, status)
  are judged per run on a per-run `TestRules`. **Known defects fail (decided, user): the suite stays
  red until the core is fixed.** Only granularity (a stop within the granularity band, the velocity
  rule's jerk ramps under one scan), the decided zero-crossing excess and the regimes outside the
  envelope are `info`.
- **Baseline** (`tests/baseline/quick/<test>.txt` and `tests/baseline/full/<test>.txt`, in the repo):
  every check's last accepted `passed runs exc_max`, keyed by name and excess unit. Each check is
  tagged against it: `ok`, `KNOWN` (failing, not worse — still fails, per the decision above),
  `WORSE`, `FAIL` (failing, not in the baseline), `BETTER`. Quick (the same cases): worse is a lower
  pass rate or a larger worst excess, info lines included. Full (new cases every run): worse is more
  failures than the baseline's rate predicts by over `4 sigma + 3`; a must-pass check the baseline
  never saw fail is worse at its first failure, an info line gets one failure per baseline run of
  slack; the worst excess is printed, not compared (it is an extreme of random draws). A test exits
  0 passed, 1 failed on known defects only, 2 a regression or a new failure; the runners' summary
  tells them apart, so a red suite does not hide a new break. After an accepted change:
  `quick_test --record` (or `OTG_RECORD_BASELINE=1`) rewrites the quick baselines, `full_test
  --record` the full ones; review the diff before keeping it. A run with `--trials` or `--case` is
  compared statistically and never recorded.
- **Tools, not tests** (none of them fail the suite). `mutate.py` and `matrix.sh` have GitHub
  Actions workflows (`.github/workflows/mutation.yml`, `matrix.yml`; each exits 1 when red). Actions
  minutes are paid, so both run only when started by hand (`workflow_dispatch`) and their badges are
  out of the README (user).
  **Do not run them locally as part of verifying a change** (user): `quick_test` is the local check.
  `tests/coverage.sh` — gcov over `quick_test` (option `OTG_COVERAGE`; a part's child process dumps
  its counts before `_exit`). Never run before: `solveQuadratic`'s "no real root" and the "cannot
  happen" t1 at line ~188 — both defensive, kept. A third, the `to_limit < room` half of
  `ApplicableJerk`'s room test, was dead once targets were clamped into the limits (no limit can come
  before the target) and is gone: the limit is asked only when no target lies ahead.
  `tests/matrix.sh` — `quick_test` under -O0/-O1/-O3/-march=native (and clang when installed) must
  print what -O2 prints, digit for digit. `-march=native` differed (47 lines) until
  `-ffp-contract=off` (see Build).
  `tests/mutate.py` — puts 24 known bugs back into a copy of the core and checks `quick_test`
  flags each as a regression: the core's own past bugs (no release, no pass 0, no top try, no target
  clamp, J_applicable off / uncapped, 0.1666667, 5 bisection steps, no turn in the stop test, no jerk
  walk-back, park ignoring acceleration, in position short of the target, velocity command no bound,
  never parking at velocity, jog not a move to the limit, a velocity command not parked at its limit,
a command of 0 parked on its limit without `InVelocity`, `PARK_STEP` never set) and six the
  contract checks are there for (position off the jerk by 1e-6, a jerk handed out that is not the one
  integrated, BrakeDistance on the parameter instead of J_applicable, LastValidJerkApplicable not
  carried on a frozen scan, OUTSIDE_LIMIT without its window, an at-velocity park moving on the
  velocity it had). The three park mutations written with the one park (2026-12-15), not run (the
rule above); 22/22 caught when the suite was rebuilt (the one that first survived, LastValidJerkApplicable on a frozen scan, showed that no frozen input carried a JerkApplicable different from its last valid one; `test_input` now hands some in) (a stale pattern or a mutation that does not build fails it too).
  Dropped: `>=` in the fallback's first branch, which survived — since a jog with limits is a move to
  the limit both branches pick the same jerk at that tie, so it changes nothing.
  `build/tests/bench_scan` — wall-clock cost per scan, 1e6 scans: mean 58–119 ns, 99.9 % under
  0.56 µs (the core before the shortcuts, the same session: 79–179 ns, 0.60 µs); the max (5–30 µs)
  is the OS, not the core.
  Random numbers come from the tests' own generator, so runs are identical on every platform.
- **Velocity rule, every scan** (`TestCheckScan`): the settling velocity `|v + a|a|/(2*jerk)|`, on
  the scan's `State.JerkApplicable`, must not grow while it is above `MaxVelocity` (a feed hold is
  judged on `InVelocityWindow`). A full-jerk brake holds it exactly constant, so growth is always the
  core's choice. Ramps under one scan (on J_applicable) are `info`. Raw `|v| / MaxVelocity` is
  `info`: lowering `MaxVelocity` forces it.
- **Jerk rule**: `|jerk| <= State.JerkApplicable`, and `JerkApplicable` never above the jerk the scan
  came in with (or the parameter). Raises above the parameter are counted (`info`), and so are raises
  above every jerk the move was given or carried in (`TestNewMove` resets that) — the core keeps an
  old jerk, it must never invent one.
- **Software limit expectations (decided, user)**: never further past a limit than the hardest stop
  at the change carries it; an axis outside a limit drives back to it **whatever the command** (a
  target beyond, a jog outwards) and stands at it with `InPosition = 0`; a jog of 0 from outside
  parks on that limit (or inside, where it crossed it) with `InVelocity`; never `InPosition` outside
  a limit. Tolerance is
  `InPositionWindow`, as for a target; a breach within the granularity band (`J dt^2 T / 4`, see "The
  granularity band") is granularity (`info`). The band before it, `1000 J dt^3`, was set on the
  breaches measured then: 12–109 of that unit at 1 ms and all gone at 0.1 ms, the real ones from ~2500.
- **Broken input expectations (decided, user)**: outputs finite, the speed never grows, the axis
  never travels further than its entry brake distance — past it by no more than the granularity band
  of that stop (`J dt^2 T / 4`, `T` the entry stop's duration) is granularity (`info`; a discrete
  brake, measured 9.6e-5 → 9.7e-7 → 5.4e-9 mm at 1 / 0.1 / 0.01 ms), the same band as everywhere. A broken set or command brakes on the previous / current
  parameters (see "Broken input and status"); a broken state or period freezes.
- **Reference**: the optimal brake integrated numerically (`TestReferenceBrake`). Within a phase the
  jerk is constant, so each step's polynomial is exact; the step is halved until each phase change
  lands on a step boundary, and lands exactly on `max_dec`. ~1e-12 where the formula is exact. That is
  the only independent check in the project.
- **Sweeps**: a few thousand moves with `MaxVelocity`, `MaxAcceleration`, `MaxDeceleration` and `Jerk`
  all randomised **independently**, with velocity and jerk ramps from a few ms to several seconds,
  at several scan periods. Watch overshoot, target crossings, each limit against the caller's value,
  and whether every move settles. Set `InPositionWindow` above `j*dt^3` or high-jerk moves hunt.
- **Scan scaling**: a residual that falls with `deltaTime` is granularity; one that does not is a
  formula error. This distinction has settled most arguments here. To sort a failing case, replay
  it with every test scan split into N core calls of `dt/N` (the changes stay on the same instants,
  the position watch and the velocity rule judged after every sub-step) at N = 1 / 10 / 100: what
  goes to 0 is granularity. A scratch harness did this (`OTG_SUB=N` in a copy of `TestStep`, not in
  the repo). Two traps: a ramp far under one scan needs N large enough to bring it back over ~20
  sub-steps before it can shrink (10x unchanged, 100x gone is still granularity), and near 1e12 mm
  finer steps add rounding (`test_scale` "1e12" fires at 10x).
- **Mirror check**: run a move and its exact negative; `|forward + backward|` must be 0.
- **Running away from a target or a limit**: start states already running away and braking, with
  the hardest stop placed short of the wall so nothing is forced. The limit half is now
  `test_limits` "turn"; the target half is still only in the scratch `wall.c` (not in the repo).
- **Mid-move parameter changes**: lower / raise each motion parameter during a move, all four at once,
  several times per move, and move the software limit ahead of a running axis. Per scan, against the
  parameters in force on that scan: jerk never over, acceleration never over unless it is coming
  back at full jerk. For overshoot, separate what physics forces (brake distance on the new
  parameters longer than the distance left at the change) from what it does not. Last run: jerk and
  acceleration 0 violations in ~2e8 scans (HEAD before the fixes: millions).
- **Exclude what physics forbids**: a start state whose own acceleration already carries the velocity
  past `MaxVelocity` cannot be honoured — nulling it costs `a0^2/(2*jerk)` and nothing prevents that.
  Filter those out or the numbers are meaningless.

Current headline, limits randomised independently: acceleration never exceeds the caller's value
outside zero crossings, the jerk never exceeds J_applicable and J_applicable never exceeds a jerk the
move was given; a jerk lowered mid-move keeps |v| within 1.001x `MaxVelocity`; slow axes 0/400 overshoot; velocity commands land exactly (600/600);
mirror 0; nothing swings in `test_stress` (0/2000) or `test_abuse` (0/8640). Overshoot remains where
the jerk ramp is only a few scans long — granularity, see Open. Software limits: nothing past the
hardest stop beyond granularity, never `InPosition` outside one (`test_limits`).

## Open

The suite is red on purpose. `quick_test`: 17 of 19 pass, no EMERGENCY; `test_optimal` ("ramps to
2 ms", 3 moves late) and `test_scale` (+-1e9 mm, 2 moves late) fail. **Neither is a core error and the
tolerances stay as they are (decided, user).** `test_optimal`'s three are granularity, measured at
1 / 0.1 / 0.01 / 0.001 ms: late by 8.0 / 2.7 / 0.19 / 0.017 ms, 7.9 / 3.7 / 0.29 / 0.024 ms,
8.1 / 1.8 / 0.19 / 0.023 ms (jerk ramps of 3.7-4 scans at 1 ms; the test's own rerun at 0.1 ms is not
fine enough to clear them). `test_scale`'s two are one move in both signs, 0.17 mm at +-1e9 mm, where
the position steps by 1.2e-7 mm: the rounding of a double, not the scan - late by 22 / -0.7 / 12.8 ms
against the same move at zero at 1 / 0.1 / 0.01 ms, it does not fall with the scan. `full_test` (seed `0x7a3c19e5d2b04f61`, the two-scan park and the band, before
the envelope came back to the watch): 10 of 18 pass; known defects left: `test_optimal` "ramps to
2 ms" 291 / 72 727, `test_scale` +-1e9 376 / 36 364 and units 4 + 4, `test_velocity` "same sign,
0.1 ms" 14, `test_stress` 7-10 triggers 1, and velocity-rule lines (`test_vel` / `test_allparams`
with limits, a feed hold riding a limit, up to 13-18 x; single cases on `test_abuse`, `test_fuzz`
inside single scans 0.31 x) - the `WORSE` lines among them first failures against a one-run baseline,
the same as on the run before (draws). EMERGENCY 14, all outside the envelope and gone at 10
sub-steps, counted apart since (see "The granularity band"). The full baselines were recorded on
that run (`--record`). In neither mode has the contract (status), the kinematics, the jerk or the
acceleration rule failed once.

- **The 460 EMERGENCY cases of `full_test` were all granularity** - resolved by the band, which now
  judges them (see "The granularity band"); the record of what they were stays here (the core with the one park, seed
  `0x7a3c19e5d2b04f61`; every case logged and replayed at 1 / 10 / 100 sub-steps, scratch copy with
  `EM_OUT` / `OTG_SUB` in `test_util.h`, not in the repo). All 460 past a target - none past a limit,
  none moved while parked. `test_stress` 249, `test_scale` 54 (at 1e12 mm), `test_params` 36,
  `test_dec` 31, `test_abuse` 30, `test_scan` 21, `test_moves` 15, `test_vel` 9, `test_allparams` 6,
  `test_optimal` 6, `test_acc` 2, `test_jerk` 1. Beyond the tolerance by a median 1.0 um (2.5 x it),
  0.5 tolerances or less 88, over 20 tolerances 22; worst 0.18 mm (`test_stress` 2:0:7676: nine
  triggers, MaxVelocity up to 192 565 mm/s, a 24.5-scan ramp, arrives at 33 mm/s with 3393 mm/s^2,
  tolerance 1.6 um). Jerk ramps 20-30 scans 342, 30-50 57, 50-100 8, over 100 53 (`test_scale`, the
  rounding). Replayed: 447 gone at 10x, the other 13 (12 `test_scale`, 1 `test_stress`) at 100x, none
  left. So the watch's envelope edge (20 scans) sat where one scan still leaves um past a 0.4 um
  tolerance; the band (user: a tolerance for granularity tied to the cycle time) judges them now and
  passes every one.

- **The four long runs of the float filter, read case by case** (seeds under "The float filter"; 843 kept
  cases replayed on the core of commit 28a1d1d and at 1 / 10 / 100 sub-steps, scratch). The committed core
  prints the same report on 839; the other 4 are feed holds at a limit (the sign of a zero on 3, the
  decided feed hold outside a limit on 1). One EMERGENCY (`test_vel` 4:0:16451, first seed: 2.7 um past
  the band on a 53-scan ramp, a limit moved behind an axis braking away from it), gone at 10 sub-steps:
  the band `J dt^2 T / 4` is not quite wide enough there, not traced further. Velocity-rule growth: all
  gone at 100. Two test defects, **not fixed**:
  - `test_allparams` ("plain, all four random" 0:2:20321, 0:2:30960) does not fall with the scan
    (0.0367 / 0.0423 / 0.0424 mm). The test judges with the last `InPositionWindow`, but the window is
    redrawn with the parameters: it was 0.0465 mm when the stop was planned into it. On the largest
    window the move had, both pass at every scan.
  - `test_fuzz` inside 0:0:21110 "never comes to rest": 3 mm outside a limit, back at the jog speed
    3.6e-5 mm/s, 83 000 s; the budget is capped at 2e7 scans, 60 600 s.
- **Every failure left is granularity or a test defect** (seed `0x48b0fcefcecc1513`, the core with
  the turn rule; all 778 cases, kept then in `build/test-failures/full` (every run overwrites it;
  each case reruns from its seed), and every quick test whole, replayed at 1 / 10 / 100 sub-steps,
  see "Scan scaling"). Every position excess (EMERGENCY or not),
  every velocity-rule growth, the `test_abuse` endless swing (6:0:5459, gone at 100x), the
  `test_velocity` "past the command", `test_scan`, `test_scale` units and `test_optimal` misses go
  to 0. Typical: `test_params` 6:0:92 (quick) 0.103 / 0.023 / 0.0017 / 0 mm at 1 / 3 / 10 / 30x —
  a parameter change keeps J_applicable at 23 983 while `MaxDeceleration` drops to 3.3, a brake
  ramp of 0.14 ms at 242 mm/s, and the lost fraction of the first scan comes back over a 70 s brake.
  Not one case of a core error that does not fall with the scan. Second seed (`0x216d0c2c05e0df38`,
  the test fixes and the reverse floor in): 667 of 669 kept cases gone at 100x; the two that are not
  are the item above. Test defects found on the way,
  all fixed (the baselines are not re-recorded yet):
  - `test_limits` `Budget()` takes the time to the limit at `MaxVelocity`, not at the jog speed: a
    slow jog arrives inside the watched second. All 61 "jog: end" and 3 "still" failures; with the
    jog speed (`min(MaxVelocity, |jog|)`) the part measured 43 064/43 064 and 30 760/30 760, and the
    whole full `test_limits` (same seed) passes every check — known 0 — but the 30 EMERGENCY cases
    of "ahead", all granularity in the replay.
  - The watch's envelope (`TestRampShort`) and the rule's "ramp under one scan" use the `Jerk`
    parameter, not the carried J_applicable: after a parameter change the real brake ramp can be far
    under one scan and the excess is still an EMERGENCY (`test_params` 7:0:62, 6:0:92). Now
    `TestRampScans`.
  - The envelope looks at the acceleration ramp only, never at the velocity ramp `sqrt(V/J)`:
    `test_fuzz` "inside" 3:0:71518 has a 38-scan acceleration ramp but one scan of jerk moves the
    velocity half of `MaxVelocity` (0.16 s to reach it, 1.4 scans). Now `TestRampScans`.
  - `test_velocity` expects the jerk-limited time for a change smaller than `InVelocityWindow`; the
    at-velocity park lands it in one scan by design (does not change with the scan). Now a change
    within one scan of jerk (`J dt^2`) may land on the first scan.
  - `test_abuse` judged a swing on an axis outside the envelope as a failure (6:0:5459, a brake ramp
    of 0.005 scans, gone at 100x). Now granularity, as everywhere else.

- **What `full_test` found** (first run, seed `0x25cece14801f00d6`, 200 000 cases per test; every case
  reruns alone, its journal in `build/test-failures/full/`). Candidates, not traced unless said:
  - *Unforced overshoot after parameter changes*: `test_params` three random changes 314/21 739 moves
    (worst **49 m**, avg 1.9 m), all four redrawn 1126 (worst 15.9 mm), single parameters µm (1–36);
    `test_stress` 87 / 170 / 298 moves of 42 000 / 42 000 / 56 000 (1–3 / 4–6 / 7–10 triggers, worst
    240 mm / 11.7 m / 11.6 m); `test_jerk` Jerk down 26–678 of 16 667 per variant (worst 4.2 m);
    `test_dec` **MaxDeceleration raised** 1–9 per variant (worst 6.1 mm) — raising it should only
    make the stop easier.
  - *Velocity rule*: feed hold riding a limit (`test_vel`, 63–364 of 33 334 per variant, up to 110x
    `InVelocityWindow`); `test_allparams` 60–419 per variant, up to 1120x; `test_jerk` ~250 per
    variant, +2–3 %; `test_abuse` named axes 1–6 / 20 000 (+0.03–0.5 %), random axes up to +38 %.
  - *Inside the envelope, wild start* (`test_fuzz`, 2/60 000 runs, +11 %; 1/148 887 single scans):
    traced case 0:0:31804 — 1.84 x MaxVelocity towards the negative limit 0.012 mm away, a raised
    JerkApplicable (8 x) carried in: the stop on J_applicable brakes so hard that the velocity turns
    and settles 11 % past MaxVelocity the other way (scan 9). The limit and "velocity is always
    critical" pull apart.
  - *Endless swing on random axes in `test_abuse`* (15 / 200 000 rounds): every one an axis with
    MaxAcceleration 27–535 x MaxDeceleration and a deceleration ramp `D/J` far under one scan
    (outside the envelope). Traced case 7:0:1862: after a burst it parks never — a limit cycle round
    the target, 0.0346 mm amplitude, 0.42 s period, for 1000 s. One scan of acceleration towards the
    target costs hundreds of scans of braking.
  - `test_limits` jog ends late 69/43 064 (the budget, see above), "still" 3, turn 1; `test_scan` jitter 186 / 274 /
    785 of 40 000 (worst 0.014 / 0.026 / 0.091 mm); `test_scale` ±1e9 mm 4/36 364 (2.9e-5 mm), units
    10/72 728 (≤ 5e-6 of the length); `test_optimal` 1/72 727 0.26 % slow; `test_velocity` a change
    smaller than `InVelocityWindow` lands in one scan, faster than the jerk allows (40/57 142 — the
    at-velocity park's step, the velocity twin of "Parking is a velocity step").

- **The position watch in `full_test`** (seed `0x8a9bf30db45b0e49`, the core before the J_applicable
  fix): 24 282 EMERGENCY cases in 14 tests, three kinds. (1) Most of them, by count: a stop ending
  1–9 windows (nm–µm) further than allowed on jerk ramps just over 20 scans — granularity (three
  `test_moves` cases: 1.2–8.8 windows at 1 ms, 0 at 0.1 / 0.01 ms, 185–380 x `J*dt^3`); now inside
  `TestPastTol`. (2) J_applicable letting go past the target / outside a limit — fixed (see
  J_applicable). (3) `test_fuzz` 1:0:151, not traced: running away from the negative limit at 1.55 x
  MaxVelocity, jog -1353, J_applicable lowered to what MaxVelocity needs (`a²/(2(V+v))` on V =
  MaxVelocity, not the jog speed; the limit behind is not "ahead"), the turn settles at -2275 mm/s
  into the limit 598 mm behind: 669 mm outside, the watch allowed 0. Rerun alone on the current
  core and on the one before the turn rule: it passes on both (the J_applicable fix, or the case
  draws changed with `test_fuzz`; not told apart). The `WORSE` lines of the 2nd/3rd
  full runs were 1–2 cases each on checks the 1-run baseline never saw fail, the core unchanged: draws.
  Also found: every "allowed" overshoot was computed with the near-side formula, negative once the axis
  is past the target, so a parameter lowered after a forced overshoot was counted as unforced (traced
  `test_params` 7:0:0: MaxDeceleration 347 -> 78 at 557 mm/s, 387 mm past, physics forces ~2347 mm, the
  test allowed 833) — `TestStopPast`. Quick, same tests, core before -> after the fix: EMERGENCY 108 ->
  27, and with the turn rule (J_applicable and the search's no-turn floor) 27 -> 14; failing runs over
  the must-pass checks 31 -> 25, velocity rule 8 -> 5; tests a plain move runs print identically
  through both; `bench_scan` unchanged. The three single-move velocity failures that were new to the
  quick cases (`test_jerk` plain, `test_allparams` jog, `test_fuzz` jittered) are gone; one appeared
  (`test_allparams` limits+commands 2:2:45, +1.77 x): parameters redrawn while running away past the
  target (MaxVelocity 35.6 -> 0.065, MaxDeceleration x630, Jerk x1900), the search brakes so hard the
  velocity settles past V the other way — the known one-sided velocity test, on a history the change
  moved. The quick search floor alone changed only park counts (a handful). `full_test` A/B on one
  seed (`0x48b0fcefcecc1513`, the same tests, the core before the turn rule against after):
  EMERGENCY 6609 -> 2341 (`test_jerk` 1997 -> 37, `test_abuse` 1001 -> 257, `test_allparams` 1048 ->
  177, `test_fuzz` 763 -> 298, `test_stress` 469 -> 295, `test_params` 1154 -> 1100, the rest
  unchanged); failed runs over all must-pass checks 9484 -> 4464. `test_jerk`'s velocity rule
  (267 + 257 + 274 + 43 + 229 runs) and its position checks went to 0. The one increase: `test_vel`
  moving limits +1 / +3 runs, on lines that already fail ~340 times (the feed hold riding a limit).
  All 297 EMERGENCY cases kept in `build/test-failures/full` fail the same on the core before, and
  so do the four `WORSE` lines (first failures on a one-run baseline: draws). What is left is
  mostly small: ~90 % of the kept cases are under 3 x the tolerance (µm). The biggest group is
  `test_params` "all four redrawn", 931 / 21 739; three traced are plain moves with MaxVelocity
  raised, 0.7–1.5 µm past on jerk ramps of 20–33 scans (granularity? not measured at 0.1 ms).
  The journal prints positions to 6 digits, so far from zero (1e5–1e6 mm) it cannot show the excess.
- **Outside the 20-scan envelope a fallback scan can throw the axis far past MaxVelocity**
  (`test_fuzz` outside, `info`: velocity rule 24/6000 at 20k quick cases, |v| up to 77 x). Traced:
  standing 0.03 mm outside a pair of limits 0.07 mm apart, jog 0, a 0.64 s scan against a 0.3 ms
  deceleration ramp. The feasible jerks are (0, ~0.5] — strictly inside the search interval
  [-19 325, 19 325]; the midpoint 0 fails ("closer than it already is" is strict), the bisection
  collapses to the bottom, the top overshoots, and the fallback's "standing, kill the acceleration"
  applies the full jerk towards the limit for the whole scan: 18 x MaxVelocity in one scan, 42 m past,
  then back at MaxVelocity with the acceleration flipping ±78 every scan. The two-sided limit test,
  amplified by a scan 2000 ramps long; inside the envelope the same miss is granularity. That test is
  gone (the stand command parks on its limit); the info line is not: full `test_fuzz` outside single
  scans velocity 40 -> 39 of 148 k, not traced again.

- **Scan jitter overshoots a little.** With the period varying per scan or stepping 1 → 4 ms, a
  move stops past its target by μm to 0.04 mm (1–10 of 400 moves): the scan plans its own end, not
  that the next one is longer. Rules (jerk, acceleration, velocity) all hold. Within the granularity
  band on each scan's own period (`test_scan` passes in quick since the band): the same granularity
  as a fixed scan, a longer scan a coarser one.

- **Past the target further than the hardest stop at the change** (found by the new overshoot check
  in `test_params` / `test_stress` and the Fibonacci tests; figures before the J_applicable fix and
  `TestStopPast`, both of which explain traced cases — to be measured again). After a forced
  overshoot the axis ends up a little further than the hardest stop: stress 7/2000 moves (worst
  359 mm, avg 55), params all four redrawn 14/250 (worst 1.47 mm), three random changes 7/250 (worst
  159 mm), `test_jerk` Jerk down 14/900 (worst 6.8 mm, moving limits). Note: a move that breaks the
  velocity rule also fails its position check (`passed = rules_ok && ...`), so in `test_vel` /
  `test_allparams` the position lines with "excess 0" are the velocity defect counted a second time.
- **Velocity growth under a Fibonacci jerk/parameter storm**: `test_jerk` 10/900 moves (worst +1.1 %),
  `test_allparams` 4/900 (worst +203 %). Not traced.

- **Velocity growth left.** Settling velocity grown above `MaxVelocity`: `test_params` three random
  changes 1 scan (+0.09 %), J_applicable placed exactly on the boundary, where `settle_now ==
  vel_bound` falls to "brake the motion" (fixing that tie measured worse, see J_applicable).
  Everything else is 0 since the fallback learnt to release (was 37 / 681 scans in stress / abuse).
  A feed hold with no limits shows it too (`test_vel` 5:1:2656, seed `0x7a3c19e5d2b04f61`, 1 of 33 334):
  the settling velocity exactly on 0 (3.5e-18), the next scan one more full jerk on the braking side,
  settled 1.5 windows past 0 the other way. Not traced.
- **What the park costs: a micro-move where the scan leaves more than a two-scan rest.** A discrete
  arrival on a short ramp leaves more than the park takes (traced, `test_optimal` 3:0:10, a 3.7-scan
  ramp: past the target by 4.8e-5 mm with `v` = 15 `J dt^2` and the whole deceleration still on,
  3.7 `J dt`; 15 scans to rest); the axis then closes the window-sized error with a jerk-limited move.
  Short ramps pay most: `test_optimal` "ramps to 2 ms" 3 moves late in quick, up to 3.7 % (that one:
  6 / 2.6 / 0.19 ms late at 1 / 0.1 / 0.01 ms - it falls with the scan, but the test's rerun at a
  tenth of the scan still fails it); `test_scale` +-1e9 mm 2 moves late (the position's rounding).
  The two-scan rest (see the park) took +-1e9 from 8 late moves to 2 and the worst `test_optimal`
  excess from 0.0199 to 0.0128; a larger bound cuts real motion (3 scans: moves 1 % before the
  shortest jerk-limited move). What is left is short-ramp granularity against the
  test's time allowance, not the park; the allowance stays (decided, user).
- **Overshoot not forced moved a little** with J_applicable and the release (`test_abuse`, info):
  hard/soft 384 → 423 (worst 2.4 → 2.87 mm), 10-scan ramp 76 → 94 (1.99 → 2.63 mm), ordinary 78 → 79;
  `test_moves` short ramps 171 → 177 (worst unchanged 0.188 mm). Not traced.
- **Feed hold riding a software limit turns the velocity past 0** (`test_vel`, 7/1800 moves, all
  with limits; settling velocity up to 30x `InVelocityWindow`, reported as `FALLBACK`). Mostly gone
  with the limit test (full: 0 / 1 / 0 / 10 of 33 334 left, limits / limits+commands / jog / moving
  limits); the rest not traced, what follows is the old trace. A hold that
  arrives while the axis brakes onto a limit on its hardest stop: the stop no longer fits exactly
  (constant jerk per scan, granularity), the fallback's "brake the motion" branch decides its release
  on the start of the scan and holds `max_dec` one scan too long — the velocity crosses zero by up to
  `max_dec * dt` and comes back. Invisible with `MaxVelocity > 0` (crossing zero breaks no bound).
  The end-of-scan release was measured worse once (see "Software limits"); a release jerk solved
  inside the scan is not tried. Not fixed.
- **Frozen with nothing to brake on.** A broken motion parameter on a fresh state (no
  `LastValidLimits` yet, `MotionConstraintsInit` zeroes all four, so a forgotten field does this), or a
  broken state / `deltaTime`, still returns the state as handed in: the position does not advance
  while the velocity may stay non-zero. It is reported (`FROZEN`), not solved; latching and a derived
  jerk stay with the motion layer. A missing jerk derived as `a^2/v` measured 161/1000 moves
  overshooting at 1 ms (worst 0.2 mm), against 524/1000 and 1.6 mm for "reach the acceleration in one
  scan".
- **Velocity window.** Like the position window, `InVelocityWindow` must exceed what one scan of
  full jerk changes (`jerk*dt^2`): with a jerk ramp under one scan the velocity hunts ±0.009 mm/s
  around the command and never enters the default 1e-3 window. A park there zeroes more than the
  window and says so (`PARK_STEP`); the default window is under one scan of jerk for any J above 1000
  at 1 ms, so with defaults an ordinary axis reports it on most moves (10 of 16 on `test_input`'s two
  fixed axes). **Decided (user): it stays a known warning** - `MotionConstraintsInit` keeps 1e-3 mm/s, the
  window is the motion layer's to widen.
- **Fast regime overshoot, ordered limits too.** With jerk ramps of only a few scans (`a/j` close to
  `dt`) moves overshoot (262/2000 for ramps of 10 ms to 1 s at 1 ms; worst 10.9 mm at 1 ms →
  0.11 mm at 0.1 ms, so it is granularity). The "zero overshoot" headline only holds for the ranges
  the earlier sweeps used. Measured by ramp length (`min(MaxAcc, MaxDec) / Jerk` in scans): under one
  scan 34.6 % of moves overshoot (worst 5.29 mm), from 20 scans on 0 %. So the condition is
  `Jerk <= min(MaxAcceleration, MaxDeceleration) / (20 * deltaTime)`, with `InPositionWindow > J*dt^3`
  and `InVelocityWindow > J*dt^2`; checking these belongs to the motion layer, not the core.
- **The scratch `wall.c` target half** (running away from a target, nothing forced) is not in
  `tests/`; the limit half is `test_limits` "turn".
- **No hardware.** Everything is simulation; scan jitter and a drive that cannot follow the jerk
  command are unmodelled.
- **No rotary / modulo axes.** Position is linear; the shortest-path decision and an unwrapped target
  are the caller's job.
- **Non-zero target velocity** is not supported — the core always arrives at rest. This is what would
  let it guarantee a corner velocity instead of leaving blending to the caller.

## Real-time hardware rig (outside this repo)

The core is next tested on real hardware; the rig's code lives in `~/Documents/rt-hw`, not here (the
repo stays the core only). Target: Raspberry Pi 3B+ (`ssh root@192.168.1.103`, aarch64 Cortex-A53,
Yocto, Linux 6.18 PREEMPT_RT, BusyBox, no compiler; a KronEditor `plc-agent` runs there, leave it
alone). EtherCAT on `eth0`, which is USB (`lan78xx`): one process-data exchange takes ~280 us mean,
~435 us worst - the floor for the cycle, 1 ms is fine. Built on the host with KronEditor's clang +
aarch64 sysroot (`~/Documents/KronEditor/toolchains`, resource dir `lib/clang/21`), toolchain file
`rt-hw/aarch64-toolchain.cmake`; SOEM from GitHub in `rt-hw/SOEM`. One drive: D5V120E, CiA402 CSP
(PDO: Control Word, Target Position / Error Code, Status Word, Position Actual), 17 bit encoder
(131 072 counts/rev), gear 1:1, minimum cycle 100 us, motor unloaded. It refuses OP with AL 0x30
unless Sync0 is started in the PRE-OP -> SAFE-OP hook (after `ecx_configdc`). Enable takes ~3.6 s in
"switched on". `rt-hw/ecat_spin` (SOEM, DC Sync0, SCHED_FIFO 80 on CPU 3, mlockall) turns it and logs
every cycle; first run at 1 ms: wake latency max 21 us, no WKC loss, 3 SM events missed in 9 s; the
drive lags its target by ~57 ms of travel (31 deg at 1.6 rev/s, no velocity feed-forward - drive
tuning, not the core).

`rt-hw/wrapper` (asked for by the user, outside the repo) is a thin axis over the core (`axis.c`:
holds the state, one `GenerateTrajectory` per scan, units <-> counts, the core compiled straight from
`src/` with `-fno-math-errno -ffp-contract=off`) and `retarget_test`, which hands random targets at
random moments and logs core state, setpoint and position actual value every cycle; `analyze.py`
reports per change (see its README). First runs (unit = motor rev, vmax 2, acc / dec 20, jerk 400,
1 ms): the setpoint holds every parameter exactly (|v| 2.0000, |a| 20.000, |jerk| 400.00), never
passes a target except where forced (`FORCED_OVERSHOOT`, a target put just behind the moving axis),
no core error; the core call 2.5 us mean, 20 us worst on the A53; wake latency max 17-32 us. The
drive lags the setpoint by ~0.11 rev at 2 rev/s and settles slowly (still ~100-200 counts off 0.5-2 s
after the core parks): drive tuning, which any comparison of setpoint and actual has to allow for.
Handwheel (`retarget_test mode=wheel`, `wheel_analyze.py`; 389 clicks at 2-100 /s and 1788 at
5-300 /s, detents 0.001 / 0.01 / 0.1 rev): the setpoint never passes a stroke's extreme and reverses
exactly as often as the wheel (no bounce); its only steps are the park's (|da| up to ~1.5 J dt,
3-5 parks a run, by design) and, where a click lands while it brakes onto the previous one, a
velocity dip below 0 the jerk cannot avoid (back by ~1e-7 rev, 0.02 counts). It stops between clicks
only where they come slower than its move per detent (~10-25 /s). The actual passes a stroke's end
by up to 0.009 rev (drive overshoot, |a| up to 1.5 x the setpoint's).
Brutal mode (`mode=brutal`: targets, some past a limit; jogs, some above `MaxVelocity`; stops; feed
holds; limits moved, sometimes behind the axis; one or all four motion parameters x`lowmin`..x3 of
their base; 1 ms..0.8 s apart; `vcap`, `lowmin`): 3 runs, 1 180 events. Checked afterwards per cycle
against the parameters in force (scratch scripts, not in the repo): over all seven hardware logs
(215 523 cycles) jerk, acceleration, the velocity rule and the kinematics 0; position commands past
the target further than forced 0 of 440, velocity commands 0 of 257, limits never further out than
the stop at the change (worst 1.4e-6 rev); at 1500 rpm the motor passes a setpoint turn by 0.0002 rev
at most. Three traps in reading the actual position, all lag on the far side, never overshoot:
measure "past" only while the motor moves that way. **The rig's limits**: the drive runs on 24 V
(`0x200D:18` bus voltage 0.1 V units) for a 48 V / 3000 rpm motor, so it tops out near 27 rev/s and
~400 rev/s^2; asked 50 rev/s it fell 8 rev behind, and switching it off at ~27 rev/s reset the drive
(power-on time counter went back, link down 4 s, no fault recorded; braking voltage is set to 72 V,
likely above the supply's protection). After that reset the PDO mapping was the drive's 35 / 42 byte
default: the 6 / 8 one had been written by KronEditor's runtime, so `ecat_drive.c` writes it now.
`retarget_test` brakes with the core (velocity 0) on `ferr`, disables only at 2 x `ferr`, ends at
once on a lost link. README "On real hardware" has the results and three figures
(`docs/figures/hardware/`), drawn by `rt-hw/wrapper/make_figures.py` from `brutal3.csv` / `wheel1.csv`.

## Multi-axis, if it comes up

A **coordinated straight-line** move reduces to this core exactly: run it on the path parameter `s`,
project with `x_i = A_i + (s/L)*(B_i - A_i)`, `v_i = s_dot * u_i`, and map the limits down with
`min_i(MaxVelocity_i / |u_i|)` and the same for acceleration and jerk. Every axis is a scaled copy of
one profile, so **time synchronisation is free** — there is only one time base and no prescribed
duration to hit. That part is pure wrapper work.

It breaks on: a start velocity not parallel to the new direction (online, the direction turns every
scan, and the perpendicular component cannot be expressed by one scalar — this is the serious one);
independent per-axis targets, which have no common direction to project onto; and curved paths, where
a `kappa * s_dot^2` term makes the limit mapping state dependent.

## Build

```bash
cmake -B build -S .
cmake --build build -j
./build/tests/quick_test                   # 1000 fixed cases per test, all cores, a summary: the check after a change
./build/tests/full_test                    # 200000 random cases per test, a new seed every run
(cd build && ctest)                        # the quick tests one by one
./build/tests/test_moves --full --seed=0x... --case=P:S:I       # one case of a full run, alone
gcc -fsyntax-only -std=c99 -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Isrc src/TrajectoryGenerator.c src/TrajectoryMath.c   # zero warnings
```

Targets: `motioncore`, a static library holding the C core alone (links nothing; the tests link `m`
themselves); `test_brake`,
`test_moves`, `test_params`, `test_stress`, `test_abuse`, `test_limits`, `test_input`, `test_vel`, `test_acc`,
`test_dec`, `test_jerk`, `test_allparams`, `test_optimal`, `test_scan`, `test_scale`, `test_velocity`,
`test_retarget`, `test_fuzz`, `test_filter` (each quick by default; `--full`, `--seed`, `--trials`, `--part`,
`--case`, `--record`), and the two runners `quick_test` and `full_test`, one source
(`tests/runner.c`, `RUN_FULL` 0 / 1): every test compiled again as an object library with `main`
renamed to `<test>_main`, each part run as a forked child process with its output in a temporary
file (statics stay apart), `-j N` at once (default: the cores), exit 0 / 1 known defects / 2
regression; not ctest entries, they would run everything twice. Without `fork` (not POSIX) the
runner runs the tests one after the other in-process
(option `OTG_BUILD_TESTS`, default on); `bench_scan`, the cost measurement. Default build type
`Release`. The core is compiled with `-fno-math-errno` — it lets `Sqrt` be the CPU's instruction
with no libm call (without it the integer root runs: the same bits, slower) and changes no result —
and `-ffp-contract=off`, which keeps `a*b + c` two roundings: GNU C
fuses it into an FMA wherever the CPU has one, and `-march=native` then changed 47 report lines; the
tests get it too. **Never `-ffast-math`**: it reassociates the formulas, and every verification
figure in this file was taken on the exact ones. A controller compiling the two `.c` files itself needs
the same two flags, and gains from `-flto` (`OTG_LTO`, on by default here for `motioncore` with GCC,
see "Speed"; never with `OTG_COVERAGE`). `-DOTG_FLOAT_FILTER=ON` forces the float filter on here (all
tests through it, the reports the same digit for digit). `-O3` measured no faster than `-O2` without LTO,
1-4 points faster with it (see "Speed").

The core is `src/TrajectoryGenerator.h/.c` (the motion only), `src/TrajectoryMath.h/.c` (the
arithmetic, internal) and `src/TrajectoryFilter.h` (the float filter, internal) and depends on nothing. Testing is
discrete: scan-by-scan simulations in `tests/`, run by `quick_test` / `full_test` (and `ctest`),
checked against numbers.

**Docs.** `docs/diagrams/*.drawio` explain the motion logic (scan flow, brake profile, jerk search,
stop points, swing, reversal, strategies, acceleration at a reversal, fallback, ramp vs overshoot);
`docs/figures/*.png` are their exports; `docs/paper/motion_core.tex` is an article built on them.
Every curve in a diagram was drawn from real core calls by a Python generator (ctypes on the built
core) that is **not in the repo** — it lived in a session scratchpad, so regenerating means
rewriting it, and a regenerated `.drawio` overwrites hand edits. `docs/jerk limited motion.drawio`
and `docs/scratch.drawio` are the user's own. Tools, both in `~/.local/bin`:
```bash
drawio --no-sandbox -x -f png -s 2 -b 16 -o docs/figures/X.png docs/diagrams/X.drawio   # AppImage, export
(cd docs/paper && tectonic -X compile motion_core.tex)                                    # warning-free
```
The paper describes the core as it is at that commit; when a decision changes (the acceleration
rule, the fallback, the limits) its sections change with it.

## Code style

- Comments are **English, lowercase, short**, at the end of the line with `//`. One line is enough —
  no derivation blocks.
- Allman braces, 4 space indent.
- Formulas written out **fully parenthesized and unsimplified**, inline where they are used. Pulling a
  reusable *quantity* into its own function is fine when something else has to evaluate it.
- Fractions written as fractions, `(1.0 / 6.0)`, never truncated decimals like `0.1666667`: the
  compiler folds them at no cost, and the truncated `0.1666667` put a 2e-7 relative error into every
  brake distance (2.3e-4 mm measured, more than the default `InPositionWindow`).
- `dmin` / `dmax` (static inline ternaries), not `fmin` / `fmax` — the libm pair is NaN aware and
  compiles to a call instead of a `minsd`. `Sqrt`, `Abs`, `IsFinite`, never `sqrt` / `fabs` /
  `isfinite`: the core includes no library header.
- `Div(a, b)` for every division at run time, never `/`: without a double FPU `/` is the compiler's
  slow soft division. A division of the brake by `jerk` or `max_dec` is a multiply by the set's
  reciprocal (decided, user). A constant fold, `(1.0 / 6.0)`, stays a `/`; so do the fallbacks inside
  `SoftDiv` and `SoftSqrt`, which are meant to be the compiler's.
- Loop invariants may be hoisted out of the jerk search, but **only where the split does not regroup
  the arithmetic**: the polynomials sum left to right, so `vel_dir + acc_dir*dt` splits off exactly
  while `dt*dt` does not. The one exception, decided (user): `dt^2/2` and `dt^3/6` of the search's
  end-of-scan state, worked out once per scan.
- Cases laid out as a decision tree of `if / else if / else`, each branch commented with the condition
  it handles.
- Intermediate results go into clearly named locals.

## Working style

- **The user writes the code.** Do not change logic unless asked; do what was asked.
- **Point out bugs, do not fix them unprompted** — ask first.
- Measure before claiming. Report what the measurement says, including when it contradicts the
  suggestion that was just made.

## Context

- **Prior art**: jerk-limited online trajectory generation is a worked field. **Ruckig** (open source,
  multi-axis, time-synchronised, arbitrary target states) and its predecessor **Reflexxes** are the
  reference points; every large CNC and robot vendor has an in-house equivalent. This core is the
  single-axis, zero-target-velocity case — an easier problem. The value here is ownership,
  auditability and the verification trail, not novelty.
- **Ruckig comparison** (not in the repo, `~/Downloads/ortg_vs_ruckig_fair.py`, `--ortg-dir` for a
  local checkout): both cores online on the same grid, the same arrival test, ORTG's `Error` /
  `ErrorId` read, Ruckig's caller-side stop measured too, ORTG excesses rerun at 0.1 ms. Last run:
  move time equal on the grid; cost per call ORTG ahead when the input changes every scan (p99 274 vs
  531 ns), Ruckig ahead in an ordinary move (62 vs 157 ns mean, it samples a precomputed profile);
  Ruckig fails from physically keepable starts (17/8000 realistic, 34/8000 extreme), ORTG never;
  ORTG velocity excesses all fall with the scan.
- **Licence**: the repo is **GPL-3.0**, which is copyleft — anyone distributing a product built on it
  must release that product under GPL-3.0 too. Wording like "free for anyone to build on" reads as
  permissive and is misleading under it. `SoftSqrt` follows musl's `sqrt` (MIT, GPL-compatible) and
  credits it in a comment; whether to carry musl's copyright notice in the repo is the user's call. If the intent is genuinely "use it anywhere, commercial
  included", the licence has to change (MIT / Apache-2.0, what Ruckig uses). If it changes, the
  README's framing changes with it.
