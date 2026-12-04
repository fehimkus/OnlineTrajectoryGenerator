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
say it the other way and the user reads axis travel limits. The struct is still named
`MotionLimits`; whether to rename it is the user's call.

**`deltaTime` is a plain parameter.** Calling the core on a deterministic cycle is the integrator's
responsibility, not the core's.

## Interface

```c
typedef struct { double MaxVelocity, MaxAcceleration, MaxDeceleration, Jerk,
                        NegativeLimit, PositiveLimit, InPositionWindow, InVelocityWindow; } MotionLimits;
typedef struct { double Position, Velocity, Acceleration, JerkApplicable;
                 MotionLimits LastValidLimits; double LastValidJerkApplicable; } MotionState;
typedef enum   { MOTION_COMMAND_POSITION, MOTION_COMMAND_VELOCITY } MotionCommandKind;
typedef struct { MotionCommandKind Type; double Target; } MotionCommand;     // mm, or mm/s
typedef enum   { MOTION_ERROR_NONE, MOTION_ERROR_STATE, MOTION_ERROR_DELTA_TIME, ... } MotionErrorId;
#define MOTION_WARNING_FROZEN / _FALLBACK / _FORCED_OVERSHOOT / _OUTSIDE_LIMIT / _LIMIT_AHEAD /
        _TARGET_CLAMPED / _VELOCITY_CLAMPED / _JERK_RAISED                     // bits
typedef struct { MotionState State; double Jerk, BrakeDistance; int InPosition, InVelocity;
                 int Error; MotionErrorId ErrorId; unsigned int Warnings; } TrajectoryStep;

void   MotionLimitsInit(MotionLimits *limits);      // C structs carry no defaults; restores the two windows
double BrakeDistance(double cur_vel, double cur_acc, double max_dec, double jerk);
TrajectoryStep GenerateTrajectory(const MotionState *, const MotionLimits *,
                                  const MotionCommand *, double deltaTime);
```

**The core is C99**, `math.h` and nothing else, so it drops into a controller as it is; the header is
`extern "C"` guarded for C++ callers. The arguments are `__restrict` pointers. A C++ caller has to
value initialise the structs (`MotionState s{};`) — the defaults the C++ version carried are gone,
`MotionLimitsInit` is what puts the two windows back.

`MotionState.JerkApplicable` is written by the core and handed back by the caller with the rest of
the state (`st = step.State` does it). It is the jerk bound the last scan was solved with; 0, or
anything not above the `Jerk` parameter, means the parameter; NaN, inf or negative is a broken input
(see "Broken input and status"). The core still keeps
nothing: this is state, like the velocity (decided, user — see "J_applicable").
`MotionState.LastValidLimits` and `LastValidJerkApplicable` are the same kind of state: the last
limit set that was valid as a whole and the JerkApplicable the last scan was solved with, written by
the core and handed back; zeroed means none known yet.

The command kind is a named enum rather than a bare `double` so the **unit of `Target` is written at
the call site**. Both kinds run through one function split by a single `if`; everything after the
split is shared.

`MotionLimits` holds whatever constraints are in force for this scan. A motion block folds the
*command's* dynamics and the *axis's* limits into these fields — the core does not care which is
which. (A rename to `MotionConstraints` was proposed for that reason and is still undecided.)

## How a scan works

1. **Check the input** (`GenerateTrajectory`, then the body runs in `Scan`): see "Broken input and
   status". The limits are used **exactly as handed in** — never reordered,
   raised or written back. Comparing them with each other is a unit error (mm/s against mm/s²); an
   earlier `OrderLimits` did that and silently raised the acceleration of any axis whose ramp lasted
   over a second (5x, jerk 33x measured). Nothing degenerates with unordered limits.
2. **J_applicable** (`ApplicableJerk`, below), then the **brake distance** of the state the scan was
   entered with, on it, handed out before anything moves. Every later step runs on J_applicable.
3. **Park check.** In position (or at velocity) → zero the motion and return. Without a window the
   axis can never settle: the envelope's slope runs away at the target, so a finite scan only ever
   hunts around it. A park branch returns early, so **anything it skips is not checked at all** — it
   must not bypass the software limits.
4. **Search the jerk.** A bisection over `[-Jerk, +Jerk]` for the largest value whose **end-of-scan**
   state still satisfies every constraint:
   - `-acc_limit_down <= a' <= acc_limit_up`
   - `v' + a'|a'| / (2*jerk) <= vel_bound` — where the velocity settles once that acceleration is nulled
   - position commands: can still stop on the target, counting the way back after a turn (below)
   - `stop_pos` inside the software limits, or at least closer to them than the axis already is
5. **Fallback** when nothing is feasible: first the top of the interval is tried (outside a limit
   the bottom is not the easiest jerk, see "Software limits"); then relieve the constraint that is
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
`OUTSIDE_LIMIT`, `LIMIT_AHEAD`, `TARGET_CLAMPED`, `VELOCITY_CLAMPED`, `JERK_RAISED`, `FROZEN`.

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
only when the jerk is too large — except the negative software limit, still two-sided — so the
feasible set is one interval and the search finds its upper end. ~48 % of scans come out at exactly `±Jerk`, ~51 % at zero, and
only ~0.2 % carry a fractional value — the switching scans. Snapping those to bang-bang brings the
overshoot back, so they are load-bearing.

`BISECTION_STEPS` (internal to the `.c`) is the number of halvings. It saturates around 16; the cost
is under 0.1 µs per scan on this machine (bounding the interval took it from 0.072 to 0.094 µs:
midpoints no longer fail cheaply on the acceleration test, so more of them reach the brake check),
with no allocation, no recursion and no unbounded loop, so the cost is the same every cycle. Because a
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
  smallest jerk whose `BrakeDistance` fits, by bisection (it falls as the jerk grows); if not even the
  cap fits, the cap. The velocity command is not a constraint here: no limit worth a harder jerk.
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

Three rules, measured together on `test_limits` (before → after: further past a limit than the
hardest stop 154+48+181+319 runs, worst 269 mm → 0; InPosition outside a limit 154 → 0; wrong ends
551+45+179+329 → 1):
- **A position target past a limit is the limit.** The core stops there with the target's own stop
  test, the way back after a turn included, and drives back to it from outside whatever it was told.
  `InPosition` stays 0 there: the target given is not reached (decided, user).
- **With limits on, a jog is a move to the limit it runs at**, the jog speed its velocity bound.
  Far from the limit that is the same jog (the at-velocity park still applies, `InVelocity` as
  before); near it the stop is the position mode's, and the command no longer stands in the way of
  braking for it (that was the −100 → −90 jog breaching by 4–108 mm). A jog of 0 outside a limit
  drives back in and stands inside — where inside is not asked (it overruns the limit inwards by its
  brake distance: the core does not remember it was outside).
- **The fallback releases its brake** (above). Held to v = 0 the brake threw the axis back the
  other way and an axis that could not stop on a target next to a limit swung across the limit for
  ever. It also took the velocity growth in stress / abuse to 0.
- **Before the fallback the top is tried.** Outside a limit "closer than it already is" fails for a
  jerk too small, pass 0 fails and the search collapsed onto the bottom; the fallback then "braked"
  a velocity of 1e-13 outwards and the axis crept out at 4e-4 mm/s for ever.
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

- running towards it (`v' >= 0`): `BrakeDistance(v', a')`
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
makes it work. The software-limit test itself still uses the signed brake distance without the way
back; limits get the turn by being the target (a clamped target, a jog as a move to the limit — see
"Software limits").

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
a turn itself (see "Stopping on the target"); the software-limit test does not, and gets it by
the limit being the target (see "Software limits").

## How to verify a change

Claims here are measured, never estimated. Several plausible-sounding fixes were adopted and then
backed out because measurement contradicted them — assume the same will happen again.

- **Run `ctest` first** (`tests/`, plain C, ~45 s; or `build/tests/test_all`). `test_brake`: brake distance against the
  reference. `test_moves`: the review cases, independent-parameter sweeps, mirror, velocity
  commands, unusable input. `test_params`: motion parameters changed mid-move. `test_stress`: 2000
  moves with 1–10 random triggers each (a trigger scales motion parameters x0.2..x5 and/or hands in a
  new command), 1 ms. `test_abuse`: a **deterministic** matrix, no random numbers — 5 base axes x 24
  parameter patterns (each parameter x0.1/0.5/2/10, all four, mixed) x 6 moments picked from the state
  (standing, speeding up, cruising, braking, near the target, just parked) x bursts 1 scan / 10 ms /
  100 ms apart x 5 command kinds; 3 rounds per script (burst and settle; new command and burst;
  another burst without waiting, then settle), 8640 rounds, ~9.4e7 scans, ~8 s. Both expect 0 jerk,
  acceleration and NaN violations and 0 swinging; a round counts as a forced overshoot when the
  hardest stop at the last change already passes the target. `test_limits`: software limits, both
  sides — the limit moved behind the axis (left outside it) under seven commands, a jog into the
  limit changed on the way, an axis running away and braking hard (the old scratch `wall.c`), the
  limit moved ahead of a running axis. `test_input`: NaN / inf / out-of-range command, scan period,
  software limit and state; feed hold (`MaxVelocity` 0 mid-move: no error, rules, within its brake
  distance, standing exactly); a broken field of the limit set mid-move at three moments (reported
  with the right `ErrorId`, stopped on the previous set, that set carried on unchanged); no valid set
  known (frozen, or braked on the motion parameters when only a limit is broken); one constructed
  case per warning bit; plain moves report nothing unless they overshoot; a broken `JerkApplicable`
  gives exactly the stop on the previous one. `test_vel` also draws `MaxVelocity` = 0 (feed hold)
  at ~10 % of its lowerings, released to the base when the clock runs out; `TestCheckScan` judges the
  velocity rule under a hold on `InVelocityWindow` instead of `MaxVelocity`. `test_vel`, `test_acc`, `test_dec`, `test_jerk`, `test_allparams`
  (shared code in `test_random.h`): motion parameters redrawn on a **Fibonacci clock** — from a random
  moment of each move, changes 1, 1, 2, 3, 5, 8 … scans apart (~22 per move, up to ~30 s), each drawn
  from the move's base value, never compounded: one parameter raised x1..x100 or lowered x0.01..x1,
  or all four x0.01..x100 (user). Each runs six ways: plain, with software limits (target
  sometimes beyond one), limits plus a new target at ~30 % of the changes, a jog between the limits
  (speed and direction redrawn at ~30 %), limits moved at ~30 % (sometimes past the axis, which is
  left outside), and a velocity command with no limits (redrawn at ~30 %; between two changes the
  velocity may pass the command, clamped to MaxVelocity, only as far as the state's settling velocity
  at the change carried it, and it has to land exactly on it). `test_velocity`: velocity commands,
  no limits. One order lower than a position move, so the shortest change is closed:
  `dv/A + A/J` (`dv >= A^2/J`) else `2 sqrt(dv/J)`, on MaxAcceleration while the speed grows and
  MaxDeceleration while it shrinks. Same-sign changes within 0.5 % + 3 scans of it (misses rerun at
  a tenth of the scan); crossing zero between one phase of the whole change on the larger
  acceleration and the two phases braking then speeding up; any start state with an acceleration on,
  a new command mid-change, per-scan jitter — every one lands exactly, holds, and never passes the
  command unless forced. All pass. `test_optimal`: rest-to-rest move time against the closed-form shortest
  jerk-limited move (phase from 0 to v: `T = v/A + A/J` if `v >= A^2/J` else `2 sqrt(v/J)`, distance
  `v T / 2`; peak velocity by bisection when MaxVelocity is not reached) — within 0.5 % + 3 scans,
  and never shorter. Measured: the core converges on it (1.00000–1.00002 at 0.01 ms); a miss is
  rerun at a tenth of the scan and counted as granularity if it is gone there — the scan-scaling
  method, automated. `test_scan`: overshoot at 1 ms must at least halve at 0.1 ms (113/113 do);
  per-scan jitter 0.5–1.5 ms and 0.1–3 ms; period steps 1 → 4 → 0.25 → 1 ms. `test_scale`: the same
  move from 1e3 .. 1e9 mm (both signs) parks in the window, in time, no further past; units scaled
  x1e-6 .. x1e6 give the same move to rounding; 1e12 mm is reported (a double carries ~2e-4 mm there,
  past the default window). Time in every test is scans, never the wall clock.
- **Report format, every test** (`TestRate` / `TestRuleRates` in `test_util.h`): each check is
  `passed/runs (rate)` per run — move, round, state, case (user) — with the max and average excess
  over the runs it failed, in the unit printed; the first `TEST_SHOW_MAX` failures are printed with
  their state. A run past its target or a limit by no more than the hardest stop at the last change
  carried it (on the jerk the core may use, `TestStopReach`) passes and is counted as `forced`; one
  that ever ran a jerk ramp under 20 scans and overshot is counted as `granularity`, not failed.
  The per-scan rules (jerk, acceleration, velocity) are judged per run on a per-run `TestRules`.
  **Known defects fail (decided, user): `ctest` stays red until the core is fixed.** Only
  granularity (jerk ramps under one scan) and the decided zero-crossing excess are `info`.
- **Baseline** (`tests/baseline/<test>.txt`, in the repo): every check's last accepted
  `passed runs exc_max`, keyed by name and excess unit. Each check is tagged against it: `ok`,
  `KNOWN` (failing, not worse — still fails, per the decision above), `WORSE` (lower pass rate or a
  larger worst excess, info lines included), `FAIL` (failing, not in the baseline), `BETTER`. A test
  exits 0 passed, 1 failed on known defects only, 2 a regression or a new failure; `test_all`'s
  summary tells them apart, so a red suite no longer hides a new break. After an accepted change:
  `OTG_RECORD_BASELINE=1 build/tests/test_all` rewrites every baseline; review the diff before keeping it.
- **Tools, not tests** (none of them fail the suite). `mutate.py` and `matrix.sh` run in **GitHub
  Actions after every push** (`.github/workflows/mutation.yml`, `matrix.yml`, badges in the README;
  each exits 1 when red) — **do not run them locally as part of verifying a change** (user): they
  take ~15 min, `test_all` is the local check.
  `tests/coverage.sh` — gcov over `test_all` (option `OTG_COVERAGE`): 99.4 % of lines, 98.7 % of
  branches taken. Never run: `solveQuadratic`'s "no real root" and the "cannot happen" t1 at line
  ~188 — both defensive, kept. A third, the `to_limit < room` half of `ApplicableJerk`'s room test,
  was dead once targets were clamped into the limits (no limit can come before the target) and is
  gone: the limit is asked only when no target lies ahead; every baseline check unchanged.
  `tests/matrix.sh` — `test_all` under -O0/-O1/-O3/-march=native (and clang when installed) must
  print what -O2 prints, digit for digit. All same; `-march=native` differed (47 lines) until
  `-ffp-contract=off` (see Build).
  `tests/mutate.py` — puts 15 known bugs back into a copy of the core (no release, no pass 0, no
  top try, no target clamp, J_applicable off / uncapped, 0.1666667, 5 bisection steps, no turn in
  the stop test, no jerk walk-back, park ignoring acceleration, in position short of the target,
  velocity command no bound, never parking at velocity, jog not a move to the limit) and checks
  `test_all` flags each as a regression: 15/15 caught (a stale pattern or a mutation that does not
  build now fails it too). Dropped: `>=` in the fallback's first branch,
  which survived — since a jog with limits is a move to the limit both branches pick the same jerk at
  that tie, so it changes nothing.
  `build/tests/bench_scan` — wall-clock cost per scan, 1e6 scans: mean 56–180 ns, 99.9 % under
  0.65 µs; the max (30–130 µs) is the OS, not the core.
  Checked against the pre-fix core: every one of its bugs fails a test.
  Random numbers come from the tests' own generator, so runs are identical on every platform.
- **Velocity rule, every scan** (`TestCheckScan`): the settling velocity `|v + a|a|/(2*jerk)|`, on
  the scan's `State.JerkApplicable`, must not grow while it is above `MaxVelocity`. A full-jerk brake
  holds it exactly constant, so growth is always the core's choice. Ramps under one scan (on
  J_applicable) are `info`. Raw `|v| / MaxVelocity` is `info`: lowering `MaxVelocity` forces it.
- **Jerk rule**: `|jerk| <= State.JerkApplicable`. Raises above the parameter are counted (`info`),
  and so are raises above every jerk parameter the move was given (`TestNewMove` resets that) — the
  core keeps an old jerk, it must never invent one.
- **Software limit expectations (decided, user)**: never further past a limit than the hardest stop
  at the change carries it; an axis outside a limit drives back to it **whatever the command** (a
  target beyond, a jog outwards) and stands at it with `InPosition = 0`; a jog of 0 from outside
  ends back inside and standing; never `InPosition` outside a limit. Tolerance is
  `InPositionWindow`, as for a target; a breach up to `1000 * J * dt^3` is granularity (`info`) —
  measured: those are 12–109 of that unit at 1 ms and all gone at 0.1 ms, the real ones started at
  ~2500.
- **Broken input expectations (decided, user)**: outputs finite, the speed never grows, the axis
  never travels further than its entry brake distance — past it by up to `1000 * J * dt^3` is
  granularity (`info`; a discrete brake, measured 9.6e-5 → 9.7e-7 → 5.4e-9 mm at 1 / 0.1 / 0.01 ms),
  the same band as the software limits. A broken set or command brakes on the previous / current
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
  formula error. This distinction has settled most arguments here.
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

`ctest` is red on purpose: `test_params`, `test_stress`, `test_limits`, `test_vel`, `test_jerk`,
`test_allparams`, `test_scan` fail on the items below (all recorded in the baseline as known).

- **Scan jitter overshoots a little.** With the period varying per scan or stepping 1 → 4 ms, a
  move stops past its target by μm to 0.04 mm (1–10 of 400 moves): the scan plans its own end, not
  that the next one is longer. Rules (jerk, acceleration, velocity) all hold. Not traced.

- **Past the target further than the hardest stop at the change** (found by the new overshoot check
  in `test_params` / `test_stress` and the Fibonacci tests; not traced yet). After a forced
  overshoot the axis ends up a little further than the hardest stop: stress 7/2000 moves (worst
  359 mm, avg 55), params all four redrawn 14/250 (worst 1.47 mm), three random changes 7/250 (worst
  159 mm), `test_jerk` 8/900 (worst 4.6 mm).
- **Velocity growth under a Fibonacci jerk/parameter storm**: `test_jerk` 10/900 moves (worst +1.1 %),
  `test_allparams` 4/900 (worst +203 %). Not traced.
- **Fibonacci, all four with limits and commands**: one move forced 3 m past a limit has not settled
  by the end of its budget (move 55). Not traced.

- **Velocity growth left.** Settling velocity grown above `MaxVelocity`: `test_params` three random
  changes 1 scan (+0.09 %), J_applicable placed exactly on the boundary, where `settle_now ==
  vel_bound` falls to "brake the motion" (fixing that tie measured worse, see J_applicable).
  Everything else is 0 since the fallback learnt to release (was 37 / 681 scans in stress / abuse).
- **One jog ends hunting at the limit** (`test_limits` jog, 1/560: standing at the limit it moves by
  ~1e-4 mm/s and 0.36 mm/s² inside the watched second). Not traced.
- **Overshoot not forced moved a little** with J_applicable and the release (`test_abuse`, info):
  hard/soft 384 → 423 (worst 2.4 → 2.87 mm), 10-scan ramp 76 → 94 (1.99 → 2.63 mm), ordinary 78 → 79;
  `test_moves` short ramps 171 → 177 (worst unchanged 0.188 mm). Not traced.
- **Feed hold riding a software limit turns the velocity past 0** (`test_vel`, 7/1800 moves, all
  with limits; settling velocity up to 30x `InVelocityWindow`, reported as `FALLBACK`). A hold that
  arrives while the axis brakes onto a limit on its hardest stop: the stop no longer fits exactly
  (constant jerk per scan, granularity), the fallback's "brake the motion" branch decides its release
  on the start of the scan and holds `max_dec` one scan too long — the velocity crosses zero by up to
  `max_dec * dt` and comes back. Invisible with `MaxVelocity > 0` (crossing zero breaks no bound).
  The end-of-scan release was measured worse once (see "Software limits"); a release jerk solved
  inside the scan is not tried. Not fixed.
- **Frozen with nothing to brake on.** A broken motion parameter on a fresh state (no
  `LastValidLimits` yet, `MotionLimitsInit` zeroes all four, so a forgotten field does this), or a
  broken state / `deltaTime`, still returns the state as handed in: the position does not advance
  while the velocity may stay non-zero. It is reported (`FROZEN`), not solved; latching and a derived
  jerk stay with the motion layer. A missing jerk derived as `a^2/v` measured 161/1000 moves
  overshooting at 1 ms (worst 0.2 mm), against 524/1000 and 1.6 mm for "reach the acceleration in one
  scan".
- **Velocity window.** Like the position window, `InVelocityWindow` must exceed what one scan of
  full jerk changes (`jerk*dt^2`): with a jerk ramp under one scan the velocity hunts ±0.009 mm/s
  around the command and never enters the default 1e-3 window.
- **Fast regime overshoot, ordered limits too.** With jerk ramps of only a few scans (`a/j` close to
  `dt`) moves overshoot (262/2000 for ramps of 10 ms to 1 s at 1 ms; worst 10.9 mm at 1 ms →
  0.11 mm at 0.1 ms, so it is granularity). The "zero overshoot" headline only holds for the ranges
  the earlier sweeps used. Measured by ramp length (`min(MaxAcc, MaxDec) / Jerk` in scans): under one
  scan 34.6 % of moves overshoot (worst 5.29 mm), from 20 scans on 0 %. So the condition is
  `Jerk <= min(MaxAcceleration, MaxDeceleration) / (20 * deltaTime)`, with `InPositionWindow > J*dt^3`
  and `InVelocityWindow > J*dt^2`; checking these belongs to the motion layer, not the core.
- **The limit test is still two-sided in the jerk search** (outside a limit "closer than it
  already is" fails for a jerk too small). Not solved, worked around: when the bottom fails the top
  is tried before the fallback (see "Software limits"). A feasible set strictly inside the interval
  would still be missed.
- **The scratch `wall.c` target half** (running away from a target, nothing forced) is not in
  `tests/`; the limit half is `test_limits` "turn".
- **No hardware.** Everything is simulation; scan jitter and a drive that cannot follow the jerk
  command are unmodelled.
- **No rotary / modulo axes.** Position is linear; the shortest-path decision and an unwrapped target
  are the caller's job.
- **Non-zero target velocity** is not supported — the core always arrives at rest. This is what would
  let it guarantee a corner velocity instead of leaving blending to the caller.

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
(cd build && ctest)                        # the tests
./build/tests/test_all                     # every test in one run, each report in full, then a summary
gcc -fsyntax-only -std=c99 -Wall -Wextra -Wpedantic -Wconversion -Wshadow src/TrajectoryGenerator.c   # zero warnings
```

Targets: `motioncore`, a static library holding the C core alone (links `m`); `test_brake`,
`test_moves`, `test_params`, `test_stress`, `test_abuse`, `test_limits`, `test_input`, `test_vel`, `test_acc`,
`test_dec`, `test_jerk`, `test_allparams`, `test_optimal`, `test_scan`, `test_scale`, `test_velocity`, and `test_all`,
which runs them all one after the other (each test compiled again as an object library with `main`
renamed to `<test>_main`, so their statics stay apart; exit 0 / 1 known defects / 2 regression; not
a ctest entry, it would run everything twice)
(option `OTG_BUILD_TESTS`, default on); `bench_scan`, the cost measurement. Default build type
`Release`. The core is compiled with `-fno-math-errno` — it drops the errno branch around every
`sqrt` and changes no result — and `-ffp-contract=off`, which keeps `a*b + c` two roundings: GNU C
fuses it into an FMA wherever the CPU has one, and `-march=native` then changed 47 report lines; the
tests get it too. **Never `-ffast-math`**: it reassociates the formulas, and every verification
figure in this file was taken on the exact ones. A controller compiling the `.c` itself needs the
same two flags. `-O3` measured no faster than `-O2` here.

The core is `src/TrajectoryGenerator.h/.c` and depends on nothing but `math.h`. Testing is
discrete: scan-by-scan simulations in `tests/`, run by `ctest`, checked against numbers.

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
  compiles to a call instead of a `minsd`.
- Loop invariants may be hoisted out of the jerk search, but **only where the split does not regroup
  the arithmetic**: the polynomials sum left to right, so `vel_dir + acc_dir*dt` splits off exactly
  while `dt*dt` does not.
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
- **Licence**: the repo is **GPL-3.0**, which is copyleft — anyone distributing a product built on it
  must release that product under GPL-3.0 too. Wording like "free for anyone to build on" reads as
  permissive and is misleading under it. If the intent is genuinely "use it anywhere, commercial
  included", the licence has to change (MIT / Apache-2.0, what Ruckig uses). If it changes, the
  README's framing changes with it.
