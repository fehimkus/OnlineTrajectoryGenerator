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
`Done` / `Busy` / `Active` / `CommandAborted` / `Error`, buffer modes, blending, `MC_Stop` priority.
Blending needs nothing extra from the core: handing in a fresh command on any scan is what it is built
for. A feed override is just a scaled `MaxVelocity` handed in.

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
typedef struct { double Position, Velocity, Acceleration; } MotionState;
typedef struct { double MaxVelocity, MaxAcceleration, MaxDeceleration, Jerk,
                        NegativeLimit, PositiveLimit, InPositionWindow, InVelocityWindow; } MotionLimits;
typedef enum   { MOTION_COMMAND_POSITION, MOTION_COMMAND_VELOCITY } MotionCommandKind;
typedef struct { MotionCommandKind Type; double Target; } MotionCommand;     // mm, or mm/s
typedef struct { MotionState State; double Jerk, BrakeDistance; int InPosition, InVelocity; } TrajectoryStep;

void   MotionLimitsInit(MotionLimits *limits);      // C structs carry no defaults; restores the two windows
double BrakeDistance(double cur_vel, double cur_acc, double max_dec, double jerk);
TrajectoryStep GenerateTrajectory(const MotionState *, const MotionLimits *,
                                  const MotionCommand *, double deltaTime);
```

**The core is C99**, `math.h` and nothing else, so it drops into a controller as it is; the header is
`extern "C"` guarded for the C++ rig. The arguments are `__restrict` pointers. A C++ caller has to
value initialise the structs (`MotionState s{};`) — the defaults the C++ version carried are gone,
`MotionLimitsInit` is what puts the two windows back.

The command kind is a named enum rather than a bare `double` so the **unit of `Target` is written at
the call site**. Both kinds run through one function split by a single `if`; everything after the
split is shared.

`MotionLimits` holds whatever constraints are in force for this scan. A motion block folds the
*command's* dynamics and the *axis's* limits into these fields — the core does not care which is
which. (A rename to `MotionConstraints` was proposed for that reason and is still undecided.)

## How a scan works

1. **Check the limits** (`LimitsUsable`): velocity, acceleration, deceleration and jerk each finite
   and above zero, otherwise nothing moves. They are used **exactly as handed in** — never reordered,
   raised or written back. Comparing them with each other is a unit error (mm/s against mm/s²); an
   earlier `OrderLimits` did that and silently raised the acceleration of any axis whose ramp lasted
   over a second (5x, jerk 33x measured). Nothing degenerates with unordered limits.
2. **Brake distance** of the state the scan was entered with, handed out before anything moves.
3. **Park check.** In position (or at velocity) → zero the motion and return. Without a window the
   axis can never settle: the envelope's slope runs away at the target, so a finite scan only ever
   hunts around it. A park branch returns early, so **anything it skips is not checked at all** — it
   must not bypass the software limits.
4. **Search the jerk.** A bisection over `[-Jerk, +Jerk]` for the largest value whose **end-of-scan**
   state still satisfies every constraint:
   - `-acc_limit_down <= a' <= acc_limit_up`
   - `v' + a'|a'| / (2*jerk) <= vel_bound` — where the velocity settles once that acceleration is nulled
   - position commands: `BrakeDistance(v', a') <= d'` — can still stop on the target
   - `stop_pos` inside the software limits, or at least closer to them than the axis already is
5. **Fallback** when nothing is feasible: relieve the constraint that is actually broken. If the
   settling velocity is already past its bound, pull that down; otherwise brake the motion the axis
   has. Getting this backwards diverges instead of recovering.
6. **Clamp and integrate.** Clamp the acceleration to the limits *and* to `+/- jerk*deltaTime` of
   where it was, so a state handed in past a limit is walked back rather than jumped. Then integrate
   `x/v/a` with the full polynomials using the jerk actually applied.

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

### Direction frame

The scan is solved in one direction and the sign is put back on the way out. A position command picks
the frame from the position error, a velocity command from the **velocity** error, and passes "no
target" so only the software limits bound the travel — in velocity mode they are the only thing that
ever stops the axis. Which acceleration limit applies follows the **speed**, not the sign of the
acceleration: `max_acc` while the speed grows, `max_dec` while it shrinks, in both directions.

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

**But it carries no direction**, and that is the one known defect (below).

## How to verify a change

Claims here are measured, never estimated. Several plausible-sounding fixes were adopted and then
backed out because measurement contradicted them — assume the same will happen again.

- **Run `ctest` first** (`tests/`, plain C, ~5 s). `test_brake`: brake distance against the
  reference. `test_moves`: the review cases, independent-parameter sweeps, mirror, velocity
  commands, unusable input. `test_params`: motion parameters changed mid-move. Known defects are
  printed as `info`, not failed. Checked against the pre-fix core: every one of its bugs fails a test.
  Random numbers come from the tests' own generator, so runs are identical on every platform.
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
- **Stress** (not in `tests/` yet, ~20 s): 10000 moves, 30 % velocity mode, each with 1–10 triggers at
  random moments; a trigger scales one or several motion parameters by x0.2..x5 and/or hands in a new
  command. Last run, 1 ms, 55k triggers, 3.2e8 scans: jerk and acceleration (outside zero crossings)
  0 violations, no NaN; 9855 settled, 131 swing around the target (1.3 %, same at 0.1 ms, so a formula
  error), 14 still returning from a forced overshoot; velocity up to +0.14 % over `MaxVelocity` at 1 ms,
  +0.0002 % at 0.1 ms (granularity).
- **Mid-move parameter changes**: lower / raise each motion parameter during a move, all four at once,
  several times per move, and move the software limit ahead of a running axis. Per scan, against the
  parameters in force on that scan: jerk never over, acceleration never over unless it is coming
  back at full jerk. For overshoot, separate what physics forces (brake distance on the new
  parameters longer than the distance left at the change) from what it does not. Last run: jerk and
  acceleration 0 violations in ~2e8 scans (HEAD before the fixes: millions).
- **Exclude what physics forbids**: a start state whose own acceleration already carries the velocity
  past `MaxVelocity` cannot be honoured — nulling it costs `a0^2/(2*jerk)` and nothing prevents that.
  Filter those out or the numbers are meaningless.

Current headline, limits randomised independently: acceleration and jerk never exceed the caller's
values (jerk within 3e-12); slow regime (ramps 1–10 s) 0/1000 overshoot at 1 ms and 0.1 ms;
velocity commands land exactly (1000/1000); mirror 0. Overshoot remains where the jerk ramp is only
a few scans long — granularity, see Open. The README table predates this and still quotes the
ordered-limit sweeps.

## Open

- **Unusable motion parameters.** A motion parameter at 0 / negative / NaN / inf makes the core
  return the state it was handed: nothing moves and nothing says why (`MotionLimitsInit` zeroes all
  four, so a forgotten field does this). Hazard: the position does not advance while the velocity
  stays non-zero, so a caller that feeds that position to a drive commands an instant stop. What to
  do about a bad value (keep the last valid ones, brake on them with a velocity-0 command, latch the
  stop until a new command trigger re-checks, derive a missing jerk as `a^2/v`) is decided and
  belongs to the motion layer, which lives in another repo — not here. A missing jerk derived as
  `a^2/v` measured 161/1000 moves overshooting at 1 ms (worst 0.2 mm), against 524/1000 and 1.6 mm
  for "reach the acceleration in one scan".
- **The end of an ordinary move, about 1 in 2000 at 1 ms.** The last scans can reach an over-braking
  state (velocity small, deceleration large) that the brake distance judges unable to stop, though
  holding `+Jerk` would park it; the fallback then brakes *harder*, reverses the axis and it rings
  (worst 10–15 mm). Same root as the signed stop displacement. Measured identical before and after
  the bounded search.
- **Velocity window.** Like the position window, `InVelocityWindow` must exceed what one scan of
  full jerk changes (`jerk*dt^2`): with a jerk ramp under one scan the velocity hunts ±0.009 mm/s
  around the command and never enters the default 1e-3 window.
- **Fast regime overshoot, ordered limits too.** With jerk ramps of only a few scans (`a/j` close to
  `dt`) moves overshoot (262/2000 for ramps of 10 ms to 1 s at 1 ms; worst 10.9 mm at 1 ms →
  0.11 mm at 0.1 ms, so it is granularity). The "zero overshoot" headline only holds for the ranges
  the earlier sweeps used. Separately, `InPositionWindow` must exceed about `j*dt^3`, or the axis
  hunts around the target and never parks; with the hunting, the signed stop displacement defect
  then turns it into growing ringing.
- **The negative software limit is still a two-sided test in the jerk search.** The acceleration
  bounds were taken out of the loop (see "Why end-of-scan"); this one cannot be solved for the jerk
  in closed form, so a too-small jerk can still fail it and push the search the wrong way.
- **The signed stop displacement — the one real defect.** `BrakeDistance` answers "how far do I
  travel, in the direction I am going, before the velocity reaches zero". The feasibility test needs
  "where do I come to rest, signed, on the target's axis, with **both** `v = 0` and `a = 0`". The two
  differ when the axis runs *away* from the target (the brake distance then measures the wrong
  direction, so the test passes right up to the turnaround) and in the over-braking case (the velocity
  reaches zero with an acceleration still on it, which picks the axis up again). It costs ringing on
  ~1 % of random start states and the residual software-limit breach. One quantity fixes both; it is
  the next piece of work. **It can be an endless limit cycle, not just ringing.** With a low jerk
  (`Jerk/MaxAcceleration` around 1/s) and an overshoot forced by a mid-move parameter change, every
  turnaround leaves an acceleration toward the target (here 33.6 against `MaxAcceleration` 23.7, the
  zero-crossing excursion below) that the jerk cannot take back in time, so the axis overshoots by the
  same amount again — measured 30.1 mm amplitude, constant over 500 s. Jerk lowered mid-move: 86/1000
  moves never settle at 1 ms, 47/300 at 0.1 ms, so not granularity. The old limit ordering hid this
  regime by raising the jerk. Software limit moved ahead of a running axis: 209/1000 breaches not
  forced by physics (worst 140 mm at 1 ms, 4.3 mm at 0.1 ms; HEAD before the fixes: 317/1000).
  Mechanism, traced: the turnaround is reached with a large acceleration toward the target (31 against
  a 25 jerk), from which stopping takes 42 mm while 30 remain — the return is lost on its first scan.
  The mistake is made on the way *out*: nothing asks whether the return can still stop. Proposed, in
  order, all unmeasured: (1) while moving away, add `|v_end| >= (a_end^2 - a_turn^2) / (2*jerk)` so the
  turnaround is reached with at most `a_turn` (0 = full stop, always recoverable; `max_acc` = also
  fixes the reversal excess); (2) the signed rest position (v = 0 *and* a = 0) in place of the brake
  distance, for the over-braking case near the target and the software limit; (3) a fallback that
  picks the jerk bringing that rest position closest to where it should be, not a blind `-Jerk`.
- **`MaxAcceleration` exceeded at every reversal — a real parameter violation, and avoidable.** A
  deceleration that was legally up to `max_dec` while slowing becomes an *acceleration* the moment
  the velocity crosses zero, and is over `max_acc` until it is walked back at the jerk limit. Both
  modes, any reversal (a target behind the axis, a forced overshoot coming back). Stress test: in
  2753 of 10000 moves, bounded by the `max_dec / max_acc` ratio (worst 1229x where the ratio was 2842).
  It was filed as unavoidable; it is not — the crossing can be planned. Untested proposal: while the
  axis still runs away from where it is going (`vel_dir < 0` in the frame), add to the search
  `acc_end <= max_acc || |v_end| >= (acc_end^2 - max_acc^2) / (2*jerk)` — enough speed left to bring
  the deceleration down to `max_acc` before zero. It fails only for a too-large jerk, so it fits the
  one-sided search. The per-scan checks in `tests/` skip zero-crossing scans, so they do not see this.
  Whether it is a violation at all depends on what the parameters mean: by speed (PLCopen style,
  what this core implements) it is; by the sign of the acceleration (Ruckig style, a force limit)
  nothing changes at the crossing. **Decided (user): left as it is for now.**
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
cmake -B build -S .                        # macOS: add -DCMAKE_PREFIX_PATH=/opt/homebrew/opt/qt
cmake --build build -j
(cd build && ctest)                        # the core tests, no Qt
./build/onlinetest                         # the test rig
cmake -B build-core -S . -DOTG_BUILD_RIG=OFF                            # core + tests, no Qt at all
gcc -fsyntax-only -std=c99 -Wall -Wextra -Wpedantic -Wconversion -Wshadow src/TrajectoryGenerator.c   # zero warnings
```

Targets: `motioncore`, a static library holding the C core alone (links `m`); `test_brake`,
`test_moves`, `test_params` (option `OTG_BUILD_TESTS`, default on); `onlinetest`, the Qt rig (option
`OTG_BUILD_RIG`, default on — Qt is only looked for when it is on). Default build type `Release`. The core is compiled with
`-fno-math-errno` — it drops the errno branch around every `sqrt` and changes no result. **Never
`-ffast-math`**: it reassociates the formulas, and every verification figure in this file was taken
on the exact ones. `-O3` measured no faster than `-O2` here.

The core is `src/TrajectoryGenerator.h/.c` and depends on nothing but `math.h`. Qt6
(Widgets + Charts) is only for the rig, `src/OnlineWindow.cpp/.h` + `src/online_main.cpp`: a handwheel
slider sampled *inside* the scan loop, four charts against their limits, an adjustable scan period, and
a random button that randomises the target and all four dynamic limits at once.

`docs/rig.png` (and a recording that is not in the repo) were captured **without touching the user's screen**, by running the
binary under `QT_QPA_PLATFORM=offscreen` with a temporary flag in `online_main.cpp` that clicks the
random button, drives the slider along a sine, calls `QWidget::grab()` per frame and quits; the frames
were encoded with a throwaway Swift program using `AVAssetWriter` (no ffmpeg, imageio or Pillow on this
machine, and Qt cannot write GIF). Capture runs slower than the timer asks, so encode at the measured
frame rate or the video plays fast. **Never use `screencapture` on the user's desktop.**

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
