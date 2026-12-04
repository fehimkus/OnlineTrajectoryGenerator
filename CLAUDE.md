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
   - position commands: can still stop on the target, counting the way back after a turn (below)
   - `stop_pos` inside the software limits, or at least closer to them than the axis already is
5. **Fallback** when nothing is feasible: relieve the constraint that is actually broken. If the
   settling velocity is already past its bound, pull that down; otherwise brake the motion the axis
   has. Getting this backwards diverges instead of recovering. For an axis running away it applies
   `+Jerk` whatever failed, which is only right for a software limit (see Open).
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

The loop runs `BISECTION_STEPS + 1` passes: **pass 0 tests the bottom of the interval itself**. When
only the hardest stop still holds, the feasible set is that single point; a bisection on midpoints
never reaches it, every midpoint fails and the fallback takes over exactly where it must not. Cost:
0.085 → 0.10 µs per scan (200k scans, `-O2`).

### Direction frame

The scan is solved in one direction and the sign is put back on the way out. A position command picks
the frame from the position error, a velocity command from the **velocity** error, and passes "no
target" so only the software limits bound the travel — in velocity mode they are the only thing that
ever stops the axis. Which acceleration limit applies follows the **speed**, not the sign of the
acceleration: `max_acc` while the speed grows, `max_dec` while it shrinks, in both directions.
This is the PLCopen meaning of the parameters and it is decided (user), not an accident.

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
makes it work. **The software-limit test does not have this yet**: it still uses the signed brake
distance without the way back (see Open).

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
a turn itself (see "Stopping on the target"); the software-limit test does not yet.

## How to verify a change

Claims here are measured, never estimated. Several plausible-sounding fixes were adopted and then
backed out because measurement contradicted them — assume the same will happen again.

- **Run `ctest` first** (`tests/`, plain C, ~16 s). `test_brake`: brake distance against the
  reference. `test_moves`: the review cases, independent-parameter sweeps, mirror, velocity
  commands, unusable input. `test_params`: motion parameters changed mid-move. `test_stress`: 2000
  moves with 1–10 random triggers each (a trigger scales motion parameters x0.2..x5 and/or hands in a
  new command), 1 ms. `test_abuse`: a **deterministic** matrix, no random numbers — 5 base axes x 24
  parameter patterns (each parameter x0.1/0.5/2/10, all four, mixed) x 6 moments picked from the state
  (standing, speeding up, cruising, braking, near the target, just parked) x bursts 1 scan / 10 ms /
  100 ms apart x 5 command kinds; 3 rounds per script (burst and settle; new command and burst;
  another burst without waiting, then settle), 8640 rounds, ~9.4e7 scans, ~8 s. Both expect 0 jerk,
  acceleration and NaN violations and 0 swinging; a round counts as a forced overshoot when the
  hardest stop at the last change already passes the target. Known defects are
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
- **Running away from a target or a limit** (scratch `wall.c`, **not in `tests/` yet — it should
  be**): 2000 start states already running away and braking, with the hardest stop placed short of
  the wall so nothing is forced; the wall is a target, a software limit jogged into, or a target
  behind a limit. It is what caught the acceleration-rule regression `ctest` missed (see Open).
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
values outside zero crossings; slow axes 0/400 overshoot; velocity commands land exactly (600/600);
mirror 0; nothing swings in `test_stress` (0/2000) or `test_abuse` (0/8640). Overshoot remains where
the jerk ramp is only a few scans long — granularity, see Open — and around software limits.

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
- **The negative software limit is still a two-sided test in the jerk search.** The acceleration
  bounds were taken out of the loop (see "Why end-of-scan"); this one cannot be solved for the jerk
  in closed form, so a too-small jerk can still fail it and push the search the wrong way.
- **Software limits — the turn is not in the limit test.** The target test learnt the way back
  after a turn (see "Stopping on the target"); the limit test still asks only where the signed brake
  distance ends. Scratch `wall.c`, 2000 axes running away from the wall, nothing forced: jog into a
  limit 620 swinging, target behind a limit 621 (target alone: 0). The branch `three-point-stop-test`
  (a `RestDisplacement` function, signed rest position with `v = 0` and `a = 0`, tested at three
  points) had 75, 72 of them with jerk ramps under 5 scans. **Left for last (user).** Measured before
  the target fix and not re-measured with the same setup: jerk lowered mid-move gave an endless limit
  cycle (86/1000 never settle at 1 ms); the stress and abuse tests, which lower the jerk mid-move,
  now show 0 swinging.
- **The fallback for an axis running away applies `+Jerk` whatever failed.** Right for a software
  limit behind the axis (hardest brake), wrong for the target or the acceleration rule (it raises the
  acceleration at the turn, the very thing they ask to lower). On its own it is rare; with the
  acceleration rule below it becomes common, because that rule can be impossible to meet. Proposed,
  measured on a scratch copy, not applied: remember which test failed on pass 0 and apply `+Jerk`
  only if it was the software limit, `-Jerk` otherwise. Numbers in the next item.
- **`MaxAcceleration` exceeded at every reversal — a real parameter violation, and avoidable.** A
  deceleration that was legally up to `max_dec` while slowing becomes an *acceleration* the moment
  the velocity crosses zero, and is over `max_acc` until it is walked back at the jerk limit. Both
  modes, any reversal (a target behind the axis, a forced overshoot coming back). Stress test: in
  2753 of 10000 moves, bounded by the `max_dec / max_acc` ratio (worst 1229x where the ratio was 2842).
  It was filed as unavoidable; it is not — the crossing can be planned. Fix: while the axis still
  runs away from where it is going (`vel_end < 0` in the frame), add to the search
  `acc_end <= max_acc || acc_end^2 - 2*jerk*|v_end| <= max_acc^2` — enough speed left to bring the
  deceleration down to `max_acc` before zero. It fails only for a too-large jerk, so it fits the
  one-sided search. The per-scan checks in `tests/` skip zero-crossing scans, so they do not see this.
  **Applied, then taken back out** (it was an `ok = ok && ...` line after the settle test in the
  search; not in the core now, for the regression below). Stress, 2000 moves,
  1 ms: zero crossings over 1.001x `max_acc` 801 → 56, over 2x 510 → 28, over 5x 252 → 13 (8 of them
  right after a parameter change; the other 5 not traced); scans speeding up above `max_acc`
  104289 → 13718, worst 749x → 231x; moves +0.4–0.6 % longer; all tests pass. **But it regressed a
  case `ctest` does not cover**: an axis running away from its target already braking past `max_acc`
  (scratch `wall.c`, "target at D") went from 0.039 mm to 568 mm past the target. The rule cannot be
  met there, the search finds nothing, and the fallback's `+Jerk` for a running-away axis brakes
  *harder*. Proposed fix (measured, not applied): in that fallback branch use `+Jerk` only when the
  bottom pass failed on a software limit, `-Jerk` otherwise — 568 → 0.039 mm, stress reversals over
  5x 13 → 7, over 2x 28 → 21, all tests unchanged, jog into a limit 375 → 374 swinging (worst past
  the limit 590 → 311 mm). Always `-Jerk` breaks the limit case (265 m).
  **Decided (user): the parameters mean what PLCopen means — by speed, not by the sign of the
  acceleration** (Ruckig style; that suits force-asymmetric axes like a hydraulic cylinder, which are
  out of scope). So this is a violation; it only bites when `max_dec > max_acc`. The rule goes in
  **together with the fallback fix** above, never alone.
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
`test_moves`, `test_params`, `test_stress`, `test_abuse` (option `OTG_BUILD_TESTS`, default on); `onlinetest`, the Qt rig (option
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
