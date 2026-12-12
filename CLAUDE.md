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

**The core is C99** and links no library, not even libm, so it drops into a controller as it is; the header is
`extern "C"` guarded for C++ callers. The arguments are `__restrict` pointers. A C++ caller has to
value initialise the structs (`MotionState s{};`) — the defaults the C++ version carried are gone,
`MotionLimitsInit` is what puts the two windows back.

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
out of line in the motion file instead measured the same or worse. Ways back to the old cost (LTO,
including `TrajectoryMath.c` into the motion file) not measured.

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

## Priorities, and where a parameter gives way

**The order (decided, user).** The goal is that no parameter handed in is ever exceeded. Where
physics or the discrete scan makes that impossible, the lower priority gives way, never the higher:
- **Both modes: the software limits are never left.** They are kept by **clamping the command**
  (a target past a limit is the limit, a jog is a move to the limit it runs at), **not by a
  separate equation**. The search still carries its own two-sided limit test ("closer than it
  already is", step 4): it is to be removed (decided, user, not done yet) and its one job no clamp
  covers yet — an axis running away from its target towards a limit behind it — moved to a clamp.
- **Position mode:** position (target) > velocity > accelerations > jerk.
- **Velocity mode:** velocity > accelerations > jerk.

**Where a parameter is not applied or is changed**, each with its strategy (decided unless said):

| what gives way | when | strategy |
|---|---|---|
| `Jerk` (raised) | a lowered jerk would let velocity, target or limit go | J_applicable keeps the jerk the last scan was solved with; never a jerk the move did not have (the cap) |
| `MaxAcceleration` | the velocity crosses zero with a deceleration up to `MaxDeceleration` on | tolerated, walked back to `MaxAcceleration` at the jerk limit (the one place the order runs jerk before acceleration: no acceleration step; user, kept again) |
| `MaxAcceleration` / `MaxDeceleration` | lowered under the acceleration on, or a state handed in above it | walked back at the jerk limit, not jumped (same exception, user) |
| `MaxVelocity` | lowered under the velocity, or a state handed in faster | braked down at `MaxDeceleration` and the jerk; the settling velocity never grows |
| target | the hardest stop at the change (on J_applicable) cannot stop short | forced overshoot, then back; `FORCED_OVERSHOOT` |
| software limit | the hardest stop cannot stop short, or the axis is handed in outside | only as far as that stop; drives back whatever the command; never `InPosition` outside |
| target / velocity command | a target past a limit, a velocity above `MaxVelocity` | clamped: `TARGET_CLAMPED` (`InPosition` 0), `VELOCITY_CLAMPED` |
| `MaxVelocity` = 0 | feed hold | run as a velocity command 0, no error |
| the whole set | broken input | stop on the last valid set / previous JerkApplicable, frozen with none (see "Broken input") |
| velocity, acceleration (a step) | the park: in position or at velocity | **open, explained to the user, change pending**: the in-position park zeroes `v` up to `(w^2 J)^(1/3)` (`w` = `InPositionWindow`), a jerk-legal step only while `w <= J dt^3`; the at-velocity park steps `v` by up to `InVelocityWindow` (`a` is already `<= J dt`) |
| `MaxVelocity` after a turn | a stop on a limit / target turns the axis with acceleration left | the acceleration `A` left at the turn (`A^2 = a^2 - 2Jv`) is the root of both the swing (its distance, `BrakeDistance(0, A)`) and this (its velocity, `a^2/(2J) - v` backwards). Forced by position: accepted (position > velocity), the cap stays. **The search cannot cause it**: it takes the largest feasible jerk, the lightest brake, and the reverse velocity only grows with a harder one — so a reverse floor (applied, see "Why end-of-scan") only ever binds where position forces the brake and yields there; measured a no-op. Where it does come from: the fallback's release decided on the start of the scan (`test_allparams` 2:2:45, outside a limit running outwards), and J_applicable's velocity need in velocity mode (Open, first item) |
| anything | jerk ramps under ~20 scans (`TestRampScans`) | granularity: one jerk per scan; the envelope is the motion layer's to check |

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
feasible set is one interval and the search finds its upper end. **Running towards the target, no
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
  target and nothing passes the limit. Software limits without a target (velocity commands) are left
  out: a turn there runs inwards. The velocity command is not a constraint here: no limit worth a harder jerk.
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
  drives back in and stands inside — where inside is not asked (it overruns the limit inwards by its
  brake distance: the core does not remember it was outside).
- **The fallback releases its brake** (above). Held to v = 0 the brake threw the axis back the
  other way and an axis that could not stop on a target next to a limit swung across the limit for
  ever. It also took the velocity growth in stress / abuse to 0.
- **A jog standing at the limit it runs at parks like a position command** (`jog_to_limit`, any
  jog speed but 0): the same window test, `v` and `a` zeroed, neither `InPosition` nor `InVelocity`.
  Without it neither park was asked — the at-velocity one needs `v` on the jog speed, the
  in-position one a position command — and every scan searched a goal ~0 away: the jerk flipped sign
  every scan in every jog standing at a limit (~960/2000 `test_limits` end states, |a| up to 0.85x
  `min(MaxAcc, MaxDec)`; 623/1000 random axes over 1 %). After: 0 and 0. Position, |v| and `InPosition`
  never showed it (it stays inside both windows); `test_limits` "still" does: every end that stands
  must end parked, jerk and acceleration exactly 0, at most 4 jerk sign changes in the watched second
  (the core before: 960 runs, ~700 changes each). A jog of 0 is left out: from outside it keeps its own
  way back in. The at-velocity park, for comparison, is mostly the flag and the exact landing: switched
  off, a 100-scan ramp still lands to 1e-13; 10 / 1 / 0.3-scan ramps hunt with |a| 0.05–0.85 % of A.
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
makes it work. The software-limit test itself still uses the signed brake distance without the way
back; limits get the turn by being the target (a clamped target, a jog as a move to the limit — see
"Software limits").

## Speed, bit for bit

Every speed change keeps every output bit: checked by a checksum over all outputs of ~1.6 M scans
(plain moves, a parameter storm with limits, a jog, a retarget storm) on x86 and on a soft-double
Cortex-M4 under `qemu-arm` (an ESP32-like FPU: single precision only), and by `quick_test` digit for
digit. Only identical expressions are moved, never regrouped (Code style). What is done:
- **`BrakeConstants`**: what a brake on a `(max_dec, jerk)` pair needs that does not depend on the
  state - `max_dec^2/J`, `0.5 max_dec^2/J`, `max_dec/J`, the build and release terms of the
  trapezoid, `2J`, `J/2`, `J/6` - worked out once per pair (`MakeBrakeConstants`). A scan makes one
  set on J_applicable; the search, the park and the entry brake distance all use it (`BrakeOn`).
  **One tree, two ways**: `BrakeBody` writes each term as `BRAKE_TERM(b, field, expression)`, the
  set's field or, with `b` null, the expression the branch always wrote, inlined into `BrakeOn` (a set)
  and `CalcBrakeDistance` (no set: one brake, or `StopFits`, whose jerk changes every call). A full set
  per `StopFits` call cost 3 divisions where the branch taken needs fewer: the worst scans of the
  parameter storm +6 % (x86 p99).
- **`JerkHolds`** inlined into the search (`HOT_INLINE`, `always_inline` on GNU C; `BrakeOn` forced in
  too measured slower) and lazy: position, the target test, the turn are worked out only once the tests
  before them passed; a jerk that ends past the target fails before any brake distance.
- **`StopFits` out of line** (`OUT_OF_LINE`, `noinline` on GNU C): GCC inlined part of it into the
  scan and every scan paid ~5 ns, plain moves included, where it never runs.
- **The reverse floor** is not solved where the bottom of the interval ends speeding up:
  `acc + j*dt` never falls as `j` grows, rounding included, so no braking root lies above it.
- **`SoftSqrt`** and **`SoftDiv`** (see "No library").

**Cycle time is the worst scan, not the mean** - measure the distribution per call. x86: every call
timed with the TSC, pinned (`taskset`: this CPU has P and E cores, unpinned runs spread 10-20 %),
median of 5 interleaved runs. Soft double: instructions per call counted under `qemu-arm -cpu
cortex-m4` with a plugin (qemu's wall clock says nothing about cost; counting `__aeabi_*` calls missed
the square root). Neither tool is in the repo. Before this work -> now:

| scenario | x86 ns mean | x86 ns p99 | M4 instructions mean | M4 instructions max |
|---|---|---|---|---|
| plain moves | 147 -> 129 | 222 -> 210 | 96 699 -> 51 492 | 194 132 -> 89 390 |
| parameter storm + limits | 182 -> 162 | 415 -> 398 | 113 658 -> 61 963 | 317 894 -> 163 553 |
| jog between limits | 72 -> 64 | 253 -> 230 | 32 429 -> 17 904 | 204 753 -> 99 334 |
| retarget storm | 193 -> 169 | 253 -> 231 | 138 108 -> 75 837 | 219 417 -> 114 055 |

`SoftDiv` alone took the M4 30-31 % off the mean and 32-36 % off the worst scans, no scan costlier
(800 000 compared one by one); x86 is untouched (the same machine code).

**The weight is the soft double, not the algorithm.** The same scenarios on a Cortex-M7 with a double
FPU (`-mfpu=fpv5-d16`, `qemu-arm -cpu cortex-m7`): 1 255–3 117 instructions mean, 3 618–5 940 max,
of them 23–94 / up to 263 `vdiv.f64` + `vsqrt.f64` (counted by opcode: this qemu has no ARM
disassembler) - 22-28x fewer than the M4 (33-45x before `SoftDiv`). A scan's work is bounded and
fixed: ~17 search passes, each a brake distance. The M7 runs the x86 bits over 6000 jog scans, and the M4 too once handed the same
input bits: the scenarios' own checksum differs between x86 and the M4 because newlib's soft-double
`exp` / `log` in the bench draws a parameter 2 ulp apart, not because of the core.

**Where the soft double goes** (M4, instructions per function, plugin by address range), share of
the worst 1 % of scans: `dmul` 27-30 % (~45 instructions a call), `dadd` 20-23 % (~62), compares
18-21 % (~16, but 1000-1600 of them a worst scan), `SoftDiv` 15-18 % (~141, 106-214 a worst scan),
`SoftSqrt` 4-5 % (~83), the core's own code ~9 %. Before `SoftDiv`, libgcc's division alone was
40-47 %. The parameter storm's worst 1 % are all 17 `StopFits` calls (J_applicable's bisection).
Nearly every run-time division in the brake tree is by `jerk` or `max_dec`: a reciprocal per scan
multiplied in would take most of what is left of them, on every CPU, but it changes bits (not taken
without the user). ESP32's soft double (Xtensa libgcc) is not measured: no Xtensa toolchain here.
**By the core function that asked** (M4, split core, the soft double charged to its caller):
the brake distance is 37-49 % of the mean scan and 52-65 % of the worst 1 % (69 % of the storm's
worst scan, most of it `StopFits`); the search's own work per trial (the end-of-scan state, the
tests, the floors) 35-43 % mean, 15-41 % worst; everything else in `GenerateTrajectory` 10-26 %
mean, 5-9 % worst. Both large parts scale with the trials, not with one formula. The search's own
part is trying a jerk, not choosing it (the next one is one add and one multiply): soft multiplies
26-33 %, adds 27-33 %, compares 20-24 %, the settle test's division by `two_jerk` 7-11 %, its own
instructions ~10 %.

Rejected, measured: a branch-free bisection update (slower with `JerkHolds` inlined), `-O3` (no
gain), function alignment (no effect). Further gains would change bits (a reciprocal multiplied
instead of a division, `dt*dt` hoisted) and are not taken without the user.

**Fewer jerks tried (researched, not in the core; the user's call).** Where the trials go, the four
bench scenarios: the answer is the top of the interval in 18-89 % of searches (every midpoint holds,
each pays a full brake, a turn two), the bottom alone 3-49 %, nothing in 44 % of the parameter storm's
scans - and there pass 0 fails and the loop asks **that same bottom 15 more times**. Three exact
shortcuts, the same answer as bisection wherever the test is monotone in the jerk: stop when pass 0
fails; ask the top right after the bottom (holds: every midpoint would); in `ApplicableJerk` ask
bisection's last midpoint below the cap first (fails: the cap is the answer - the jerk is kept, scan
after scan). Together: all four scenarios bit for bit, `quick_test` the same in every check, and so
is `full_test` (seed `0x7a3c19e5d2b04f61`: 6 info lines move, parks +1..+237 in 10^8, scans -4 / -10,
the short-ramp regimes and single parks); in quick one info line moves (2 parks of 1.36 M), from 11 scans in the whole suite where the test is not monotone
(0.3-0.9 um from the target on a ~2-scan ramp: a jerk just below the top turns the velocity inside the
scan, the top does not). M4 instructions, current -> shortcuts: mean -19 / -63 / -46 / -74 % (plain,
storm, jog, retarget), p99 -26 / -40 / -72 / -48 %, max -17 / -8 / -53 / -12 %. Worst case in trials:
search 35 -> 20, `ApplicableJerk` 17 -> 18; the storm's worst scans are `ApplicableJerk`'s bisection
with a moved root, untouched.
**A smarter root finder cannot lower the worst case**: bisection is minmax optimal, ITP (interpolate,
truncate, project) matches it plus `n0` (with `n0 = 0` it is bisection, bit for bit). Measured with
`n0 = 1` on a margin version of each test: 3-5 trials typical, worst 19 per search; M4 mean below the
shortcuts in plain (31 k), max above the current core (104 k). Three traps found: (1) ITP lands on the
boundary exactly and removes the slack bisection's grid leaves - a release ramp riding the settling
bound then falls to the fallback's tie by rounding ~900 scans later and passes the velocity command
(`test_velocity` 1:0:135, 9 x the window); returning bisection's grid answer (one more trial when a
grid point lies in the bracket) cures it and keeps `test_scale` units; (2) the stop test's turn
condition jumps at its root (the way back from 0 to the brake's slack), so interpolation stalls -
`2 J v - a^2` as its margin is continuous; (3) huge brackets (cap 10^4 x the parameter) and curved
margins keep the worst at the bound, Illinois and 1/J interpolation measured no help there.
Fewer steps (the only way to lower the guaranteed worst case) change results: 12 steps one must-pass
velocity failure in `quick_test` (5.5e-6 x), max -6..-17 % below the shortcuts; 10 steps 23 checks worse.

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
  command, scan period, software limit and state; feed hold (`MaxVelocity` 0 mid-move: no error,
  rules, within its brake distance, standing exactly); a broken field of the limit set mid-move at
  three moments (reported with the right `ErrorId`, stopped on the previous set, that set carried on
  unchanged); no valid set known (frozen, or braked on the motion parameters when only a limit is
  broken); one constructed case per warning bit; plain moves report nothing unless they overshoot; a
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
  than the hardest stop at the change. `test_fuzz`: axes over nine decades (MaxVelocity 1e-3..1e6),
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
  `LastValidLimits` and `LastValidJerkApplicable` (bit for bit); a frozen scan hands the state back
  as it came, a 0 s scan moves nothing and hands out the brake distance on the parameter;
  `JerkApplicable` between the parameter and the jerk the scan came in with (never a jerk it did not
  have — per scan, not only per move); `BrakeDistance` exactly `BrakeDistance(v0, a0, D,
  JerkApplicable)`; `Warnings` (FALLBACK aside) exactly as defined; whether the scan parks — in
  position, at velocity, at a jog's limit — predicted from the documented park conditions, and the
  state the park leaves (`InPosition` / `InVelocity` agree); on every other scan the state follows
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
  1 known defects only, 2 a regression or new failure, | 4 an emergency). A move that ran a jerk ramp
  under 20 scans (outside the envelope) and a limit breach within the granularity band
  (1000 * J * dt^3) are counted apart (`info`), not emergencies. **The jerk ramp is one definition
  for every test** (`TestRampScans` in `test_util.h`): the largest acceleration the axis can reach —
  `min(MaxAcceleration, MaxDeceleration)`, or `sqrt(MaxVelocity * J)` where the velocity is reached
  first (triangular) — over the jerk the core runs on, `max(Jerk, JerkApplicable)`, in scans. Judged
  on the parameter alone it missed two ways (replayed, see "Scan scaling"): a JerkApplicable kept
  after `MaxDeceleration` dropped made a brake ramp of 0.14 ms that the parameter put at 20+ scans,
  and an axis whose velocity ramp was 1.4 scans counted as inside on a 38-scan acceleration ramp.
  `test_params`, `test_stress`, `test_retarget`, `test_input`, the Fibonacci tests (`ShortRamp`),
  `test_fuzz` (its inside / outside draw and its single scans), the watch and the velocity rule's
  "under one scan" all use it; `test_abuse` counts a swing outside the envelope as granularity. Every part reports
  "position held" (`ok` or `EMERG` with the first case's journal). Broken input and a feed hold hold
  no position and are not watched.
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
  and is counted as `forced`; one that ever ran a jerk ramp under 20 scans and overshot is counted as
  `granularity`, not failed. The per-scan rules (jerk, acceleration, velocity, kinematics, status)
  are judged per run on a per-run `TestRules`. **Known defects fail (decided, user): the suite stays
  red until the core is fixed.** Only granularity (jerk ramps under one scan), the decided
  zero-crossing excess and the regimes outside the envelope are `info`.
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
  `tests/mutate.py` — puts 22 known bugs back into a copy of the core and checks `quick_test`
  flags each as a regression: the core's own past bugs (no release, no pass 0, no top try, no target
  clamp, J_applicable off / uncapped, 0.1666667, 5 bisection steps, no turn in the stop test, no jerk
  walk-back, park ignoring acceleration, in position short of the target, velocity command no bound,
  never parking at velocity, jog not a move to the limit, jog not parked at its limit) and six the
  contract checks are there for (position off the jerk by 1e-6, a jerk handed out that is not the one
  integrated, BrakeDistance on the parameter instead of J_applicable, LastValidJerkApplicable not
  carried on a frozen scan, OUTSIDE_LIMIT without its window, an at-velocity park moving on the
  velocity it had). 22/22 caught when the suite was rebuilt (the one that first survived, LastValidJerkApplicable on a frozen scan, showed that no frozen input carried a JerkApplicable different from its last valid one; `test_input` now hands some in) (a stale pattern or a mutation that does not build fails it too).
  Dropped: `>=` in the fallback's first branch, which survived — since a jog with limits is a move to
  the limit both branches pick the same jerk at that tie, so it changes nothing.
  `build/tests/bench_scan` — wall-clock cost per scan, 1e6 scans: mean 56–180 ns, 99.9 % under
  0.65 µs; the max (30–130 µs) is the OS, not the core.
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

The suite is red on purpose. `quick_test`: `test_params`, `test_stress`, `test_limits`, `test_vel`,
`test_jerk`, `test_allparams`, `test_scan` fail on the items below; `full_test` adds `test_abuse`,
`test_dec`, `test_optimal`, `test_scale`, `test_velocity`, `test_fuzz` (all recorded as known in
their baselines). In neither mode has the contract (status), the kinematics, the jerk or the
acceleration rule failed once.

- **J_applicable's velocity need lets a velocity command reverse to `-MaxVelocity`** (real, not
  granularity: the excess grows with a finer scan). `test_fuzz` inside 0:0:20831 (full seed
  `0x216d0c2c05e0df38`): velocity command 0, +442 104 mm/s, braking at -1 092 385 with a raised
  JerkApplicable of 1 015 066 carried in; J_applicable falls to 687 627 = `a^2/(2(V + v))` on
  V = MaxVelocity, the turn settles exactly on -MaxVelocity and the axis runs back into the negative
  limit 4972 mm behind: 542 700 mm outside (546 289 at 100x). 1:0:2419 the same (a jog of 0 at -1.94 x
  MaxVelocity, 67.9 mm past the positive limit, 68.4 at 100x). Seed `0x7a3c19e5d2b04f61`: 1:0:6709
the same (jittered period, velocity command 0, -555 mm/s braking at +60 739 with a JerkApplicable
7 x the parameter carried in: turned, 2.6 mm past the positive limit behind). Two faults together: (1) in velocity mode
  the bound a turn may settle on is the command (velocity first: passing the command is the velocity
  mode's overshoot), not MaxVelocity — the cap kept, the reverse settle is what the handed-in state
  forces (-145 700 mm/s there); (2) a limit behind a turning axis is seen by nothing: J_applicable's
  stop need leaves limits without a target out ("a turn runs inwards" — towards the other limit),
  and the search's limit test has no way back. (2) is the clamp work (Priorities: a turning axis in
  velocity mode gets the limit its settle runs at as its goal). Same pattern as the untraced
  1:0:151 below. Proposed, not done.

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
    under `InVelocityWindow` may land on the first scan.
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
  then back at MaxVelocity with the acceleration flipping ±78 every scan. The two-sided limit test
  item below, amplified by a scan 2000 ramps long; inside the envelope the same miss is granularity.

- **Scan jitter overshoots a little.** With the period varying per scan or stepping 1 → 4 ms, a
  move stops past its target by μm to 0.04 mm (1–10 of 400 moves): the scan plans its own end, not
  that the next one is longer. Rules (jerk, acceleration, velocity) all hold. Not traced.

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
- **Parking is a velocity step bounded only by the window.** The in-position park zeroes `v` once
  `diff < InPositionWindow` and `brake_distance < InPositionWindow`, so the step grows with the window:
  v=100, a=1000, J=1e4 at 1 ms parks from 0.058 / 1.04 / 4.7 / 21.7 mm/s for windows 1e-4 / 0.01 / 0.1
  / 1 mm (58 → 21684 mm/s², `MaxDeceleration` 1000). Not fixed.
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
`test_retarget`, `test_fuzz` (each quick by default; `--full`, `--seed`, `--trials`, `--part`,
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
the same two flags. `-O3` measured no faster than `-O2` here.

The core is `src/TrajectoryGenerator.h/.c` (the motion only) and `src/TrajectoryMath.h/.c` (the
arithmetic, internal) and depends on nothing. Testing is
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
  slow soft division. A constant fold, `(1.0 / 6.0)`, stays a `/`; so do the fallbacks inside
  `SoftDiv` and `SoftSqrt`, which are meant to be the compiler's.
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
