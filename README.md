# OnlineTrajectoryGenerator

**A jerk-limited motion core that re-decides the whole trajectory every scan.**

There is no stored profile. Nothing is planned up front, nothing is cached, nothing survives
between calls. Once per cycle the core is handed *where the axis is*, *what it may not exceed* and
*where it is told to go*, and it returns the state one cycle later:

```c
TrajectoryStep GenerateTrajectory(const MotionState *state, const MotionLimits *limits,
                                  const MotionCommand *command, double deltaTime);
```

That is the entire interface. The command may change on any scan — a handwheel, a sensor, a path
planner upstream, an operator changing their mind — and the core simply answers again, inside the
velocity, acceleration, deceleration and jerk limits, every time.

The command is either a **position** to stop on or a **velocity** to hold:

```c
MotionCommand go   = { MOTION_COMMAND_POSITION,  250.0 };   // mm
MotionCommand jog  = { MOTION_COMMAND_VELOCITY,  -80.0 };   // mm/s
GenerateTrajectory(&state, &limits, &go, dt);
```

The second is what an `MC_MoveVelocity` or a jog is built on. There is no target to stop at, so the
software position limits are the only thing that bounds the travel — set them and the axis brakes
to rest on the limit, jerk-limited all the way (an axis that has to turn round first is still an open
case, see below).

## Why scan-based

A point-to-point profiler answers "how do I get from A to B" once, and everything after that is a
lie the moment reality moves. This core answers "what do I do **right now**", so a moving target,
a changed limit, a feed override or an abort are not special cases — they are just the next scan.

The decision is made on the state the axis will be in at the **end** of the scan, not the one it is
in now. That distinction is the whole trick: tested on the current state, every switching point
lands one cycle late, and a jerk-limited axis can never give back what one late cycle costs.

## Where it fits

The core knows nothing about machines. It is kinematics plus limits, so it drops into anything that
moves one axis under dynamic constraints:

- **CNC and machine tools** — feed axes, spindles positioning, tool changers
- **Robotics** — per-joint interpolation under joint velocity/acceleration/jerk limits
- **Mobile robots and AGVs** — longitudinal speed control, docking approaches
- **Gantries, handling, packaging, winders** — anything with a servo and a limit sheet

It is the engine, not the controller. The motion layer on top owns the state machine,
`Done` / `Busy` / `CommandAborted`, buffering, blending and `MC_Stop` priority. Blending needs
nothing extra from the core: hand it a fresh target on any scan — that is what it is built for.
A feed override is simply a scaled `MaxVelocity` passed in; at 0 % (`MaxVelocity` = 0) the axis
brakes jerk-limited and stands. Input the core cannot use is never taken: it brakes to a stop on the
last valid parameters and reports which input in `Error` / `ErrorId`, PLCopen style; `Warnings`
flags a fallback, a forced overshoot, a software-limit breach, a clamped target or velocity and a
lowered `Jerk` or `MaxDeceleration` not yet taken over: those two are the only parameters that
lengthen a stop, and the core keeps just enough of the old value while the stop on the new one would
end past the target or a software limit. Every motion ends in a park - on the target, on the
commanded velocity, or on the software limit a velocity command runs at or came back to - and
`Warnings` says when a jog stands at its limit (`AT_LIMIT`) and when a park zeroed a velocity above
`InVelocityWindow` (`PARK_STEP`: the window is tighter than what a park zeroes). A park takes what
the jerk alone would bring to rest within two scans - a rest takes two jerk phases and a scan draws
one constant jerk, so that is the part of a stop the scan cannot draw - and no more.

## What has been verified

Every number below is measured, not estimated. It comes from `full_test` (200 000 random cases per
test, ~6.6e10 scans, first run, seed `0x25cece14801f00d6`) at a 1 ms scan unless stated; motion
parameters are randomised **independently** of each other. `quick_test` runs the same checks on
1000 fixed cases per test in seconds.

| Stage | Check | Result |
|---|---|---|
| **Brake distance** | against the optimal brake integrated numerically, five regimes and every branch switch from both sides, both directions | worst **5.4e-9 mm**, relative error ≤ 2e-11; `(-v, -a)` bit-identical |
| **The contract, every scan** | outputs as documented (error, flags, brake distance, last valid set, parks), the state following the jerk handed out | **never broken** in 6.6e10 scans |
| **Jerk and acceleration** | every scan of every test, against the parameters in force on that scan | **never exceeded** (outside a zero crossing, see below) |
| **Whole moves** | 26 667 slow axes at 1 ms, 10 000 ordinary axes at 0.1 ms | overshoot **0**, every move settles and stays parked bit for bit |
| **Short jerk ramps** | 53 333 moves with ramps down to 5 ms | 21 % overshoot, worst **1.57 mm** — scan granularity, it shrinks with the scan period (see below) |
| **Velocity commands** | 40 000 runs, random start state and command | **40 000/40 000** land exactly, `\|v - cmd\|` = **0** |
| **Parameters changed mid-move** | each parameter lowered and raised, all four redrawn, three random changes per move; on a Fibonacci clock with limits, jogs and moving limits | jerk and acceleration never exceeded; unforced overshoot and velocity growth remain (see below) |
| **Stress** | 140 000 moves, 1–10 random triggers each (parameters x0.2..x5, new commands) | **0** swinging around the target, no NaN |
| **Abuse** | bursts of parameter and command changes at every phase of a motion, 200 000 scripts | **0** swinging on the named axes; 15 on random axes far outside the envelope (see below) |
| **Direction symmetry** | 20 000 mirrored pairs from any state, both command kinds, software limits mirrored | `\|forward + backward\|` = **0**, bit-identical |
| **Purity** | 10 000 runs interleaved with calls for other axes, broken input included | the same run bit for bit, inputs never written |
| **Fuzz** | 100 000 runs and 150 000 single scans, parameters over nine decades, wild start states, inside the 20-scan jerk-ramp envelope | every run comes to rest; the velocity rule missed 3 times (see below) |
| **Real-time cost** | 1e6 scans, -O2 | about **0.06–0.12 µs** per scan on average, 0.01 % of a 1 ms cycle |
| **Determinism** | scan path audited | no allocation, no recursion, no unbounded loop — a bounded cost every cycle |

`docs/paper/motion_core.pdf` explains the whole motion logic with diagrams, and how each number above
was measured.

**At a direction reversal `MaxAcceleration` is exceeded, on purpose.** Which limit applies follows
the speed, as in PLCopen: `MaxAcceleration` while it grows, `MaxDeceleration` while it shrinks. A
deceleration that was legal one scan before the velocity crosses zero is still on after it, and
then speeds the axis up the other way; the core walks it back to `MaxAcceleration` at the jerk
limit. This only happens when `MaxDeceleration > MaxAcceleration`. Avoiding it was measured and
rejected: every way of doing so gives up braking, because the speed gained after the turn is exactly
the excess.

## What is not verified yet

Stated plainly, because a motion core that oversells itself is worse than one that does not exist.

- **Software position limits.** `full_test` runs ~200 000 axes against limits (moved behind and
  ahead of a running axis, jogs into a limit, axes running away and turning): none passes a limit
  further than the hardest stop at the change carried it, beyond the scan granularity, and every one
  ends standing still. A stand command (velocity 0) from outside a limit drives back to it and parks
  on it; the jerk search asks no limit test at all, the limits are kept by clamping the goal.
- **Short jerk ramps.** When `MaxAcceleration / Jerk` is only a few scans long, moves overshoot.
  It is scan granularity: from a ramp of 20 scans on, nothing overshoots. Rule of thumb for the
  caller: `Jerk <= min(MaxAcceleration, MaxDeceleration) / (20 * deltaTime)`, `InPositionWindow`
  above `Jerk * deltaTime^3` and `InVelocityWindow` above `Jerk * deltaTime^2` - the default
  `InVelocityWindow` (1e-3 mm/s) is below that for any `Jerk` above 1000 at 1 ms, and the parks then
  report `PARK_STEP` (a known warning: the window is the motion layer's to widen).
- **What 200 000 random cases per test still find.** After motion parameters are changed mid-move
  the axis can go past its target a little further than the hardest stop at the change forces
  (rare, micrometres: worst 7 µm in `test_params`, 27 µm under storms of triggers in `test_stress`);
  the settling velocity can grow above `MaxVelocity` when a feed hold arrives while braking onto a
  software limit (up to ~1 % of those moves), or under a storm of parameter changes; an axis whose
  `MaxAcceleration` is hundreds of times its `MaxDeceleration`, with a deceleration ramp shorter
  than one scan, can swing round its target for ever. Since a park takes no more than a two-scan
  rest, an axis with a jerk ramp of a few scans closes its last window-sized error with a small
  jerk-limited move, a few scans late. Every case is in
  `build/test-failures/full/` with how it started and what changed on the way; the list is kept in
  `CLAUDE.md` ("Open").
- **Hardware.** Everything above is simulation. No drive, no real scan jitter, no drive that fails
  to follow the jerk command. `deltaTime` is a plain parameter — calling the core on a deterministic
  cycle is the integrator's responsibility.
- **A start state already past the velocity limit** will exceed it on the way down by
  `a0^2 / (2 * jerk)`. Nulling that acceleration costs exactly that much velocity and nothing can
  prevent it; it is physics, not a defect, but a real system needs a policy for it.

## Build

CMake and a C compiler, nothing else. Every test is a discrete, scan-by-scan simulation, and the
suite runs in two modes:

```bash
cmake -B build -S .
cmake --build build -j
./build/tests/quick_test        # 1000 fixed cases per test, the same every run: the check after a change (seconds)
./build/tests/full_test         # 200000 random cases per test, a new seed every run: the deep search (tens of minutes)
(cd build && ctest)             # the quick tests one by one
```

Both runners split every test into parts and run them on all cores. `quick_test` is compared with
`tests/baseline/quick` exactly; `full_test` draws new cases every run, prints its seed, and is
compared with `tests/baseline/full` statistically. Every failing case is written down in
`build/test-failures/<quick|full>/<test>.txt`: the state and parameters it started from, every change
made on the way (on which scan, where the axis was, which parameter or command from what to what),
where it went past its target or a limit, the first scan a rule broke, and the command that reruns
that one case alone (`build/tests/<test> --full --seed=<seed> --case=P:S:I`).

On every scan of every test a position watch checks the one thing that must never happen: a
position move going past its target, or any move past a software limit, further than the hardest
stop at the last change forced it, or a parked axis moving while nothing changed. That is an
**EMERGENCY**, reported as `EMERG` whatever the baseline says. What a discrete scan cannot help is
counted apart, not hidden: one granularity band for every test, from the scan period -
`Jerk * deltaTime^2 * T / 4`, `T` the stop's duration (a jerk switch inside a scan, drawn as one
constant jerk, costs up to `Jerk * deltaTime^2 / 8` of velocity, braked off over the stop, twice a
stop) - which every past-the-target case of a full run measured stays inside. Exit code: 0 passed, 1 failed on known
defects only, 2 a regression or a new failure, plus 4 when there was an emergency.

The core itself is `src/TrajectoryGenerator.h` and `src/TrajectoryGenerator.c` — the motion — plus
`src/TrajectoryMath.h` and `src/TrajectoryMath.c`, the arithmetic it runs on: plain C99 depending on
no library at all, not even `libm` (square root, absolute value and the finiteness
test are its own, bit for bit libm's; on a CPU without a double FPU so is the division, bit for bit
the compiler's at a quarter of its instructions), so it drops into a controller as it is. The header is
`extern "C"` guarded, so C++ can include it unchanged.
