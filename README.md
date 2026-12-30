# OnlineTrajectoryGenerator

**A jerk-limited motion core that re-decides the whole trajectory every scan.**

There is no stored profile. Nothing is planned up front, nothing is cached, nothing survives
between calls. Once per cycle the core is handed *where the axis is*, *what it may not exceed* and
*where it is told to go*, and it returns the state one cycle later:

```c
TrajectoryStep GenerateTrajectory(const MotionState *state, const MotionConstraints *limits,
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

## On real hardware

**The same core, unchanged, driving a real servo over EtherCAT in hard real time.** The simulation
above says the core keeps its rules on every scan. On the bench, a real motor was thrown everything at
once: new targets, jogs, stops, feed holds, software limits pulled in behind the moving axis, every
motion parameter raised and cut, at random moments, at up to 1500 rpm. Every cycle was logged and
checked afterwards against the parameters in force on that cycle.

![Brutal mode on the drive](docs/figures/hardware/hardware_brutal.png)

**The rig.** A Raspberry Pi 3B+ (Cortex-A53) running Linux 6.18 with PREEMPT_RT; EtherCAT through
SOEM with distributed clocks, Sync0 at 1 ms, the drive in cyclic synchronous position mode (CSP); a
D5V120E servo drive with a 17-bit encoder (131 072 counts per revolution), the motor unloaded. The
core is compiled straight from `src/`. A thin axis layer holds the state, calls
`GenerateTrajectory` once a cycle and turns the position into encoder counts. The core runs in a
`SCHED_FIFO` thread pinned to one CPU. The core counts in motor revolutions here; it does not care
about the unit.

**What was thrown at it.**

| Test | What happens | Size |
|---|---|---|
| **Random retargets** | position targets at random moments, 5 ms to 1.5 s apart, some right behind the moving axis | 50 changes |
| **Handwheel** | an operator turning a handwheel: detents of 0.001 / 0.01 / 0.1 rev, 2 to 300 clicks a second, pauses, turning back mid-stroke | 2 177 clicks |
| **Brutal mode** | 500 events 1 ms to 0.8 s apart: targets (some past a software limit), jogs (some above `MaxVelocity`), stops, feed holds, software limits moved (sometimes behind the axis), each motion parameter raised up to x3 or cut, or all four at once | 3 runs, 1 180 events; setpoints up to 3000 rpm, 900 rev/s², 41 700 rev/s³ |

**What came out.** Every cycle was checked against the parameters in force on that cycle.

| Check | Result |
|---|---|
| Jerk, acceleration and the velocity rule, against the parameters in force | **0** violations in 215 523 cycles (every run) |
| Each cycle follows the jerk the core handed out (no jump) | **every cycle**, parks aside |
| Passing a position target further than physics forced (brutal mode) | **0** of 440 position commands |
| Passing a velocity command (brutal mode) | **0** of 257 |
| Software limits, also when pulled in behind a running axis | never further out than the hardest stop at the change (worst 1.4e-6 rev, 0.2 counts: rounding) |
| Handwheel: the setpoint passing the wheel | **never**; it reverses exactly as often as the wheel (39 of 39) |
| The motor passing a turning point of the setpoint, at 1500 rpm | worst **0.0002 rev** (32 counts, 0.07°) over 75 turns |
| Core errors | **0** |
| Lost EtherCAT frames, cycle overruns | **0**, but for the one run in which the drive itself reset (below) |
| One `GenerateTrajectory` call on the Cortex-A53 | **~2 µs** mean, 22 µs worst: about 2 % of the 1 ms cycle |
| Scheduling | wake-up latency 36 µs worst |

![Turned round at 1500 rpm](docs/figures/hardware/hardware_reversal.png)

The motor follows the setpoint about 47 ms behind, at every speed. That lag is the drive's own
tuning, not the core's. When the setpoint turns round at full speed, the motor turns too, still
behind it, and never goes past the point where the setpoint turned.

![Handwheel on the drive](docs/figures/hardware/hardware_wheel.png)

A handwheel is the hardest everyday case for a jerk-limited axis: a new target every few
milliseconds, and the operator changes their mind mid-stroke. The setpoint never moves back while
the wheel goes forward, and never goes further than the wheel was turned. On slow clicks it moves
once per detent. On fast clicks it merges them into one smooth motion.

**What the bench taught.** Stated plainly, as everything else here:

- **The bench found a gap in the core, now closed.** When a feed hold (`MaxVelocity` = 0) arrived
  while the axis was outside a software limit, the setpoint did not park: it wanted to drive back to
  the limit and was not allowed to move. The position stayed put, within 2e-8 rev, but the commanded
  acceleration changed sign every cycle, up to 0.5 rev/s². Five occurrences in two runs. The axis now
  stops where it can, stands there and drives back once the hold is released. That is checked in
  simulation (`test_input`); the bench has not been run again since.
- **The machine sets the limits, not the core.** The drive here runs on 24 V. That is half its
  48 V motor's rating, so the motor tops out near 1600 rpm. Asked for 3000 rpm, the core produced a
  perfect 3000 rpm setpoint and the motor fell behind until the safety stop tripped. Switching the
  drive off at 1600 rpm then reset it: most likely the supply could not take the braking energy.
  `MaxVelocity`, `MaxAcceleration` and the braking path have to describe what the machine can really
  do. That is the integrator's job.
- **Not covered yet:** one axis, one drive model, an unloaded motor, a 1 ms cycle.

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
- **Two tests of `quick_test` stay red, and neither is a core error.** `test_optimal`: 3 of 364 moves
  with jerk ramps of about four scans end up to 8 ms late. That is scan granularity: at a 0.001 ms
  scan they are 0.02 ms late. `test_scale`: one 0.17 mm move, run in both signs at ±1e9 mm, ends
  22 ms late. That is the rounding of a double, whose steps are 1.2e-7 mm out there. The tolerances
  are not widened to hide them.
- **Hardware.** One drive, one unloaded motor, a 1 ms cycle (see "On real hardware"). No load, no
  multi-axis machine, no other drive yet. `deltaTime` is a plain parameter — calling the core on a
  deterministic cycle is the integrator's responsibility.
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
stop) - which every case of a full run past its target or a limit stays inside, as long as the jerk
ramp is at least 20 scans long. Under that the band's reasoning (one switch inside a scan) no longer
holds, and a stop past it is counted apart too: in a full run 14 such cases, every one gone when the
scan is cut ten times finer. Exit code: 0 passed, 1 failed on known
defects only, 2 a regression or a new failure, plus 4 when there was an emergency.

The core itself is `src/TrajectoryGenerator.h` and `src/TrajectoryGenerator.c` — the motion — plus
`src/TrajectoryMath.h` and `src/TrajectoryMath.c`, the arithmetic it runs on, and
`src/TrajectoryFilter.h`, which on a CPU with a single precision FPU only (Cortex-M4F, ESP32) answers
most of the search's questions in `float`, only where that is proven to be the `double` answer - the
same bits, about half the instructions on average: plain C99 depending on
no library at all, not even `libm` (square root, absolute value and the finiteness
test are its own, bit for bit libm's; on a CPU without a double FPU so is the division, bit for bit
the compiler's at a quarter of its instructions), so it drops into a controller as it is. The header is
`extern "C"` guarded, so C++ can include it unchanged.
