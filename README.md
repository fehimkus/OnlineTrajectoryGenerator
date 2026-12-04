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

![The test rig](docs/rig.png)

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
A feed override is simply a scaled `MaxVelocity` passed in.

## What has been verified

Every number below is measured, not estimated, and comes from `ctest` (`tests/`, plain C, ~16 s)
at a 1 ms scan unless stated. Motion parameters are randomised **independently** of each other.

| Stage | Check | Result |
|---|---|---|
| **Brake distance** | against the optimal brake integrated numerically, five regimes and every branch switch from both sides, both directions | worst **4e-11 mm**, relative error ≤ 1e-10 |
| **Whole moves** | 400 slow axes at 1 ms, 150 ordinary axes at 0.1 ms | overshoot **0**, every move settles |
| **Short jerk ramps** | 800 moves with ramps down to 5 ms | 171 overshoot, worst **0.188 mm** — scan granularity, it shrinks with the scan period (see below) |
| **Velocity commands** | 600 runs, random start state and command | **600/600** land exactly, `\|v - cmd\|` = **0** |
| **Jerk and acceleration** | every scan of every test, against the parameters in force on that scan | **never exceeded** (outside a zero crossing, see below) |
| **Parameters changed mid-move** | each parameter lowered and raised, all four redrawn, three random changes per move | jerk and acceleration never exceeded |
| **Stress** | 2000 moves, 10695 random triggers (parameters x0.2..x5, new commands) | **0** swinging around the target, no NaN |
| **Abuse** | a deterministic matrix: 5 axes x 24 parameter patterns x 6 motion phases x 3 burst spacings x 5 command kinds, 8640 rounds, 9.4e7 scans | **0** swinging around the target |
| **Direction symmetry** | 300 mirrored move pairs, every sign flipped | `\|forward + backward\|` = **0**, bit-identical |
| **Real-time cost** | 200k scans, -O2 | about **0.1 µs** per scan, 0.01 % of a 1 ms cycle |
| **Determinism** | scan path audited | no allocation, no recursion, no unbounded loop — fixed cost every cycle |

The rig in the screenshot is the test bench: an absolute handwheel sampled *inside* the scan loop,
four live charts against their limits, an adjustable scan period, and a random button that
randomises the target and all four dynamic limits at once.

`docs/paper/motion_core.pdf` explains the whole motion logic with diagrams, and how each number above
was measured.

## What is not verified yet

Stated plainly, because a motion core that oversells itself is worse than one that does not exist.

- **Software position limits.** An axis that turns round has to be able to stop on the way back.
  The target test knows this; the limit test does not yet. In a dedicated experiment with 2000 axes
  running away from a limit, about 620 swing around it instead of resting on it. This is open.
- **`MaxAcceleration` at a direction reversal.** A deceleration that was legally `MaxDeceleration`
  while slowing becomes an *acceleration* the moment the velocity crosses zero. When
  `MaxDeceleration > MaxAcceleration` it is over `MaxAcceleration` until the jerk walks it back. The
  parameters mean what PLCopen means (by speed), so this is a violation. A fix is measured but not
  in yet: on its own it made another case worse, and it needs a change to what the core does when
  nothing is feasible.
- **Short jerk ramps.** When `MaxAcceleration / Jerk` is only a few scans long, moves overshoot.
  It is scan granularity: from a ramp of 20 scans on, nothing overshoots. Rule of thumb for the
  caller: `Jerk <= min(MaxAcceleration, MaxDeceleration) / (20 * deltaTime)`, `InPositionWindow`
  above `Jerk * deltaTime^3` and `InVelocityWindow` above `Jerk * deltaTime^2`.
- **Hardware.** Everything above is simulation. No drive, no real scan jitter, no drive that fails
  to follow the jerk command. `deltaTime` is a plain parameter — calling the core on a deterministic
  cycle is the integrator's responsibility.
- **A start state already past the velocity limit** will exceed it on the way down by
  `a0^2 / (2 * jerk)`. Nulling that acceleration costs exactly that much velocity and nothing can
  prevent it; it is physics, not a defect, but a real system needs a policy for it.

## Build

The test rig requires Qt6 (Widgets + Charts), CMake and a C++17 compiler. The core and its tests
need only CMake and a C compiler:

```bash
cmake -B build-core -S . -DOTG_BUILD_RIG=OFF
cmake --build build-core -j
(cd build-core && ctest)
```

With the rig:

```bash
cmake -B build -S .
cmake --build build -j
./build/onlinetest
```

macOS, where Qt comes from a keg-only Homebrew formula:

```bash
brew install qt
cmake -B build -S . -DCMAKE_PREFIX_PATH=/opt/homebrew/opt/qt
cmake --build build -j
```

The core itself is two files — `src/TrajectoryGenerator.h` and `src/TrajectoryGenerator.c` — plain
C99 depending on nothing but `math.h`, so it drops into a controller as it is. The header is
`extern "C"` guarded, so C++ can include it unchanged. Qt is only for the test rig.
