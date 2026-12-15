#!/usr/bin/env python3
# mutation testing: the tests are only as good as the bugs they catch. each mutation below puts a
# bug back into a copy of the core - most of them bugs this repo really had, the last ones bugs the
# per-scan contract checks are there for - builds the tests against it and runs quick_test. caught:
# quick_test reports a regression or a new failure (exit code bit 2); survived: it does not, and the tests
# have a blind spot there. the copy lives in build-mutate, the source tree is never touched. ~30 s
# per mutation; `mutate.py 3 7` runs only those.
# exits 1 when a mutation survives, is stale (its code is not there any more) or does not build:
# all three mean the check no longer checks what it says. a GitHub Actions workflow runs it, started by hand
# dropped: '>=' in the fallback's first branch - since a jog with limits is a move to the limit,
# both branches pick the same jerk at that tie, so it no longer changes anything (it survived)
import os, shutil, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORK = os.path.join(ROOT, "build-mutate")

MUTATIONS = [
    ("the fallback holds its brake to the end (no release)",
     "jerk_cmd = release ? jerk_up : -jerk_down;", "jerk_cmd = -jerk_down;"),
    ("pass 0 gone: the bottom of the interval is never tried",
     "(i == 0) ? jerk_lo :", "(i < 0) ? jerk_lo :"),
    ("the top is not tried before the fallback",
     "        const double acc_top = acc_dir + (jerk_top * dt);\n\n        if (", "        const double acc_top = acc_dir + (jerk_top * dt);\n\n        if (0 && "),
    ("a target past a software limit is not clamped to it",
     "            target = dmax(limits->NegativeLimit, dmin(limits->PositiveLimit, target));", "            (void)target;"),
    ("J_applicable off: a lowered jerk is taken over at once",
     "    if (jerk_cap <= jerk)       // the last scan ran on the parameter, nothing to keep", "    if (1)"),
    ("1/6 truncated to 0.1666667",
     "(1.0 / 6.0)", "0.1666667"),
    ("5 bisection steps instead of 15",
     "#define BISECTION_STEPS 15", "#define BISECTION_STEPS 5"),
    ("the stop test forgets the way back after a turn",
     "reach_end = (-brake_end) + CalcBrakeDistance(0.0, sqrt(acc_turn_sq), f->max_dec, jerk);", "reach_end = (-brake_end);"),
    ("no walk back at the jerk limit: an acceleration past its parameter jumps",
     "    acc_next = dmax(acc_dir - (jerk_down * dt), dmin(acc_dir + (jerk_up * dt), acc_next));", ""),
    ("parking ignores the acceleration",
     "    return RestWithin(lost ? 0.0 : state->Velocity, state->Acceleration, jerk, deltaTime);",
     "    return RestWithin(lost ? 0.0 : state->Velocity, 0.0, jerk, deltaTime);"),
    ("J_applicable without its cap: raised as far as needed, a jerk the axis never had (measured: 5.9e13 x)",
     "    const double jerk_cap = (isfinite(state->JerkApplicable) && (state->JerkApplicable > limits->Jerk)) ? state->JerkApplicable : limits->Jerk;",
     "    const double jerk_cap = 1e6 * limits->Jerk;"),
    ("in position on a limit short of the target",
     "            step.InPosition = (target == command->Target);", "            step.InPosition = 1;"),
    ("velocity mode: the command is no bound, the velocity runs past it to MaxVelocity",
     "        vel_bound = vel_cmd * dir;", "        vel_bound = limits->MaxVelocity;"),
    ("velocity mode: never parks at the command (no InVelocity, never exactly on it)",
     "        if (may_park)\n", "        if (0)\n"),
    ("a jog with limits is no move to the limit",
     "        if (limits_on)\n        {\n            const int beyond_pos", "        if (0)\n        {\n            const int beyond_pos"),
    ("a velocity command standing at its limit is not parked: it hunts there, the jerk turning every scan",
     "    if ((diff_pos >= 0.0) && (diff_pos < limits->InPositionWindow)", "    if ((command->Type == MOTION_COMMAND_POSITION) && (diff_pos < limits->InPositionWindow)"),
    ("a command of 0 parked on the limit it came back to is not at velocity",
     "            step.InVelocity = 1;\n        }\n        else        // a jog standing", "            step.InVelocity = 0;\n        }\n        else        // a jog standing"),
    ("a park that zeroes more than the velocity window does not say so",
     "            step.Warnings |= MOTION_WARNING_PARK_STEP;", "            step.Warnings |= 0u;"),
    # the contract: what a scan hands back, checked on every scan of every test
    ("the position does not follow the jerk handed out (its jerk term off by 1e-6)",
     "((1.0 / 6.0) * jerk_cmd * dt * dt * dt)));", "((1.0 / 6.0) * jerk_cmd * dt * dt * dt * 1.000001)));"),
    ("the jerk handed out is not the one integrated",
     "    step.Jerk = f->dir * jerk_cmd;", "    step.Jerk = f->dir * jerk_cmd * 0.999;"),
    ("BrakeDistance handed out on the jerk parameter, not on J_applicable",
     "    step.BrakeDistance = brake_distance;\n    step.Warnings |= warnings;",
     "    step.BrakeDistance = CalcBrakeDistance(state->Velocity, state->Acceleration, max_dec, limits->Jerk);\n    step.Warnings |= warnings;"),
    ("a frozen scan does not carry LastValidJerkApplicable on",
     "    step.State.LastValidJerkApplicable = frozen ? state->LastValidJerkApplicable : step.State.JerkApplicable;",
     "    step.State.LastValidJerkApplicable = step.State.JerkApplicable;"),
    ("OUTSIDE_LIMIT reported without the window",
     "            if (frame.breach_now > limits->InPositionWindow)", "            if (frame.breach_now > 0.0)"),
    ("the at-velocity park moves on the velocity it had, not the command it parks on",
     "            step.State.Position = state->Position + (vel_cmd * deltaTime);", "            step.State.Position = state->Position + (state->Velocity * deltaTime);"),
]


def run(cmd, cwd):
    return subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def main():
    only = [int(a) for a in sys.argv[1:]]
    src = open(os.path.join(ROOT, "src", "TrajectoryGenerator.c")).read()
    caught = survived = broken = 0
    for k, (name, old, new) in enumerate(MUTATIONS):
        if only and k not in only:
            continue
        if src.count(old) < 1:
            print(f"  [{k:2}] STALE    {name}: the code it mutates is not there any more")
            broken += 1
            continue
        tree = os.path.join(WORK, f"m{k}")
        shutil.rmtree(tree, ignore_errors=True)
        os.makedirs(tree)
        shutil.copy(os.path.join(ROOT, "CMakeLists.txt"), tree)
        shutil.copytree(os.path.join(ROOT, "src"), os.path.join(tree, "src"))
        shutil.copytree(os.path.join(ROOT, "tests"), os.path.join(tree, "tests"), ignore=shutil.ignore_patterns("*.py", "*.sh"))
        open(os.path.join(tree, "src", "TrajectoryGenerator.c"), "w").write(src.replace(old, new))
        b = run(["cmake", "-B", "build", "-S", "."], tree)
        if b.returncode == 0:
            b = run(["cmake", "--build", "build", "-j", "--target", "quick_test"], tree)
        if b.returncode != 0:
            print(f"  [{k:2}] NO BUILD {name}")
            broken += 1
            continue
        r = run([os.path.join(tree, "build", "tests", "quick_test")], tree)
        summary = [l for l in r.stdout.splitlines() if "REGRESSION" in l]
        if r.returncode > 0 and (r.returncode & 2):     # bit 2: a regression; bit 4 (an emergency) alone is no proof, the core may have one already
            caught += 1
            print(f"  [{k:2}] caught   {name}: {len(summary)} test(s) flag it")
        else:
            survived += 1
            print(f"  [{k:2}] SURVIVED {name}")
        sys.stdout.flush()
    print(f"  {caught} caught, {survived} survived, {broken} stale or not building")
    return 1 if (survived or broken) else 0


if __name__ == "__main__":
    sys.exit(main())
