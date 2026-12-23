# Pit systems check with a baseline

Design, Dec 23, 2026. Status: **proposed**, not approved and not built. The work is listed as phases
in [PLAN.md](../PLAN.md).

## Goal

With the robot on blocks, one held button runs each swerve motor by itself, compares it with that
robot's own healthy baseline, and prints lines such as:

> WARN Front-left drive: 7.1 A, normally 5.0 A (+42%), both directions. Look for: loose screw
> rubbing, tight bearing, debris in the wheel.

Earlier work by others:

- 254 and 1678 run each motor for a few seconds and fail one that differs from its group's average.
- Stryke Force 2767 runs a one-button motor test and keeps every result.
- **Flashpoint, by team 6829** (BSD-3), keeps a history per motor from match logs and reports jumps, slow
  drifts and motors that differ from their siblings. Its authors call the detection a beta.
- Team 3061 measured healthy drive motors over nine matches. Temperatures in one match agreed within 1
  to 3 °C between the four, but moved 5 to 7 °C from match to match for one motor. **Comparing with
  siblings is the sharper test, and it works from the first run.**

## What to expect from it

These numbers come from a simulation with **assumed** noise (5 A normal draw on blocks, 6% change
between visits). Testy has not been measured yet.

- +3 A on one drive (about 19 N of drag at 20 mm radius) is caught about 96% of the time.
- +2 A, the "40% more" example, is caught about 70% of the time by one of the two comparisons.
- A light rub (about +0.8 A) is usually missed.
- A loose screw that is not touching anything is not detected at all.
- Judging more numbers per motor raises false alarms quickly: about 1.5% of visits with one number,
  about 7% with six. So version 1 judges two.

## Step 0: measure first

On Testy, on blocks, run each drive at 2 V and 6 V and each steer at 3 V, one at a time, in at least
four separate sessions, hot and cold. Then add a known drag with a spring scale. **If the change
between visits is over about 8%, the 40% example cannot be caught reliably: stop and decide again.**

## Version 1

| Part | What |
|---|---|
| Drives | 6 V forward and reverse, one at a time, with the steer angle held in closed loop |
| Steers | 3 V both ways, one at a time, with the drive coasting (steering turns the drive rotor) |
| Judged | Mean stator current of both directions, and speed |
| Compared with | The other three modules first, then the robot's own baseline (median, not average) |
| Result | WARN only for current. FAIL only for disconnected, not moving or jammed |
| Repeat | Any flagged motor runs once more. Only a repeated result is reported |
| Always shown | The normal value beside every reading |

Logged but not judged yet: coast-down time, ripple, breakaway volts, motor temperature. They can be
tried later in replay.

The screen names the wheel that should be turning. Software cannot see two swapped drive motor IDs,
because each motor reports its own sensor. A person watching can.

**Baseline:** one CSV per robot in that robot's repo, one row per run with its date. The robot prints
and logs a row, a person pastes the good ones in and commits them. Judging starts at three different
dates, because runs from one session hide the day-to-day change.

## Safety rules

This moves motors on a robot with people close by, so it is **high-risk** tier.

1. Utility mode only, and never once an FMS has been seen since the code started.
2. Both bumpers held. "Wheels are off the ground" is confirmed once, at the start.
3. The command requires the drive, every mechanism and the superstructure, and cannot be interrupted
   by another button.
4. **Every end latches everything at zero output until the robot is disabled.** Without this, letting
   go of the button would restart the default drive command and the arm and elevator, right when
   someone let go because a hand was in the way.
5. The superstructure sends nothing for the whole of Utility mode, not only while the check runs.
6. Each motor must first spin up freely at about 1 V. That also proves its wheel is off the ground.
   (Checking whether the *other* wheels move does not: a simulated robot on the floor passed that.)
7. Stop a motor that draws high current without turning. Give every ramp a maximum voltage.
8. The check never writes a motor configuration and never blocks enabling.
9. Reset the robot pose afterwards, since spinning wheels on blocks moves the estimate.

## By hand, beside the software

- Spin each wheel by hand and feel for drag. Touch or IR-check motors after a match.
- The driver presses every button once after the check. The check does not test controllers.
- Weekly, battery out: measure red and black to the frame, and each CAN wire to the frame. Write it down.

## Code needed

- `ModuleIO`: a voltage call and a coast call. The present open-loop call sends amps when the drive
  uses torque current (#128).
- `SwerveDrive`: run one module while the others coast. Today `runCharacterization` turns all four.
- Pure judging code (median, spread, limits) in `org.mrt3216.lib.check`, with unit tests.
- Friction in `ModuleIOSim`, so a sim test can plant a dragging module and check that only that one is
  named.

## After the first event

- **Mechanisms**, once they exist and home themselves. For an arm or elevator use torque current,
  which is signed. With it, half the difference between up and down is friction and half the sum is
  the load, so a weak spring shows up separately.
- **From match driving:** compare each module's cruising current with the other three. This is much
  coarser, about +8 A in one match or +5 A over three, so log it only at first.
- **History** per motor in the log web app.

## Question for Dan

- Who may accept a run into the baseline? Suggested: a mentor or the pit lead, because a bad baseline
  hides a fault.
