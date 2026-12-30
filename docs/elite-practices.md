# What elite FRC teams do that MRT3216 should adopt

Research, Dec 7, 2026; revised the same day after Instinct's review on PR #14. This file is the
source of truth. The [Claude Doc](https://claude.ai/artifact/CELW5A3smtWfxDNLd48HDR) is a readable
copy and is updated from this file; where they differ, this file wins. It proposes work and changes
no code. The work it proposes for this repo is queued in `docs/PLAN.md`.

> **Checked again Dec 23, 2026.** The "Our gap today" column describes Dec 7. Since then, rows 1 (profile
> velocity in DriveToPose), 3 (yaw-rate window) and 4 (shot solver) have been built. The current state
> is in [REVIEW-2026-12-23.md](REVIEW-2026-12-23.md) and the current work in [PLAN.md](PLAN.md). Where
> they differ from this page, they win.

## Summary

Our vision layer is already at or above elite level; our biggest gaps are in auto-align control,
shoot-on-the-move, and run-time diagnostics. After reading the 2025 and 2026 code of 6328, 254,
1678, 2910 and 6995 line by line, the ten changes below would close those gaps. Most are small,
and several are a few dozen lines in MRT3216-Lib.

| # | Practice to adopt | Who does it | Our gap today | Lands in | Effort |
| --- | --- | --- | --- | --- | --- |
| 1 | Add the motion profile's velocity as feedforward in DriveToPose, faded out near the goal | 6328, 254 | Our DriveToPose drives on P gain alone, so it lags the profile and creeps at the end | Lib `auto/DriveToPose` | Small, high-risk (drive) |
| 2 | Final-approach alignment from the one tag at the target, blended in over the last 0.6 to 0.9 m | 6328 (2025), 254 | Auto-align uses only the global pose; one bad camera frame moves the target | Lib vision + DriveToPose | Medium |
| 3 | Reject a frame if the robot turned fast at any time in the 0.3 s before it, not just now | 254 | We check yaw rate at the current instant only | Lib `VisionProcessor` | Small |
| 4 | A shot calculator: latency step, iterated time-of-flight lookahead, launcher offset, aim feedforward, "no-shoot" zones, a driver trim | 6328, 1678 | None yet | Lib (generic) + robot (maps) | Medium, after kickoff |
| 5 | Gate every shot (or placement) on a verifier: aim error, tilt, spin rate, mechanism at setpoint | 1678, 6328 | None yet | Comp bot | Small |
| 6 | Log loop time per stage and add a test that builds RobotContainer | 6328 | No timing breakdown; no construction test | Lib util + both robots | Small |
| 7 | Refuse to run with the wrong robot's constants, keyed on the controller's serial number | 2910 | Comp bot carries Testy's TunerConstants (per the Dec 6 review; the comp bot repo was not re-checked here) | Lib util + both robots | Small |
| 8 | Camera health: alert when a camera stops sending frames, throttle cameras while disabled, ignore vision for the first moments of auto if it fights the start pose | 6328 | Partial: no per-camera frame-timeout alert | Lib `Vision` | Small |
| 9 | One superstructure with a wanted state and a current state, transitions planned on a graph | 2910, 254 | 2026 code had none; comp bot not started | Comp bot | Medium |
| 10 | Scale wheel odometry down when the robot is tilted (bumps, ramps, being hit) | 6328 (2026) | Odometry trusts the wheels at any tilt | Lib `SwerveDrive` | Small, high-risk (odometry) |

Keep as they are: the gyro owns heading (6328 and 254 both let multi-tag solves nudge heading with
low weight; we would only use that to seed heading while disabled), and our pure, unit-tested
`VisionProcessor`. No elite team we read tests its vision math; 6328 and 254 ship one test or none.

The 2027 game may well be pick-and-place. Most of this list applies either way: items 2, 3 and the
exclusive-tag filter come from 2025, a pick-and-place game; item 5 becomes a "ready to place" check.

## What was read

Source code cloned on Dec 7, 2026, compared against MRT3216-Lib main (`6509019`) and
MRT3216-2027-Testy main (`f177690`).

**Names checked Dec 17, 2026** against MRT3216-Lib main (`88ea27c`): every Lib class, package and
path this page names (`auto/DriveToPose`, `VisionProcessor`, `Vision`, `CameraConfig`,
`SwerveDrive`, `LoggedTracer`, `LoggedTunableNumber`, `ShotSolver`) is still where it says. The
"Our gap today" column and the code quotes describe Dec 7; several items have landed since
(`DriveToPose` now reads the target once per loop and adds the faded setpoint-velocity
feedforward; `VisionProcessor` has the 0.3 s single-tag yaw-rate window; `LoggedTracer`,
`ShotSolver` and the serial-number guard `RobotIdentity` exist in the Lib). `docs/PLAN.md` is where
each item's status lives.

| Team | Repository | Stack | Best for |
| --- | --- | --- | --- |
| 6328 Mechanical Advantage | [RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public), [RobotCode2025Public](https://github.com/Mechanical-Advantage/RobotCode2025Public) | AdvantageKit, Java, custom Northstar vision | Pose estimation, DriveToPose, shoot-on-the-move, logging, battery budget |
| 254 Cheesy Poofs | [FRC-2025-Public](https://github.com/Team254/FRC-2025-Public) | AdvantageKit, Phoenix 6 swerve, Limelight | Vision fusion, auto-align, superstructure graph |
| 1678 Citrus Circuits | [C2026-Public](https://github.com/frc1678/C2026-Public) | Phoenix 6 swerve, one Limelight 4 | Motion-compensated shooting, shot verification, unit tests |
| 2910 Jack in the Bot | [2026CompetitionRobot-Public](https://github.com/FRCTeam2910/2026CompetitionRobot-Public) | Phoenix 6 swerve, AdvantageKit, Limelight | Wanted/current-state superstructure, per-robot config |
| 6995 NOMAD | [Robot-2025](https://github.com/frc6995/Robot-2025) | Choreo, custom helpers | Light read only |
| 971 Spartan Robotics | [971-Robot-Code](https://github.com/frc971/971-Robot-Code) | C++, Bazel | Ideas only; not portable |

As of Dec 25, 2026, searches found no public 2026 code from 254, 1690, 3005, 4414 or 4481. For the
teams added since Dec 7, see "Re-check, Dec 25, 2026" below.

6328's 2026 code runs Java on a Mac mini with the roboRIO as a thin C++ I/O layer ("Idun");
their README says Systemcore makes that unnecessary in 2027, so we take their ideas, not that
architecture.

Where we already match or lead: AdvantageKit IO pattern with a Phoenix odometry thread, logged
reject reasons per camera, camera-transform check, heading check against multi-tag, std-dev floor,
timestamp-sorted fusion, and unit tests on vision math. One difference to measure on Testy: 6328
divides vision std dev by tag count squared (k·d²/n²); we divide by n.

## Re-check, Dec 25, 2026

Teams whose 2026 code was not read on Dec 7. The public repositories of 6328, 1678 and 2910 have not
changed since then. This comes from reading code; nothing here has been tried on our robots.

| Team | Repository | Stack | Worth taking |
| --- | --- | --- | --- |
| 3476 Code Orange (Dec 3) | [FRC-2026-Public](https://github.com/FRC3476/FRC-2026-Public), BSD | SystemCore, WPILib 2027 alpha 8, Commands v2, Phoenix 6, AdvantageKit | Logs kept on the SystemCore; a flywheel tuner that puts the old settings back when it ends |
| 604 Quixilver (Sep 18) | [2026-public](https://github.com/frc604/2026-public), BSD | WPILib 2026, own swerve library, 13 unit test classes | Shots corrected for robot tilt; less drive current while shooting |
| 6995 NOMAD (Nov 8) | [Offseasonbot-2026-public](https://github.com/frc6995/Offseasonbot-2026-public), no team license found: ideas only | WPILib 2026, Phoenix 6, BLine | Current limits set by rules; checks for a camera on a turret |
| 581 Blazing Bulldogs (still active) | [offseason-2026](https://github.com/team581/offseason-2026), no license found: ideas only | WPILib 2026, Phoenix 6 | Not read in depth; the Dec 23 research covers 581 ([issue 162](https://github.com/MRT3216/MRT3216-Lib/issues/162)) |
| 180 SPAM (Oct 15) | [2026-public](https://github.com/frc180/2026-public), no team license found | WPILib 2026, Phoenix 6, Choreo | Nothing new; its shot aiming credits 6328's |
| 111 WildStang (Mar 5) | [2026_111_robot_software](https://github.com/wildstang/2026_111_robot_software) | WPILib 2026 | Nothing; an in-season snapshot |

3476 [says](https://www.chiefdelphi.com/t/code-orange-3476-cad-and-code-release-2026/526692) its
SystemCore code ran at two offseason events, so it is the closest public match to our 2027 move.

**For any game:**

1. **Keep a log when there is no USB stick.** 3476 logs to `/home/systemcore/logs` and deletes the
   oldest logs when less than 1 GB is free
   ([Robot.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Systemcore/src/main/java/frc/robot/Robot.java)).
   Our `MrtRobot` uses AdvantageKit's default, `/U/logs`. With no stick, AdvantageKit raises an alert
   and saves nothing, and `MatchSummaryWriter` writes nothing either. Follow-up:
   [issue 212](https://github.com/MRT3216/MRT3216-Lib/issues/212).
2. **Lower current limits by robot state.** While shooting, 604 halves its drive supply limit from
   40 A to 20 A, and 6995 cuts its own from 42 A to 10 A. 6995 lists each motor's normal limit and
   the rules that lower it, and uses the lowest that applies. It sends a change at most every 0.1 s,
   from a background thread, so the robot loop does not wait for the motor. This fits the
   current-sharing idea in issue 162, which is not approved yet.

**If 2027 is a shooting game:**

1. **Correct the shot for tilt.** 604 turns the wanted launch velocity into the tilted robot's frame
   using gyro roll and pitch, while the driver holds a button
   ([LaunchCalculator.java](https://github.com/frc604/2026-public/blob/main/FRC-2026/src/main/java/frc/quixlib/math/LaunchCalculator.java)).
   Our `ShotSolver` assumes a level robot.
2. **Include acceleration in the latency step.** 604 predicts the pose 50 ms ahead from velocity and
   acceleration, then solves 5 ms either side of that to get the aim's speed and acceleration.
   `ShotSolver` uses velocity only.
3. **Shoot only with a recent multi-tag fix.** 604 feeds only if a multi-tag solve arrived in the
   last 0.5 s.
4. **A camera on a turret.** 6995 rejects a frame if the turret was turning faster than 180 degrees
   per second, or if the camera angle in use was more than 3 degrees off the turret's angle when the
   frame was taken.
5. **Tune the flywheel safely.** 3476's tuner waits for a steady speed, fits the gains, checks them
   across the speed range and only reports them. It stops on stale data, low battery or overspeed
   ([FlywheelAutoTuneCommand.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Systemcore/src/main/java/frc/robot/commands/FlywheelAutoTuneCommand.java)).

## Vision pose fusion

- **Latency-correct fusion against a pose buffer.** 6328 rewinds to the frame time, applies a
  closed-form Kalman gain and replays odometry
  ([RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/RobotState.java)).
  WPILib's `SwerveDrivePoseEstimator`, which we use, does the same. No change.
- **Gyro disambiguation of single tags.** 6328 picks the solve closer to the current heading only
  when the two solves' errors differ by 0.4x or more. We already do this with heading at frame time.
- **Yaw-rate check over a window.** 254 rejects a single-tag frame if the max yaw rate in the 0.3 s
  before it exceeded 5 rad/s
  ([VisionSubsystem.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java)).
  We check only the current yaw rate.
- **Exclusive tag during alignment.** 254 accepts only frames containing the target's tag while scoring.
- **Camera health.** 6328 alerts per camera after 1.5 s without frames, throttles cameras to 1 fps
  after 5 s disabled, records video when the field is attached, ignores vision for the first 2 s of
  auto ([Vision.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java)).
- **Cameras on moving parts.** 6328's camera pose is a function of time.

Changes for MRT3216-Lib:

1. Single-tag frames only: reject if the max yaw rate over [frame − 0.3 s, frame] exceeds the
   limit; `SwerveDrive` keeps a short yaw-rate buffer. This matches 254, which applies the window
   only to single-tag frames. Multi-tag frames keep today's instant check in `checkFrame`, since
   their pose does not depend on the gyro. Unit test with a turn that stops 0.1 s before a
   single-tag frame, and one showing a multi-tag frame is unaffected. High-risk (vision fusion).
2. Log the newest frame age per camera every loop.
3. Per-camera frame-timeout `Alert` (1.5 s); optional exclusive-tag set toggled by a command.
4. Allow `CameraConfig.robotToCamera` to be a function of time (comp bot may need it).
5. Try PhotonVision 2027 `estimateConstrainedSolvepnpPose` on one Testy camera, log-only
  ([docs](https://javadocs.photonvision.org/release/org/photonvision/PhotonPoseEstimator.html)).

## Auto-align and driving to a pose

`ProfiledPIDController.calculate()` returns only the PID correction; our `DriveToPose` uses that as
the speed, so the robot trails the profile and crawls at the end. 6328
([DriveToPose.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/commands/DriveToPose.java))
and 254
([AutoAlignToPoseCommand.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/AutoAlignToPoseCommand.java))
both command:

```
v = kP * (d - d_setpoint) + v_setpoint * clamp((d - r_min) / (r_max - r_min), 0, 1)
```

The clamp fades the feedforward out inside a small radius (6328: 1 to 5 cm; 254: 0 to 10 cm).
Same for heading.

**Sign, in our code.** Our `DriveToPose` runs the profile on distance with a goal of 0 and negates
the output (`speed = -driveController.calculate(distance, 0.0)`). The profile's setpoint velocity
therefore points toward the goal as a negative number, so the feedforward term must be
`-driveController.getSetpoint().velocity`. With the wrong sign the robot is pushed away from the
target at full fade-in. A unit test must pin this.

**A defect to fix in the same change.** `DriveToPose` calls `targetSupplier.get()` three times per
loop (in `execute`, and twice more through `atGoal`), so the motion command and the finish check
can use different targets when the supplier changes. Read the target once per loop and use that
value everywhere (MRT3216-Lib issue #16). Other 6328 details: setpoint kept as a field point so a moving target does not
reset the profile; `Setpoint` and `Goal` logged separately; `withinTolerance(distance, angle)` used
by other commands; optional heading override; tunable gains (drive kP 1.8, 4 m/s, 4 m/s², 1 cm;
theta kP 5.0, kD 0.5, 1°).

**Tag-relative final approach (6328, 2025).** Each camera's view of each tag gives a robot pose
from that tag alone (gyro heading plus tag angles), kept 0.2 s. Control blends from global pose
beyond 0.9 m to tag-only inside 0.6 m
([RobotState.java 2025](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java)).

Changes: (0) first, unit tests that pin today's `DriveToPose` behaviour (tolerance, angle wrap,
`end()` stopping the drive), so the control change shows up as a small, checked diff;
(1) read the target once per loop (#16), then the faded setpoint-velocity feedforward with the sign
above, setpoint/goal logging, `withinTolerance` (high-risk, Dan reviews); (2) per-tag pose record in `Vision` and a blend option in
`DriveToPose`, proved on Testy with a camera mount deliberately 1 cm off; (3) PathPlanner for the
long trip, hand off about 1 m out.

## Shoot on the move

6328's [LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java), once per loop:

1. Step pose forward by a 30 ms phase delay with measured velocity.
2. Use commanded (setpoint) velocity for the ball's inherited velocity.
3. Transform velocity to the launcher's location (teleop).
4. Iterate lookahead 20 times: time of flight from distance, shift launcher, recompute distance.
5. Drag: effective time (1 − e^(−kt)) / k, k = 0.375 tunable.
6. Aim drive at the lookahead point with launcher-offset correction; feed forward filtered aim and hood rates.
7. Look up hood, flywheel and feeder speed from ~10-point interpolating maps (separate passing maps).
8. Invalid outside the map range or inside "no-shoot" boxes.
9. Cache per loop; log target, lookahead pose, distance.
10. Driver trim on flywheel speed.

1678 ([ShotVerifier.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java))
feeds only when aim error is inside tolerance and the robot is not tilted, with an auto timeout,
and drops lookahead when nearly still or spinning fast with large error.

Build: lib `ShotSolver` (pure, unit tested: still robot, straight-in, sideways); `SwerveDrive`
exposes field setpoint velocity; comp bot shot gate with every input logged; maps from measured shots.

## Logging and replay

- `LoggedTracer` per loop stage ([LoggedTracer.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/util/LoggedTracer.java)).
- One `Outputs` object per IO plus `applyOutputs` after the scheduler (`FullSubsystem`); most useful for comp bot mechanisms.
- Device health (connected, brownout, temperature) as inputs with `Alert`s, suppressed in sim.
- Log goal, setpoint and feedforward for every profiled controller.
- `NoFMSNT4Publisher`: no live NT publishing when the field is attached.
- Battery and breaker model setting the drive current limit (6328 `FinanceDepartment`); 1678 PowerSlice analyzes `.wpilog` power. Mid-season, not kickoff.
- Replay a practice log after any lib drive or vision change and compare `Odometry/Robot`.

## Testing and simulation

| Team | Unit tests | Drive sim | Game pieces | Vision sim |
| --- | --- | --- | --- | --- |
| 6328 (2026) | 1 (builds RobotContainer) | Own module sim | Own `FuelSim` | None |
| 254 (2025) | None | maple-sim | `SimulatedRobotState` | PhotonVision sim from sim pose |
| 1678 (2026) | 4, HAL started | Phoenix 6 sim | Own field sim | Limelight/PhotonVision sim IO |
| 2910 (2026) | None | maple-sim | None found | None found |
| MRT3216 | Lib 8 classes; Testy 2 | Own module sim | None | PhotonVision sim from estimated pose |

Changes: render sim cameras from a ground-truth pose (maple-sim or module sim with injected slip);
`RobotContainer` construction test; sim closed-loop tests (DriveToPose within 1 cm / 1°, each Testy
auto ends on the field within 15 s) in CI; game-piece sim for the comp bot; ship an AdvantageScope
layout and sim key map.

## Code structure

- One `RobotState` (pose, odometry pose, 2 s buffer, measured and commanded velocity, pose at time t) read by shot math, vision and alignment (6328, 254). For the comp bot: add commanded field velocity and pose-at-time to lib drive; thin robot `RobotState`.
- Two-layer superstructure: `WantedState` from buttons/autos, `CurrentState` stepped each loop, setting each mechanism's wanted state (2910 [SuperStructure.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/main/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java)). 254's state graph with measured transition costs ([SuperstructureStateMachine.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureStateMachine.java)) only if the robot has an elevator plus arm with collision zones.
- Wrong-robot guard by controller serial (2910 [RobotIdentity.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/main/src/main/java/org/frc2910/robot/config/RobotIdentity.java)); confirm the 2027 Systemcore API. Fail open: a mismatch, or a serial that cannot be read, raises a critical `Alert` and a dashboard warning but never disables the robot, because a guard that fails closed can brick the robot at an event.
- Constants next to their subsystem; command factories per mechanism; one driver controller plus a debug controller; LEDs show state.

## Tuning workflow

- Deploy check: 6328's Gradle `CheckDeploy` fails a deploy with tuning mode on or wrong robot ([build.gradle](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/build.gradle)). Testy has tuning mode on (`Constants.java`, `tuningMode = true`); the Dec 6 review found the comp bot the same, not re-checked here.
- Our `LoggedTunableNumber` already has `hasChanged`/`ifChanged`; use them in DriveToPose.
- Order: wheel radius, drive feedforward, steer/drive PID; slip current (Testy's still unmeasured); camera mounts, then per-camera k at 1 to 4 m; DriveToPose gains; shot or placement maps; replay logs after each event.

## Roadmap

Before kickoff (lib and Testy). Lib items are queued as phases or high-risk entries in
`docs/PLAN.md`; Testy and comp bot items go in those repos' plans.

0. DriveToPose tests that pin current behaviour. Codex; standard.
1. DriveToPose (after 0): target read once per loop (#16), feedforward (sign as above), logging, `withinTolerance`, heading override, tunable gains. Claude; high-risk.
2. VisionProcessor windowed yaw-rate check for single-tag frames, with tests; per-camera timeout alert and frame-age log. Claude; high-risk.
3. `LoggedTracer`; `RobotContainer` construction tests. Codex.
4. Deploy check for tuning mode (comp bot); serial-number guard (both robots). Codex; Dan reviews build files.
5. Sim ground-truth pose; sim tests for DriveToPose and Testy autos. Codex.
6. Lib `ShotSolver` with tests. Claude design, Codex tests.
7. `SwerveDrive` commanded field velocity and pose-at-time; tilt-scaled odometry behind a flag. Claude; high-risk.
8. Constrained SolvePnP log-only trial on one Testy camera. Claude.

Build season weeks 1 to 3 (comp bot): superstructure (2910 pattern); tag-relative final approach;
shot or placement gate. Weeks 4 to 6: measured maps with driver trim; game-piece sim; current
budgeting only if logs show brownouts.
