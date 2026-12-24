# Ranked findings, December 24, 2026

The 110 findings of [REVIEW-2026-12-23.md](REVIEW-2026-12-23.md), checked again against `main` at
6d62a08 and ranked by what could lose a match or hurt someone.

**[PLAN.md](PLAN.md) is the plan.** This page is not a second one: it says which findings are already
fixed on a branch, and which steps of each phase those branches leave open. Before you start a phase,
read its row in "Steps still open". Tick a phase in the plan only when its branches are merged and
nothing is left in that row.

**Status on Dec 24:** the fixes are on branches or in open pull requests. None is merged. Each still
needs review by Codex, Gemini and Instinct, then Dan's yes. Nothing here ran on a real robot.

## Result

- No finding was a false alarm. Two are listed twice (`drive-7` with `auto-mech-7`, `vision-14` with
  `drive-18`), so there are 108 different ones. `vision-9` is narrower than it was written.
- 21 are missing features, not faults.
- Five of the six high ones are fixed on branches. The other is `base-n2` (heading after a restart),
  Phase 10.

## 1. Fixed on branches

Each has a test that fails on today's `main` and passes with the fix, except the last three, which
add or prepare something. The order is how much each can
cost in a match. Heads are left out because they move: the branch or its pull request has the newest.

| Branch | Fixes | Before | After | Tier |
|---|---|---|---|---|
| `claude/lib-camera-fault` | vision-m1, vision-9, #143 | A camera on another PhotonVision version stops the whole robot program | Only that camera turns off, and an alert says why. Aiming can tell "no target" from "dead ahead" | standard |
| `claude/lib-odometry-guard` | drive-8, #56, most of #119 | One dead module: a 4 m drive reads 3 m, and with the gyro out the heading turns 95 degrees. A CAN dropout to zeros loses the position | Within 2 cm in the same tests. Fewer than two good modules: the position holds, with an alert | high-risk |
| `claude/lib-odometry-sample-age` | drive-1, most of drive-13 | One silent motor of nine puts every odometry sample 0.17 s in the past after 1.5 s, and it keeps growing | Only motors that still answer set the time. A read error no longer ends the thread | high-risk |
| `claude/lib-vision-finite` | vision-24, vision-25, #139, #140 | One vision reading that is not a number spoils the position for good | It is rejected and counted. The range limit also covers the alternate solve | high-risk |
| `claude/lib-drivetopose-stop` | auto-mech-1 | From 0.7 m away at 3 m/s it goes 36 cm too far (simulated) | 2 cm too far | high-risk |
| `claude/lib-sysid-stop` | drive-10 | The 7 V drive test covers 27 m if nobody stops it (simulated, 4.5 m/s robot) | It ends in time to stop within 5 m, or at 3 m/s | high-risk |
| `claude/lib-motor-reboot` | auto-mech-21, #120, #125 | A mechanism whose motor rebooted drives to a goal measured from the wrong zero | It stops, ends the running group and refuses goals until homed | standard |
| `claude/lib-robot-clock` | base-3, #142 | Every loop counts as an overrun, and the low battery alert skips its 1.5 s wait | Correct times | standard |
| `claude/lib-tag-map-check` | vision-5 | A camera with another tag map gives a confident wrong position and nothing says so | An alert names the camera and the tags, from 2 cm or 1 degree with PhotonVision's default setting | standard |
| `claude/lib-vision-order` | vision-1, vision-11, vision-13, #151 | A late frame from a slow camera erases newer corrections. A multi-tag view solved 90 degrees wrong is fused | Order of arrival no longer matters. A solve over 30 degrees off is refused while the heading is trusted | high-risk |
| `claude/lib-dead-steering` | drive-m1 | A wheel that lost its steering is driven at full speed | It coasts until the motor answers | high-risk |
| `claude/lib-robot-build` | base-5, base-m3 | A lib change can break the robots and merge green | CI builds Testy with it. A robot on another WPILib version does not build | standard, CI file |
| `claude/lib-center-origin` | base-4 (preparation) | WPILib's new field origin would silently turn the controls around | One line to switch. No change on alpha 7 | high-risk |
| `claude/lib-gyro-raw-link` | Phase 7, step 7 | The gyro's short dropouts are not in the log | `connectedRaw` beside `connected` | standard |

They merge without conflicts in this order, and the combined build passes with 416 tests: #149,
gyro-raw-link, camera-fault, odometry-sample-age, odometry-guard (which contains the one before it), tag-map-check, vision-order,
vision-finite, robot-clock, drivetopose-stop, sysid-stop, motor-reboot, robot-build, dead-steering,
center-origin.

### What to look at hardest in review

- **odometry-guard:** the travel limit (top speed x 1.25, plus 2 cm) must not throw away good samples
  when a wheel slips. The filled-in positions must not add error over a whole match. A dead module's
  last speed still counts in `getChassisVelocities`; this branch does not change that.
- **odometry-sample-age:** the 20 ms limit for a motor that still answers.
- **camera-fault:** PhotonLib checks the version only every 5 s, so a coprocessor that starts after
  the robot can still send up to 5 s of misread frames before the first error.
- **drivetopose-stop:** the first command now brakes harder than the profile's limit. Sideways speed
  at the start still changes at once (`auto-mech-5`).
- **sysid-stop:** distance is wheel travel, so slipping wheels end the test early. The two tests assume
  the drive runs in volts; with torque control the "7 V" is 7 A (#128).
- **motor-reboot:** the stop is zero output. A loaded arm or elevator can fall. Right after a reboot
  the motor may act on the old goal for a loop or two before the reboot shows.
- **vision-order:** the plan sets how far one frame moves the pose (Phase 21, step 1) before it fixes
  the order (step 2). This branch does step 2 first, so today's strong pull of a close frame stays.
- **tag-map-check:** it takes two equal solutions as the sign that PhotonVision placed the tag from its
  own map. With "Always Do Single-Target Estimation" on, it only sees half a meter and more.
- **dead-steering:** the wheel coasts only once the motor counts as disconnected, after 0.5 s.

## 2. Needs a real robot or a decision

Dan decided on Dec 24:

1. **Heading after a restart during a match** (`base-n2`, #86, Phase 10 step 2): vision may correct it
   once, even while enabled, only right after a restart and only from steady views of two or more tags.
2. **A module that lost its steering** (`drive-m1`, Phase 7 step 5): the wheel coasts. Built.
3. **WPILib beta** (`base-4`, Phases 15 and 16): prepare now, move when BLine, PhotonVision and YAMS
   support it.
4. **Commands v3 and BLine**: the lib and its robots switch to both in that same move. Until then
   `main` stays on commands v2 and PathPlanner. Keep new command code small, because the move rewrites
   it. The simulation-only trial is on `claude/project-thread-eyo993`.

To check on a robot, in this order:

1. `drive-3`: turn one inverted module by hand and see if its drive position moves the wrong way.
2. Unplug one drive motor and one camera while driving slowly, and compare with the first three
   branches above.
3. `drive-17`, `drive-n1`, `drive-11`: power-cycle one motor and read the real signal rates.
4. DriveToPose gains and its 2 cm stop (`auto-mech-m3`), and the measured top speed (`drive-5`).
5. On SystemCore: the serial number (`base-1`, #147), logging without a USB stick (`base-2`), battery
   reading against a meter (`base-m2`), idle CPU (`base-m1`), loop times (`base-m4`, `base-n1`).
6. With real cameras: how much to trust vision and odometry (`vision-2`, `vision-26`, #112).

Three findings wait for PR 149, which has the same files open: `drive-2` with #118 (a gyro that comes
back makes the heading jump), `vision-m2` and `drive-12`.

## 3. Steps still open in each phase

Only the phases that a branch touches. Every other phase is untouched.

| Phase | On a branch | Still open |
|---|---|---|
| 5 | Steps 1 and 2 (robot-clock) | Step 3: raise the CPU alert only when loops are late too |
| 7 | Steps 1, 2 and 5, step 7, and the error half of step 9 (#159, #157, dead-steering, gyro-raw-link) | Step 1: "good sample" is logged for each module and sample, not for each signal. Step 3 and #118, after #149. Step 4, after the Phase 6 check. Step 6, after Phase 9. Step 8, after Phase 6. Step 9: an alert if the thread stops |
| 8 | Steps 1, 2 and 4 (#156) | Step 3: a camera that sees several tags but never sends a multi-tag result |
| 9 | Steps 1 and 2 (vision-finite) | Step 1: the heading trust value is not checked. Step 3: a reject reason for "no 3D solve" |
| 15 | Steps 2 and 5, and the origin part of step 1 (center-origin, tag-map-check) | Step 1: length, width and symmetry in the same class, and PathPlanner's `FlippingUtil`. Step 4: the frame's name in every log. Steps 3 and 6 at the move, by [the checklist](https://github.com/MRT3216/MRT3216-Lib/blob/claude/lib-center-origin/docs/plans/center-origin.md) |
| 16 | `base-m3` only (robot-build) | All steps |
| 18 | Step 1 (drivetopose-stop) | Steps 2 to 5. The overshoot tests do not cover a start from 2.0 m or Testy's slow tag settings |
| 19 | The Lib half of step 2 (sysid-stop), and the coast call of step 1 (dead-steering) | Step 1: the voltage call, and running one module alone. Step 2: out of the match auto chooser, in each robot repo. Steps 3 and 4. **Step 5 only when Dan says so** |
| 21 | Steps 2 and 5, and both tests (vision-order) | Step 1, which should be tuned next. Step 5: log the difference for each frame, not only the median. Steps 3, 4 and 6 to 8, with #112 and #113 |
| 24 | Connected and reboot flags from step 2 (motor-reboot) | Steps 1 and 3 to 6, and the rest of step 2 |
| 26 | Step 1 for Testy (robot-build), and the odometry thread from step 2 (#159) | Step 1 for the competition robot, in its own repo. Step 2: the real `ModuleIOTalonFX`. Step 3 |

**Approved designs, not to be built until Dan says so:**

- [CAN fault monitor](design/can-health.md), approved Dec 23: Phases 13 and 22.
- [Pit check](design/pit-check.md), approved Dec 24: Phases 19 (step 5), 23 and 29 to 32. It is the pit
  self-test of `base-12`; the rest of `base-12` is the "ready to play" list, Phase 25.

## How each finding was checked

- **Failing test, Dec 24:** a new test shows the fault on `main`.
- **Code reread Dec 24:** the code is still as the finding describes. The effect was not measured again,
  so it rests on the earlier check named next to it.
- **Searched Dec 24:** the feature is not in the code.

Only three source files changed between the December 23 review and 6d62a08, none in a way that settles a
finding.

## All 110, ranked

Within "Real, later" and "Missing feature, later" the order is only by severity.

| Rank | ID | Finding | Severity | Group | Phase | Checked | Next, or note |
|---|---|---|---|---|---|---|---|
| 1 | vision-m1 | One coprocessor with a different PhotonVision version crashes the whole robot program | high | Fixed on a branch | 8 | Failing test, Dec 24 | `claude/lib-camera-fault` |
| 2 | drive-8 | Dead modules still feed odometry, and also the heading when the gyro is out (#56) | high | Fixed on a branch | 7 | Failing test, Dec 24 | `claude/lib-odometry-guard` |
| 3 | drive-1 | One dead CAN device drags every odometry timestamp into the past, which breaks vision fusion for the rest of the match | high | Fixed on a branch | 7 | Failing test, Dec 24 | `claude/lib-odometry-sample-age` |
| 4 | vision-24 | One NaN pose permanently poisons the estimator (#139) | medium | Fixed on a branch | 9 | Failing test, Dec 24 | `claude/lib-vision-finite` |
| 5 | auto-mech-1 | DriveToPose overshoots 6 to 45 cm in simulation when started too fast to stop at its acceleration limit | high | Fixed on a branch | 18 | Failing test, Dec 24 | `claude/lib-drivetopose-stop` |
| 6 | drive-10 | Drive SysId runs 7 V for up to 10 seconds with no distance or speed stop | medium | Fixed on a branch | 19 | Failing test, Dec 24 | `claude/lib-sysid-stop` |
| 7 | auto-mech-21 | The YAMS IO never reports motor resets or loss of connection (#120) | medium | Fixed on a branch | 24 | Failing test, Dec 24 | `claude/lib-motor-reboot` |
| 8 | base-3 | The `/1e6` time bug also breaks the low-battery alert: the 1.5 s hold is 1.5 ms (#142) | medium | Fixed on a branch | 5 | Failing test, Dec 24 | `claude/lib-robot-clock` |
| 9 | drive-13 | The odometry thread has no error handling or watchdog, so it can die or stall with no alert | low | Mostly fixed on a branch | 7 | Failing test, Dec 24 | Fixed: a read error no longer ends the thread, and it alerts. Left: no alert for a thread that stalls without an error. `claude/lib-odometry-sample-age` |
| 10 | vision-9 | Mount check reports a rotation error near 360 degrees for a perfect camera mount | medium | Fixed on a branch | 8 | Failing test, Dec 24 | Fixed. Narrower than written: only when the camera sends the other of two equal quaternions. `claude/lib-camera-fault` |
| 11 | vision-25 | The alternate solve bypasses the single-tag range limit (#140) | low | Fixed on a branch | 9 | Failing test, Dec 24 | `claude/lib-vision-finite` |
| 12 | base-n2 | After a mid-match restart the heading is 0 and only the driver can fix it | high | Needs a robot or a decision | 10 | Code reread Dec 24; before: reading | Decided on Dec 24 (section 2); build after PR 149, then a robot |
| 13 | drive-m1 | A module that has lost steering keeps being driven at full commanded speed | medium | Fixed on a branch | 7 | Failing test, Dec 24 | `claude/lib-dead-steering` |
| 14 | drive-3 | Steer-to-drive coupling correction ignores drive inversion, so it is probably backwards on the inverted side | medium | Needs a robot or a decision | 7 | Code reread Dec 24; before: likely, not proven | Turn one inverted module by hand and watch the drive position |
| 15 | base-1 | The wrong-robot check cannot work on SystemCore with the alpha-7 pin: the serial is always read from an environment variable (#147) | medium | Needs a robot or a decision | 17 | Code reread Dec 24; before: reading | SystemCore only (#147) |
| 16 | base-2 | A real robot with no USB stick (or one mounted after 15 s) records no log at all, with no fallback to internal storage | medium | Needs a robot or a decision | 17 | Code reread Dec 24; before: reading | The writer defaults to /U/logs; what SystemCore does without a stick needs one |
| 17 | drive-n1 | Signal-rate requests can fail silently, which halves the odometry rate. Seen in one of our 2026 logs | medium | Needs a robot or a decision | 13 | Code reread Dec 24; before: robot log | Checking the returned status can be built now; proving it needs a real bus |
| 18 | drive-17 | Restoring signal rates after a motor reboot can stall the loop while holding the odometry lock, and CTRE says Phoenix already does it | low | Needs a robot or a decision | 7 | Code reread Dec 24; before: likely, not proven | Needs a motor power-cycled on a real bus |
| 19 | drive-11 | Setting the CANcoder's absolute position to 50 Hz also halves the position and velocity the steer motor uses for feedback | low | Needs a robot or a decision | 13 | Code reread Dec 24; before: test | Phoenix groups these signals in one frame; check the rate on a real bus |
| 20 | base-m2 | The 11.8 V low-battery alert trusts SystemCore's battery reading, which another team reports about 1.5 V low | medium | Needs a robot or a decision | 11 | Code reread Dec 24; before: second reviewer | From another team's report; compare with a meter |
| 21 | base-m1 | The HighCpu alert threshold is likely to be on all the time on SystemCore, where normal background load is reported near 88% | medium | Needs a robot or a decision | 5 | Code reread Dec 24; before: second reviewer | From other teams' reports; read our own idle CPU first |
| 22 | base-m4 | The robot loop runs at normal thread priority on a controller whose own services use most of the CPU | medium | Needs a robot or a decision | 14 | Code reread Dec 24; before: second reviewer | Measure loop times on SystemCore first |
| 23 | base-n1 | Start-up time is not measured, and a missing device can hold it up for seconds | medium | Needs a robot or a decision | 10 | Code reread Dec 24; before: reading | Measure on SystemCore |
| 24 | drive-5 | Wheel-speed limit is set above what the motors can reach, so desaturation rarely protects the path or the heading | medium | Needs a robot or a decision | 20 | Code reread Dec 24; before: test | Needs the measured top speed |
| 25 | vision-2 | Odometry trust is fixed at WPILib's 0.1 m default, so the pose follows camera noise frame by frame | medium | Needs a robot or a decision | 21 | Code reread Dec 24; before: test | Needs real camera data |
| 26 | vision-26 | The k * d^2 / n trust values are several times off the real single-tag error and depend on tag angle, which the model ignores (#112) | low | Needs a robot or a decision | 21 | Code reread Dec 24; before: test | Needs real camera data (#112) |
| 27 | vision-10 | Limelight heading is published without a network flush, so MegaTag 2 can solve with a heading up to 100 ms old | low | Needs a robot or a decision | not planned | Code reread Dec 24; before: reading | Needs a Limelight |
| 28 | auto-mech-m3 | DriveToPose cuts drive output anywhere inside its finish tolerance, so it parks up to 2 cm off and never corrects | medium | Needs a robot or a decision | 18 | Code reread Dec 24; before: second reviewer | A gain question; tune on a robot |
| 29 | drive-23 | Module gains cannot be tuned live, and there is no measured way to get steer gains, slip current, MOI or rotation feedforward | low | Needs a robot or a decision | 19 | Code reread Dec 24; before: reading | Needs a robot to measure on |
| 30 | drive-2 | Heading jumps when the gyro comes back, undoing any heading or pose reset made during the outage | medium | Waits for PR 149 | 7 | Code reread Dec 24; before: test | Waits for PR 149 (same files) |
| 31 | vision-m2 | If the gyro dies mid-match, vision still never corrects the heading, although multi-tag measures it | medium | Waits for PR 149 | 7 | Code reread Dec 24; before: second reviewer | Waits for PR 149, then goes with base-n2 |
| 32 | drive-12 | Leaving `pigeonConfigs` null wipes the Pigeon's stored mount calibration on every boot | medium | Waits for PR 149 | 19 | Code reread Dec 24; before: test | Waits for PR 149 (same file). A robot that sets its Pigeon config is not affected |
| 33 | vision-5 | Nothing checks that each PhotonVision coprocessor holds the same tag map as the robot code; the interlock only covers the code side | high | Fixed on a branch | 15 | Failing test, Dec 24 | `claude/lib-tag-map-check` |
| 34 | vision-1 | An older frame from a slower camera erases the newer, better vision corrections already applied | medium | Fixed on a branch | 21 | Failing test, Dec 24 | `claude/lib-vision-order` |
| 35 | vision-11 | Multi-tag poses are never compared with the gyro, so a bad solve facing 90 degrees wrong is fused at centimetre trust | medium | Fixed on a branch | 21 | Failing test, Dec 24 | `claude/lib-vision-order` |
| 36 | vision-13 | The real estimator is never tested with vision, so ordering, gain and latency bugs are invisible (#151) | medium | Fixed on a branch | 21 | Failing test, Dec 24 | `claude/lib-vision-order` |
| 37 | base-m3 | The robot build checks vendordep versions but not the WPILib version, so a robot and the lib can silently be on different alphas | medium | Fixed on a branch | 16 | Tried in a robot build, Dec 24 | `claude/lib-robot-build` |
| 38 | base-5 | Lib CI never runs mrtlib.gradle and never builds a robot, so a change that breaks both robots merges green | medium | Fixed on a branch | 26 | Tried in a robot build, Dec 24 | `claude/lib-robot-build` |
| 39 | auto-mech-12 | No homing or zeroing helper: relative mechanisms trust their boot position | medium | Before January 9 | 24 | Code reread Dec 24; before: reading | |
| 40 | auto-mech-10 | BenchMechanism's safe command lifecycle cannot be reused | medium | Before January 9 | 24 | Code reread Dec 24; before: reading | |
| 41 | auto-mech-13 | No flywheel or velocity mechanism, and no velocity setpoint in the log | medium | Before January 9 | 24 | Code reread Dec 24; before: reading | |
| 42 | auto-mech-11 | MechanismIO cannot express what real mechanisms need: feedforward, torque control, neutral mode, limits, followers | medium | Before January 9 | 24 | Code reread Dec 24; before: reading | |
| 43 | base-10 | No total power data: swerve motor currents are logged, but `EnergyTracker` is never called and the power distribution module is never logged | medium | Before January 9 | 11 | Code reread Dec 24; before: reading | |
| 44 | base-11 | Brownout voltage is never set or recorded | low | Before January 9 | 11 | Code reread Dec 24; before: reading | Goes with base-10 |
| 45 | vision-4 | Wrong heading is only detected from fused PhotonVision multi-tag; a Limelight robot fuses wrong MegaTag 2 poses with no alert | medium | Before January 9 | 21 | Code reread Dec 24; before: reading | |
| 46 | vision-m4 | The wrong-heading alert turns itself off one second after the tags leave view | low | Before January 9 | 8 | Code reread Dec 24; before: second reviewer | |
| 47 | vision-m3 | A PhotonVision pipeline left in 2D mode or with multi-tag off gives a misleading reason or no sign at all | medium | Before January 9 | 8 | Code reread Dec 24; before: second reviewer | |
| 48 | vision-14 | Heading and pose history never report 'too old', so the no-heading path is dead code and getPoseAt can return a wrong pose | medium | Before January 9 | 7 | Code reread Dec 24; before: test | Same problem as drive-18 |
| 49 | drive-18 | getPoseAt and headingAt never return empty for old times, although the docs promise it | low | Before January 9 | 7 | Code reread Dec 24; before: test | Same problem as vision-14 |
| 50 | auto-mech-m1 | ShotSolver's documentation gives 6328's drag number as a time, but it is a rate (1/s), so the lead comes out less than half | medium | Before January 9 | 17 | Code reread Dec 24; before: second reviewer | 6328's own number was not rechecked tonight |
| 51 | auto-mech-8 | The season's field symmetry and size must be set twice, and nothing checks that they agree | medium | Before January 9 | 15 | Code reread Dec 24; before: test | |
| 52 | base-6 | Live tuning and full NetworkTables publishing stay on when the field is attached; the guard depends only on a branch name | medium | Before January 9 | 17 | Code reread Dec 24; before: test | |
| 53 | base-4 | Pinned to alpha 7 close to kickoff. Beta 1 is out and the Lib does not compile on it unchanged (#57) | medium | Before January 9 | 16 | Code reread Dec 24; before: reading | Prepared on `claude/lib-center-origin` |
| 54 | drive-9 | Issue #126's proposed feedforward still leaves 4 to 10 degrees of aiming lag on a moving target (#126) | medium | Real, later | 28 | Code reread Dec 24; before: test | |
| 55 | drive-15 | Sim skips the code that runs on the robot: no gyro, no high-rate odometry, no battery sag, and no use of Phoenix sim devices | medium | Real, later | 26 | Code reread Dec 24; before: test | |
| 56 | drive-16 | The odometry thread and all real-hardware IO have no tests, based on a wrong belief that they need CAN devices | medium | Real, later | 26 | Code reread Dec 24; before: test | Half done: the thread and IO now have tests on simulated Phoenix devices (odometry-sample-age, odometry-guard) |
| 57 | vision-3 | Single-tag XY is built from the tag solve's own noisy yaw instead of the gyro's; the gyro only picks between two solves | medium | Real, later | 21 | Code reread Dec 24; before: test | |
| 58 | vision-6 | Choosing the best or alternate solve by yaw alone throws away about a quarter of head-on single-tag frames | medium | Real, later | 21 | Code reread Dec 24; before: test | |
| 59 | vision-8 | One non-allowed tag in view discards the whole multi-tag frame, with no fallback to the allowed tags | medium | Real, later | 21 | Code reread Dec 24; before: test | |
| 60 | vision-16 | Drive-to-tag picks the closest tag even when the robot is behind it | medium | Real, later | 18 | Code reread Dec 24; before: test | |
| 61 | auto-mech-2 | ShotSolver.isAimed compares today's heading with the heading needed at release | medium | Real, later | 28 | Code reread Dec 24; before: test | |
| 62 | auto-mech-26 | The hardware-facing and glue classes in this area are untested | medium | Real, later | 26 | Code reread Dec 24; before: reading | Half done: the motor-reboot branch tests the YAMS IO |
| 63 | base-7 | Replaying a log recorded with tuning on uses the code defaults if tuningMode is now false | medium | Real, later | 26 | Code reread Dec 24; before: test | |
| 64 | base-9 | No test starts MrtRobot, and no test replays a robot-level log, although exact replay is the lib's main promise | medium | Real, later | 5 | Code reread Dec 24; before: reading | Half done: the robot-clock branch starts a real MrtRobot. No robot-level replay test yet |
| 65 | drive-4 | Gyro mount check raises a false 'mount looks wrong' alert on a correctly mounted gyro when the robot translates while spinning | low | Real, later | not planned | Code reread Dec 24; before: test | |
| 66 | drive-14 | Simulated drive speed is wrong for any gearing, because the sim feedforward is a fixed template number | low | Real, later | not planned | Code reread Dec 24; before: test | |
| 67 | drive-19 | Commanded field velocity is skewed sideways while turning, because it is rebuilt from discretized setpoints | low | Real, later | not planned | Code reread Dec 24; before: test | |
| 68 | drive-m2 | Tiny leftover commands swing all four modules, because nothing holds module angle near zero speed | low | Real, later | 20 | Code reread Dec 24; before: second reviewer | |
| 69 | vision-7 | Precision mode only shrinks the claimed error; the pose is the same noisy single-tag solve | low | Real, later | 21 | Code reread Dec 24; before: reading | |
| 70 | vision-12 | Fault injector's 'extra latency' creates wrong measurements instead of late ones | low | Real, later | not planned | Code reread Dec 24; before: test | |
| 71 | vision-15 | Simulated cameras are perfect: no pixel noise, no latency, a frame every loop at 320x240 | low | Real, later | 26 | Code reread Dec 24; before: reading | |
| 72 | vision-m5 | The match summary counts every frame with no tag in view as a rejected vision measurement | low | Real, later | 8 | Code reread Dec 24; before: second reviewer | |
| 73 | vision-m6 | In a single-tag frame with several tags, a far tag can win the pick and the good near tag is thrown away | low | Real, later | 21 | Code reread Dec 24; before: second reviewer | |
| 74 | auto-mech-5 | DriveToPose steps the velocity command by up to 3 m/s in one loop when started moving sideways or away | low | Real, later | 18 | Code reread Dec 24; before: test | Not covered by the drivetopose-stop branch, which only fixes speed along the line |
| 75 | auto-mech-6 | DriveToPose lags moving and turning targets because target velocity is never fed forward | low | Real, later | 18 | Code reread Dec 24; before: test | |
| 76 | auto-mech-9 | MotorInputs keeps reporting the old position setpoint after the YAMS motor is stopped | low | Real, later | 24 | Code reread Dec 24; before: test | |
| 77 | auto-mech-16 | ShotSolver heading rate ignores that the aim point moves, giving 5-38% errors | low | Real, later | 28 | Code reread Dec 24; before: test | |
| 78 | auto-mech-17 | With an off-center launcher the solved heading and distance change as the robot turns | low | Real, later | 28 | Code reread Dec 24; before: test | |
| 79 | auto-mech-18 | Editing a tunable gain blocks the robot loop on a whole-config write | low | Real, later | not planned | Code reread Dec 24; before: reading | |
| 80 | auto-mech-19 | MechanismIOSim cannot show gravity, hard stops, current limits or motion profiles | low | Real, later | not planned | Code reread Dec 24; before: reading | |
| 81 | auto-mech-20 | MechanismIOSim keeps driving while the robot is disabled (#127) | low | Real, later | 24 | Code reread Dec 24; before: reading | |
| 82 | auto-mech-22 | Pathfinding without a navgrid drives through field structures, with no warning | low | Real, later | not planned | Code reread Dec 24; before: reading | |
| 83 | auto-mech-25 | BenchMechanism.atSetpoint has no speed check or debounce | low | Real, later | 24 | Code reread Dec 24; before: test | |
| 84 | auto-mech-m4 | Mechanism guide says YAMS code cannot be unit tested, which steers students away from tests that work | low | Real, later | 17 | Code reread Dec 24; before: second reviewer | Half done: the motor-reboot branch corrects that section of the guide |
| 85 | base-8 | A crash while building the robot leaves an empty log file | low | Real, later | not planned | Code reread Dec 24; before: test | |
| 86 | base-13 | HeavyGc alert counts ZGC's concurrent cycle time as if it were pause time | low | Real, later | not planned | Code reread Dec 24; before: test | |
| 87 | base-15 | The Java 17 portable subset has no consumer | low | Real, later | not planned | Code reread Dec 24; before: reading | |
| 88 | base-16 | Unique command log keys grow without limit and never match between a run and its replay | low | Real, later | not planned | Code reread Dec 24; before: reading | |
| 89 | base-18 | Several docs and comments describe behaviour the code does not have, or an out-of-date state | low | Real, later | 17 | Code reread Dec 24; before: reading | |
| 90 | drive-6 | No swerve setpoint generator: velocity setpoints step with no traction, steer-rate or acceleration limit | medium | Missing feature, later | 20 | Searched Dec 24: not in the code | |
| 91 | drive-7 | PathPlanner wheel-force feedforwards are thrown away | medium | Missing feature, later | not planned | Searched Dec 24: not in the code | Same problem as auto-mech-7 |
| 92 | vision-17 | No raw corners or camera calibration are logged, so better solvers cannot be used or replayed | medium | Missing feature, later | 28 | Searched Dec 24: not in the code | |
| 93 | vision-18 | No tag-relative pose for final alignment | medium | Missing feature, later | 18 | Searched Dec 24: not in the code | |
| 94 | auto-mech-7 | AutoSetup discards PathPlanner's wheel force feedforwards | medium | Missing feature, later | not planned | Searched Dec 24: not in the code | Same problem as drive-7 |
| 95 | auto-mech-15 | No drive command can use ShotSolver's heading rate (#126) | medium | Missing feature, later | 28 | Searched Dec 24: not in the code | |
| 96 | auto-mech-23 | Auto tooling stops at a chooser: no start-pose check, preview or Choreo support | medium | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 97 | base-12 | No pre-match checklist, pit self-test, or CAN device and firmware census | medium | Missing feature, later | 25 | Searched Dec 24: not in the code | Designed: [pit check](design/pit-check.md) and [CAN fault monitor](design/can-health.md). Not to be built until Dan says so |
| 98 | drive-20 | No heading hold, and speed limiting cuts translation and rotation equally | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 99 | drive-21 | Teleop has no speed scale, slow mode, robot-relative mode or custom rotation point | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 100 | drive-22 | Drive motors are always in brake, with no coast request and no automatic X-lock | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 101 | vision-19 | Role.OBJECT exists but object detections are thrown away; there is no game-piece pipeline | low | Missing feature, later | 28 | Searched Dec 24: not in the code | |
| 102 | vision-20 | Camera mount is a fixed transform, so a camera on a turret or moving mechanism cannot be used | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 103 | vision-21 | allowedTags is fixed at construction; no goal-tag-only mode during alignment | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 104 | vision-22 | No camera throttling while disabled | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 105 | vision-23 | No support for a second localization source such as QuestNav | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 106 | auto-mech-14 | No reusable superstructure helper for safe multi-mechanism motion | low | Missing feature, later | 28 | Searched Dec 24: not in the code | |
| 107 | auto-mech-24 | No shot map, passing target or tuning workflow around ShotSolver | low | Missing feature, later | 28 | Searched Dec 24: not in the code | |
| 108 | auto-mech-27 | No shared LED status or controller rumble helpers | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
| 109 | base-14 | No formatter, compiler lint, static analysis or coverage in the lib, and no format gate | low | Missing feature, later | 26 | Searched Dec 24: not in the code | |
| 110 | base-17 | No way to get logs off the robot except pulling the USB stick | low | Missing feature, later | not planned | Searched Dec 24: not in the code | |
