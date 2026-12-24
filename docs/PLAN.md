# MRT3216-Lib: plan

The work queue for agents in this repo. `/dispatch` picks up work from two places:

- **Phases** listed below. Each one is a phase-list line with a tier, for example:
  `1. [ ] **Phase N.** Short title. What to do, and the files it touches. **Agent:** Codex / Claude. **Tier:** standard.`
  Put the phase's steps in a `## Phase N` section under the list. Tick the box when the phase is done.
- **GitHub issues** labelled `ready` that have a `Tier:` line. Use these for single fixes and small changes. Use a phase here for multi-step work.

Tiers: **light** (docs, small mechanical edits), **standard** (normal code), **high-risk** (drive control, motor output and current limits, the odometry thread, and vision pose fusion). High-risk work runs interactively with Dan and is never dispatched. A phase is done when `npm test` passes, per the test command in `AGENTS.md`.

## Phases

From `docs/elite-practices.md` (Dec 7, 2026). Phases 1 to 4 can be dispatched; the high-risk work
below runs interactively with Dan. Status checked against `main` on Dec 9, 2026.

1. [x] **Phase 1.** DriveToPose tests. Unit tests that pin today's `DriveToPose` behaviour before any control change: tolerance, angle wrap, `end()` stopping the drive, `isFinished` with and without `finishAtGoal`. Files: `src/test/java/org/mrt3216/lib/auto/DriveToPoseTest.java` (new); no change to `auto/DriveToPose.java`. **Agent:** Codex / Claude. **Tier:** standard. Done in PR #17; PR #18 extended the tests.
2. [x] **Phase 2.** Loop-stage timing. Add `util/LoggedTracer` (reset at loop start, `record(name)` logs milliseconds since the last record, as 6328 does) and call it at the end of `SwerveDrive.periodic` and `Vision.periodic`, with a unit test. Files: `util/LoggedTracer.java` (new), `drive/SwerveDrive.java`, `vision/Vision.java`, a test. **Agent:** Codex / Claude. **Tier:** standard.
3. [x] **Phase 3.** Shot solver. A pure `ShotSolver` (6328-style: phase-delay step, setpoint velocity at the launcher, iterated time-of-flight lookahead with a simple drag term, launcher-offset aim, aim-rate output, validity range) returning a record, with unit tests for a still robot, a robot driving straight at the target and one driving sideways. No robot wiring. Files: new package `shooting/`, tests. **Agent:** Claude / Codex. **Tier:** standard.
4. [x] **Phase 4.** Sim camera ground truth. Add a simulation-only true pose for the drive (integrated from the simulated modules, with optional injected wheel slip) that robots can pass to `VisionIOPhotonVisionSim`'s pose supplier instead of the estimated pose, so sim shows vision correcting drift. Testy's wiring change follows in its own repo. Files: `drive/ModuleIOSim.java` or a new sim-pose class, `drive/SwerveDrive.java`, a test. **Agent:** Codex / Claude. **Tier:** standard.

### High-risk (interactive with Dan, never dispatched)

- DriveToPose: heading override. **Open, now in Phase 18.** PR #18 did other DriveToPose work (target read once per loop, issue #16; profile-velocity feedforward; setpoint/goal logging; `atGoal` tolerance check).
- [x] VisionProcessor: windowed yaw-rate check (0.3 s) for single-tag frames only; per-camera frame-timeout `Alert` and frame-age log. Done in PR #19 (merged Dec 7).
- SwerveDrive: tilt-scaled wheel odometry behind a flag, off by default. **Open, moved to "Later".** PR #24 did other SwerveDrive work (commanded field velocity and pose at a past time).
- Vision: log-only trial of PhotonVision's constrained SolvePnP on one camera. **Moved to "Not this season".**

## The 2027 plan (from the review of Dec 23, 2026)

Findings such as `drive-1` are listed in [REVIEW-2026-12-23.md](REVIEW-2026-12-23.md). The order is:
**survive a fault, then see faults, then drive better, then add features.**

**The two headline features**

- **CAN fault monitor** (Phases 13 and 22, [design](design/can-health.md)). In 2026 a damaged CAN
  wire that failed now and then was very hard to find. This turns 13 separate alerts into one sentence that says
  what stopped and what to check.
- **Pit check** (Phases 19, 23 and 29 to 32, [design](design/pit-check.md)). Hold two buttons with the
  robot on blocks. It tests each swerve motor, and later each mechanism, and names the one that works
  harder than normal.

Dan approved the CAN fault monitor design on Dec 23, 2026, and the pit check design on Dec 24. **Neither is
to be built until Dan says so.** The
[pit card](design/can-health.md#pit-card-do-this-now-no-code-needed) for finding a bad CAN wire needs no
code. Print it now.

**Rules for this plan**

- **Some steps are already on branches.** Check the phase in
  ["Steps still open in each phase"](LIB-RANKED-FINDINGS-2026-12-24.md#3-steps-still-open-in-each-phase) before you build anything.
- **Before you start a phase, look for its number in the last column of the review's table.** Some smaller
  findings are only listed there. Fix each one, or say in the PR why you left it.
- At most three code tasks at once. High-risk phases are done with Dan, grouped into sittings.
- A standard phase can be built without Dan, but a PR that changes `drive/`, `VisionProcessor.java`,
  `vendordeps/`, `build.gradle` or CI still waits for Dan's yes before it merges.
- Phases 7, 12, 13 and 14 change the same files. Do them one after another.
- **Must be done before kickoff (Saturday, Jan 9): 5 to 9.** Then 13 and 10. If time runs short, move the
  others to Stage 2 in this order: 16, 14, 17, 11, 12, 15. Nothing is lost by moving them.
- Phase 10 must be proven on Testy before the first competition (#86).
- **Feature freeze on Jan 7.** After that, only fixes until the game is known.

**Words used here**

- **CANivore:** the USB box that runs the swerve's own CAN bus.
- **Loop:** the main code runs once every 20 ms.
- **Replay:** running a saved log through the code again. It must make the same decisions.
- **Signal rate:** how many times a second a device sends one value.
- **Debounce:** wait a short time before believing that something changed.
- **Supply current** comes out of the battery. **Stator current** flows in the motor and makes the torque.
- **Coupling:** steering a module also turns its drive motor a little. The code takes this out. The
  **coupling sign** says whether to add or subtract.
- **Multi-tag:** one position worked out from two or more tags together. It is steadier than one tag.
- **Alternate solve:** one tag can fit two possible positions. This is the second one.

### Stage 1: before kickoff (to Jan 9)

5. [ ] **Phase 5.** Fix the robot clock (#142) and test start-up. Do this first. Files: `robot/MrtRobot.java`, `util/SystemLoadRules.java` (in `src/portable`), a new start-up test. **Agent:** Codex / Claude. **Tier:** standard.
6. [ ] **Phase 6.** First hardware day on Testy. Hands-on with Dan and students, on today's code, never dispatched. Files: Testy's results log. **Agent:** none. **Tier:** high-risk.
7. [ ] **Phase 7.** Odometry survives a dead device (#56, #118, #119, #149). Steps 4 and 8 need Phase 6. Files: `drive/PhoenixOdometryThread.java`, `drive/SwerveDrive.java`, `drive/Module.java`, `drive/ModuleIO*.java`, `drive/GyroIO*.java`, a new guard class in `drive/`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
8. [ ] **Phase 8.** A camera cannot stop the robot program (#143). Files: `vision/VisionIO*.java`, `vision/Vision.java`, `vision/CameraTransformCheck.java`, tests. **Agent:** Codex / Claude. **Tier:** standard.
9. [ ] **Phase 9.** Reject bad vision numbers (#139, #140). Files: `vision/VisionProcessor.java`, `vision/Vision.java`, `vision/VisionConsumer.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
10. [ ] **Phase 10.** Recover from a restart in the middle of a match (#86). Needs Phase 9. Files: `vision/`, `auto/AutoSetup.java`, `drive/SwerveDrive.java`, `drive/GyroIOPigeon2.java`, `util/PhoenixUtil.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
11. [ ] **Phase 11.** Record power and brownouts. Files: `util/EnergyTracker.java`, `robot/MrtRobot.java`, `robot/RobotSetup.java`, `drive/GyroIO*.java`, `drive/ModuleIOTalonFX.java`, the match summary, tests. **Agent:** Codex / Claude. **Tier:** standard.
12. [ ] **Phase 12.** Set supply current limits on purpose. Needs a log from Phase 6. Files: `drive/` config and `ModuleIOTalonFX.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
13. [ ] **Phase 13.** CAN fault monitor, part 1: see it. Design approved Dec 23, 2026. **Do not start until Dan says to.** Needs Phases 5 and 7. Steps 1 and 2 are high-risk and are done with Dan. Files: `drive/CanBusIO*.java`, `drive/ModuleIO*.java`, `drive/GyroIO*.java`, a new pure rules class, the match summary, tests. **Agent:** Claude / Codex. **Tier:** standard.
14. [ ] **Phase 14.** Find and cut loop time. Needs a log from Phase 6, and Phase 7. Step 2 is high-risk and is done with Dan. Files: `util/LoggedTracer.java`, `mechanisms/`, `drive/ModuleIOTalonFX.java`, `drive/GyroIOPigeon2.java`, `drive/SwerveDrive.java`, tests. **Agent:** Codex / Claude. **Tier:** standard.
15. [ ] **Phase 15.** One owner for the field frame, and a tag-map check for each camera. High-risk because it changes how autos flip. Files: `util/AllianceFlipUtil.java`, `auto/AutoSetup.java`, `vision/TagMap.java`, `vision/Vision.java`, `vision/VisionProcessor.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
16. [ ] **Phase 16.** Beta 1 on a parked branch (replaces #57). Go or no-go on Jan 7. Files: `build.gradle`, `vendordeps/`, renames across `src/`. **Agent:** Claude / Codex. **Tier:** standard.
17. [ ] **Phase 17.** Event basics and correct docs (#144, #145, #146, #147). Files: `docs/`, `robot/`, `util/MatchSummaryWriter.java`, `mrtlib.gradle`. **Agent:** Codex / Claude. **Tier:** standard.

### Stage 2: build season (Jan 9 to the first event)

18. [ ] **Phase 18.** DriveToPose that stops where it should. Do this before anyone uses it at speed. Files: `auto/DriveToPose.java`, `vision/TagApproach.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
19. [ ] **Phase 19.** Measure the drive (#128), and Step 0 of the pit check. Pit check design approved Dec 24, 2026. **Do not start Step 0 until Dan says to.** Files: `drive/ModuleIO*.java`, `drive/SwerveDrive.java`, new package `check/`, tests, then a PR in the robot repo used for Step 0. **Agent:** Claude with Dan. **Tier:** high-risk.
20. [ ] **Phase 20.** Simple speed and acceleration limits. Needs the numbers from Phase 19. Files: `drive/SwerveDrive.java`, `drive/Module.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
21. [ ] **Phase 21.** Set vision trust from our own logs (#112, #113, #151). Needs Phases 7, 9 and 10. Files: `vision/VisionProcessor.java`, `vision/Vision.java`, `drive/SwerveDrive.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
22. [ ] **Phase 22.** CAN fault monitor, parts 2 and 3: bench faults, wiggle test and pre-match line. Needs Phase 13. Files: `drive/`, `robot/`, tests, then a PR in each robot repo that sends zero to its mechanisms in Utility mode. **Agent:** Claude with Dan. **Tier:** high-risk.
23. [ ] **Phase 23.** Pit check, version 1: the shared runner, and the swerve. Needs Phase 19's go-ahead. Files: `check/`, `drive/SwerveDrive.java`, `drive/ModuleIOSim.java`, tests, then a PR in each robot repo that sends zero to its mechanisms in Utility mode. **Agent:** Claude with Dan. **Tier:** high-risk.
24. [ ] **Phase 24.** A mechanism base that students can copy (#36, #120, #125, #127). Files: `mechanisms/`, `docs/how-to-add-a-mechanism.md`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
25. [ ] **Phase 25.** One "ready to play" list for the pit. Needs Phases 10, 15 and 22. Files: new class in `check/`, `robot/`, tests. **Agent:** Codex / Claude. **Tier:** standard.
26. [ ] **Phase 26.** CI that builds the robots and tests the real hardware classes. Files: `.github/workflows/build.yml` (Dan approves CI changes), tests. **Agent:** Claude / Codex. **Tier:** standard.
27. [ ] **Phase 27.** A report after every match. Try existing tools before writing one. Needs a log from Phase 6. Files: `docs/`. **Agent:** Claude / Codex. **Tier:** light.
28. [ ] **Phase 28.** Features for the actual game (#126). Planned after Jan 9, not before. Split it into standard and high-risk phases once the game is known. Files: `shooting/`, `drive/DriveCommands.java`, `vision/`. **Agent:** Claude with Dan. **Tier:** high-risk.
29. [ ] **Phase 29.** Pit check: the Look for mechanisms. The robot is disabled and nothing moves. Needs Phases 23 and 24. Files: `check/`, tests, then a PR in each robot repo with its list, rest angles and sensors. **Agent:** Claude / Codex. **Tier:** standard.
30. [ ] **Phase 30.** Pit check: rollers and flywheels. A person judges at first. Needs Phase 29. **Dan reads FIRST's safety manual and the 2027 event rules first.** Files: `check/`, `mechanisms/MechanismIOSim.java`, tests, then a PR in each robot repo with its order. **Agent:** Claude with Dan. **Tier:** high-risk.
31. [ ] **Phase 31.** Pit check: the first part that can fall. Needs Phase 30 and a real mechanism that homes itself. Files: `check/`, `mechanisms/MechanismIOSim.java`, `docs/how-to-add-a-mechanism.md`, tests, then a PR in that robot's repo with its nudge limit, drop test date and clear-to-move rule. **Agent:** Claude with Dan. **Tier:** high-risk.
32. [ ] **Phase 32.** Pit check: pairs of motors, and the other mechanisms. Needs Phase 31. Files: `check/`, tests, then a PR in each robot repo. **Agent:** Claude with Dan. **Tier:** high-risk.

**High-risk sittings with Dan:** A: 7 and 9. B: 10, 12 and the first two steps of 13. C: 15. D: 18 and 19. E: 20 and 21. F: 22 and 23. G: 24. H: 30 and 31. I: 32.

## Phase 5

1. In `MrtRobot.robotPeriodic`, stop dividing the nanosecond timestamp by `1e6`. Keep using a **logged** time so that a replay gives the same answer (`Logger.getTimestamp() / 1e9`).
2. Add a test that really starts an `MrtRobot`, runs 100 loops, and expects no false overruns and a low-battery alert only after 1.5 s.
3. Raise the CPU alert only when loops are late too (`base-m1`). Another team reports about 88% CPU on a healthy SystemCore, so today's 85% limit may always be on.

**Done when:** the new test fails on the old code and passes on the new.

## Phase 6

Follow phases 0 to 3 of Testy's own [first-day test plan](https://github.com/MRT3216/MRT3216-2027-Testy/blob/main/docs/first-day-test-plan.md). Those numbers belong to that plan, not to this one.

1. Write down the SystemCore type (alpha, beta or production), its image, and the CANivore firmware. On alpha 7 use **image 17**, because earlier images rebooted in matches. Use the file made for your type of unit. If it is the only working unit, **ask Dan before you flash it**.
2. Record: power-on to drivable in seconds, loop time, CPU, real odometry rate, and battery voltage next to a multimeter. SystemCore's own voltage reading is known to be off until the kickoff image.
3. Check the coupling sign (`drive-3`) on one left and one right module, in place of step 3b2 of Testy's plan. Robot disabled and on blocks. Hold the wheel so that it cannot roll, turn the module three full turns by hand, and watch that module's `drivePositionRad` in the log. The right sign gives almost no change. The wrong sign gives about 20 rad. Write down both numbers.
4. Check what happens after a motor reboots (`drive-17`). On a test branch with the Lib's own rate re-send removed, robot disabled, pull one drive motor's breaker, wait 5 s and put it back. See whether the signal rate returns by itself. Do the same for the Pigeon.
5. Bring home one log with 10 minutes of sitting still and 5 minutes of driving. Drive on blocks first. Go on the floor only after phase 3 of Testy's plan has passed, slowly, in a cleared area, with one person holding the disable.
6. Until image 2027.1.0, wait 30 s after disabling before switching off, or the end of the log can be lost.

**Done when:** the results log is filled in and the log opens in AdvantageScope.

## Phase 7

Make each step its own PR, so that one can wait without holding up the rest.

1. Average the delay only over signals whose status is OK, and cap the age at about 20 ms. Pass "this sample is good" out as a logged input, per signal.
2. Add the guard from #56.
   - Leave a module out while its samples are bad.
   - Reject a sample if the wheel moved farther than it could: top speed times the time since the sample just before it, plus about 2 cm. If that time is under 0.02 s, use 0.02 s.
   - **Always carry on from the newest position**, and never count the rejected jump. That way a module that comes back is used again at once.
   - With fewer than two good modules, hold the position.
3. When the gyro comes back, keep the heading that the robot had (`drive-2`). Do this together with #118.
4. Use the drive inversion for the coupling sign in all three places. CTRE's beta 1 does the same. Merge only if the Phase 6 check agrees.
5. Do not drive a module whose steer motor is dead (`drive-m1`).
6. While the gyro is out, let multi-tag vision correct the heading (`vision-m2`), but only when several frames agree. Merge this after Phase 9. It also changes `VisionProcessor`.
7. Before PR #149 merges, log the raw gyro link beside the debounced one. Phase 13 needs it.
8. If the Phase 6 check shows that Phoenix restores signal rates by itself, remove the Lib's re-send (`drive-17`), and leave it out of #118 too. If not, keep it but run it off the main loop.
9. Catch and report errors in the odometry thread, and raise an alert if it stops.

**Tests:** nine simulated TalonFX with one silenced: sample age stays under 20 ms. A dead module on a 4 m drive: distance within 5%. A module that drops out for 1 s and returns is used again, with no jump.

## Phase 8

1. Catch an exception from a camera read. Mark that camera disconnected, clear its frames, and raise a HIGH alert that names the camera and the reason. Keep it that way for at least 6 s. PhotonLib checks the version only every 5 s, so without the hold the alert would flash for one loop and vanish. The other cameras keep working.
2. Clear the old target when a camera dies (#143).
3. Raise an alert for a camera that sees several tags but never sends a multi-tag result (`vision-m3`).
4. Fix the mount check that reads about 360° for a perfect mount (`vision-9`).

**Tests:** publish a packet with the wrong version, as the review did. The robot keeps running and the alert stays on.

## Phase 9

1. Reject a frame if any number in its pose, time or tag distance is not finite (#139). The heading trust value is normally infinite on purpose, so allow that. Check it when it is a real number.
2. Check the range again after the alternate solve is chosen (#140).
3. Add a reject reason for "no 3D solve" (`vision-m3`). Today it is reported as a wrong heading, which points people at the gyro.

**Tests:** one case per number, and one where only the alternate solve is too far away.

## Phase 10

1. While disabled, set the heading from multi-tag vision when several frames agree (#86). Put this phase behind a flag for each robot, off by default, as #86 asks. The competition robot turns it on after it works on Testy.
2. **Ask Dan first, because #86 says never to do this while enabled.** If the code starts already enabled, allow one such correction, only while the robot is not turning. Update #86's test list to match.
3. If only the code restarted, bring the heading back without vision. The gyro's yaw is not enough, because the field heading is the yaw plus an offset that the code forgets. Save that offset to a small file at each pose reset. Use it only if the gyro kept its power: compare its `getUpTime()`, which stops counting at 255 s, with the age of the file. The first `hasResetOccurred()` after a start does not answer this. If in doubt, start at 0 and wait for vision.
4. If auto is entered twice in one real match (FMS attached, same match), do not reset the pose a second time. In practice every auto still resets it.
5. Log how long start-up took. When a device has failed all its tries, skip its other start-up steps. Give the other devices at least two tries each.
6. Correct #86: the driver's reset button on both robots is Menu, not Y.

**Tests:** in sim, restart while enabled and facing 90°, and drive forward: the direction is right. Test step 3 with a fake gyro, since the sim has none. Then repeat on Testy.

## Phase 11

The match summary already counts brownouts and keeps the lowest voltage. What is missing is who caused it and for how long.

1. Add the total length of the brownouts and the time under 8 V to the match summary.
2. Log the voltage at the Pigeon beside SystemCore's own reading.
3. Swerve motors log supply current only 10 times a second. Raise that to 50, so a short brownout shows who was pulling. Log the same for every mechanism motor.
4. Call `EnergyTracker`, and log the power distribution module. Its bus, ID and type are new fields in `RobotSetup`.

**Done when:** the match summary can say "4 brownouts, 0.9 s in total, 3.2 s under 8 V, lowest 6.4 V", and the log shows what each motor was drawing.

## Phase 12

A robot can brown out even on good batteries if nothing limits what the motors pull together. No issue covers this yet. #64 (easing off as the battery sags) is a separate job for later.

1. Make supply limits a required part of the drive config. Today the drive uses Phoenix's default: 70 A for each motor, then 40 A after 1 s.
2. Mechanism limits live in each robot repo today. Set a supply limit on every mechanism motor there, with a test that fails when one is missing. YAMS has `withSupplyCurrentLimit`.
3. Pick the numbers with Dan. Add up what all motors may pull at the same time, and check the voltage at that load in a Testy log. Supply limits protect the battery. Stator limits stop wheel slip. Both are needed.

## Phase 13

Build part 1 of the [design](design/can-health.md): background status read, frame age for each device before any debounce, what each swerve motor says about being enabled, four alerts, and match-summary fields. **The most important alert is "swerve motors not hearing enabled"**: it is the one that would have caught the 2026 fault. Also:

1. At boot, check the status of every signal-rate request and retry it a few times. Then compare the rate measured with the rate asked for. **Never retry while the robot is enabled.** Log the odometry rate, and alert under 90% while every device is answering (`drive-n1`). A silent device slows it too, and that has its own alert.
2. Ask for the CANcoder's position and velocity rates directly (`drive-11`).
3. Log battery voltage and brownouts beside each event, so the two are never confused.
4. The competition robot must switch to `DriveFactory` (#136). Until then it logs no CAN bus data at all.

**Tests:** all devices silent gives one alert, not 13. One device silent names that device. A slow loop gives none. Motors that say "disabled" for 0.18 s while enabled, with fresh data, give the not-enabled alert. A normal enable or disable gives none.

## Phase 14

Our 2026 robot used about 14 ms of each 20 ms loop while disabled. AdvantageKit's own logging was about 2 ms and robot code was about 12 ms. In the slow loops the drive was most often the biggest part.

1. Give each mechanism its own `LoggedTracer` stage. **Time the YAMS telemetry by itself.** Nobody can say today what it costs, because it runs inside each mechanism's own code.
2. Refresh all signals on a bus with **one** call per loop. Today each module makes four and the gyro makes three. Then check each device's own signals (`BaseStatusSignal.isAllGood`). Do not use the status of the shared call, or one dead device would mark all of them dead. Test it with one silent device.
3. Measure the first minute after start. Java is slow until it warms up. If Testy shows late loops there, run the drive and vision math while disabled, **with sim or replay IO and never with the real motors**. Stop it for good at the first enable.
4. Write a loop budget from the Phase 6 log, with an alert when a stage passes its share.

**Done when:** a Testy log shows 95% of loop work under 12 ms, or the slow stage is named.

## Phase 15

1. One class holds field length, width, symmetry and origin. `AllianceFlipUtil` and PathPlanner's `FlippingUtil` both read it, and so does the field-edge check in `VisionProcessor`, which assumes that the origin is in a corner.
2. WPILib 2027 beta moves the origin to the **center of the field, +X toward the blue wall**. Old poses convert with `x = L/2 - xOld`, `y = W/2 - yOld`, heading + 180°. L and W are the field length and width in meters. Today the code turns the driver's joystick around for red. After the change it turns it around for **blue**.
3. Stay on the old frame for alpha 7. At the switch, saved paths and practice tag maps must be converted. PathPlanner's own flip also assumes a corner origin, so wait for its version for the new frame.
4. Log the frame's name in every log.
5. Check each camera's stored tag map: the tag position that a multi-tag solve reports must match the code's map within about 2 cm and 1° (`vision-5`). Use only tags that were part of that solve. Alert and name the camera. Keep PhotonVision's "Always Do Single-Target Estimation" **off**, or this check gives false alarms.
6. The Lib, the robot code and every camera computer must change frame together.

**Tests:** fixed poses on both alliances, in both frames.

## Phase 16

1. Keep the port on its own branch. Do not merge it before every vendor library has a beta build: AdvantageKit, Phoenix, PathPlanner, PhotonLib and YAMS.
2. **Jan 7:** if all five exist, both robots build and Testy drives, move. Otherwise stay on alpha 7 and look again each Friday.
3. Skip alpha 8. Ask Dan first if a new SystemCore arrives with an image that cannot run alpha 7.

## Phase 17

1. One printed event card: who may deploy, how to hotfix, how to go back to the last good commit, and how to deploy with no internet. Practise the last two once on Testy.
2. Fix #144, #145, #146 and #147, each in its own PR. For #147 a new alert is not enough, because alpha 7 always returns a blank serial (`base-1`). When it is blank, read `/sys/firmware/devicetree/base/serial-number`, and check that on Testy.
3. When the branch name is missing, run the event checks but do not make the automatic commit. If there are uncommitted changes, stop and say to make a branch first. Ignore capital letters in the name. Show the tuning-mode alert from `MrtRobot` (`base-6`).
4. Add a log fallback to internal storage only together with a size cap and a cleanup (`base-2`). A full disk has stopped other teams' robots.
5. Correct the ShotSolver drag note (`auto-mech-m1`), the mechanism guide's testing section, and the dated parts of `elite-practices.md` and `systemcore-notes.md`.
6. A one-page student path: build, run the sim, deploy, open the log, change one constant and explain the result.

## Phase 18

1. Limit the starting speed to `min(vMax, sqrt(2 * aMax * distance))`, on start and when the target moves.
2. Limit the command's acceleration too, or the first step is a jerk. Set that limit near what the wheels can grip, about 8 to 10 m/s² until Phase 19 measures it. **Do not use `driveMaxAcceleration`.** In a simulation a 3 m/s² limit made the overshoot worse than today. Start the limiter from the robot's measured speed.
3. Add an output deadband that is separate from the finish tolerance (`auto-mech-m3`). Keep it at today's 2 cm until step 1 of Phase 21 is done, because today the pose jitters by more than 5 mm while the robot sits still. Then use 3 to 5 mm, and start moving again only when the error passes about 1 cm.
4. Add the heading override and a short settle time.
5. Use only tags whose printed face points toward the robot. Skip a tag if the straight path to its target passes through it (`vision-16`).

**Tests:** a simulated drive with 60 ms of delay and 10 m/s² of grip. Start at 3 m/s from 0.5, 0.7, 1.0, 1.4 and 2.0 m. Overshoot stays under 4 cm from 0.7 m and farther. From 0.5 m the wheels cannot stop in time, so it only has to be much better than today's 45 cm. Repeat with Testy's slow tag settings.

## Phase 19

1. Add a voltage call and a coast call to `ModuleIO` (#128), and a `SwerveDrive` call that runs one module while the others coast. Step 5 needs all three.
2. Give SysId a distance stop and a speed stop. Keep it out of the match auto chooser, with a small PR in each robot repo.
3. Measure on carpet: wheel radius, slip current, and top speed. Repeat when the tread wears.
4. Do not overwrite the Pigeon's mount calibration when no config is given (`drive-12`).
5. **Pit check Step 0:** first build safety rules 1 to 7 of the [design](design/pit-check.md) as a small command in `check/`, with tests, and rule 5 in the robot repo. Merge and test rule 5 on that robot before the first session. Phase 23 extends this command. Then do four sessions on blocks, under the people rules. If readings change by more than about 8% between visits, stop and decide again.

## Phase 20

1. Set the drive's top speed on both robots, and in their PathPlanner settings, from the Phase 19 measurement. Add a check that fails the robot's unit tests when the number is above what the motors can reach. On the robot it only raises an alert. **It never stops the boot.**
2. Limit acceleration from the measured slip current. Keep it simple.
3. Hold the wheel angles when the command is almost zero, under about 1 cm/s (`drive-m2`). The X-stop is also a zero-speed command, so let it still turn the wheels. Add a test for each.

## Phase 21

1. First set how far one good camera frame moves the pose. Today two tags at 2 m move it about 70% of the way to what the camera says. Aim for 5 to 15% for two close tags. Only the ratio between odometry trust and camera trust matters. That means an odometry trust of about 0.002 to 0.005 m.
2. Then keep newer corrections when an older frame arrives late (`vision-1`).
3. Then use the gyro's heading for the position from a single tag (`vision-3`). It needs Phase 10 first. Use it only while the heading check agrees to about 0.5°, because a heading error does more harm the farther the tag is.
4. Then fit the camera trust to our own logs, by distance and tag angle (#112). Until this is done, a single tag at 2 m moves the pose only about 2%.
5. Compare multi-tag poses with the gyro (`vision-11`). Log the difference first. Reject a frame only while the heading check has recently agreed. **Always pass the frame to the heading check**, even when it is rejected, or Phase 10 cannot fix a wrong heading.
6. For a single tag, test both solves and every allowed tag, then pick the best one that passes (`vision-6`, `vision-m6`).
7. Raise an alert when most frames are rejected for a wrong heading (`vision-4`). Debounce the camera-disconnect alert (#113).
8. Add a position measured from one tag for the last meter (`vision-18`).

Leave out `vision-8` for now. It needs the PhotonVision setting that Phase 15 needs off, and it only matters once a robot fills in its allowed-tag list.

**Tests:** #151 with the real estimator: a wheel slip, a camera dropout and a frame that is too old. A second test has a good fast camera and a weak slow one taking turns. It must fail on today's code.

## Phase 22

Follow parts 2 and 3 of the [design](design/can-health.md). The bench session comes first. Delete any alert that the bench shows cannot work. A CAN alert is only cleared after a repair and the hard-drive check, because a robot at rest or on blocks can look fine.

## Phase 23

Follow version 1 of the [design](design/pit-check.md). Every safety rule that applies to the swerve has a test before the first run on a robot. Build the runner so that mechanisms can be added in Phases 29 to 32.

In each robot repo, Utility mode sends **zero to every mechanism on every loop**, enabled or disabled. Sending nothing is not enough. **Test:** set a goal while disabled, switch to Utility mode, enable, and expect no movement.

## Phase 24

1. A base class with the safe command shape of `BenchMechanism`.
2. A connected flag and a reboot flag in every mechanism's inputs (#125, #120). A reboot marks the position as not trusted. Also log torque current at 50 Hz or faster, motor turns, brake setting, soft limits and any absolute encoder. Log the same for each second motor, and give it the same stator limit as the first when the robot starts.
3. A homing helper. Soft limits are ignored only while homing, with Phoenix's per-request `IgnoreSoftwareLimits` and not a configuration write. Log the old position just before it is reset. If homing is cut short, the position is not trusted, and no position goal moves that mechanism in any mode until it is homed, or put at rest and the code restarted. **Tests:** cut homing short, then command past the limit. Restart the code with the mechanism part way up.
4. A velocity mechanism for rollers and a flywheel.
5. State the unit of every gain, and read it back in a test. Make a supply current limit a required value.
6. On enable the motor stays stopped until the first command, as `BenchMechanism` does now. The first motion starts from the measured position, so it does not jump. If an arm would fall, a robot may choose to hold its position on enable. That is off by default, needs a trusted position, and is never used in Utility mode. Phases 30 to 32 need this step.

**Done when:** a student adds a new mechanism from the guide in under a day.

## Phase 25

One list with GO or NO-GO: devices present, firmware, battery, tag maps, heading set, auto chosen, alliance known, tuning off, log space, and the last match's CAN faults. It **never** blocks enabling.

## Phase 26

1. Build Testy against each Lib PR. The competition robot's repo is private, so its build against the newest Lib runs in that repo's own CI. **Never put its code or an access token in this public repo.**
2. Test the real `ModuleIOTalonFX` and odometry thread with Phoenix's simulated devices. They work without hardware.
3. Run one scripted auto in sim, and replay a robot log to the same answer.

## Phase 27

1. Try team 3061's log analyzer and team 6829's Flashpoint on one Testy log. Neither is confirmed to read 2027 logs yet, so wait until after Jan 16.
2. Make our own log tools read 2027 logs, in their own repo and PR. AdvantageKit renamed the match-mode and clock entries.
3. Write our own only if neither fits.

## Phase 28

Choose after the game is known. Ready to start: a correct "aimed" check and drag number in `ShotSolver`, then its heading rate, which is up to 38% off (`auto-mech-16`). After that comes an aim command that uses the rate (#126, `drive-9`), a shot map, and object detection. The aim command is drive control and is done with Dan.

## Phase 29

Build the Look in the [design](design/pit-check.md) as its own command that runs while disabled. It only reads. Aim to have this and Phase 30 before the first event.

**Done when:** a missing second motor, a coast setting and a wrong rest angle are each named in a test, and no test sees any output.

## Phase 30

1. Rollers and flywheels only, because nothing can fall. Start by watching: the screen names the part and a person judges. Then add the fixed limits.
2. Feeders stay at zero while a flywheel turns. A game piece seen by a sensor stops the run.

**Done when:** a dead or jammed roller is named in a test, letting go stops everything, and one robot has done a healthy run with a mentor.

## Phase 31

1. Add friction, weight and signed current to `MechanismIOSim`.
2. Build the nudge, homing, the drop test and one slow sweep, and first run them on the robot in that same order, with a mentor. No sweep until the drop test passes.
3. Print and log friction and load, but do not judge them. Version 3 starts for each mechanism after five healthy runs on five different days.

**Done when:** every case in the design's "Tests must show zero output" list passes, and a planted fault names only that part.

## Phase 32

Measure how two healthy motors share the work before judging it. In the drop test, try every combination of parked and moving parts together before the check uses it.

**Done when:** a dead second motor is named in a test, and two healthy motors never give a FAIL.

## Later (after the season)

Swerve on SystemCore's own CAN FD bus (**needed for 2028**, when FIRST ends the CANivore's extra-bus rule), Commands v3, wheel-force feedforward behind a flag, tilt-scaled odometry, skid detection (#62), and easing off as the battery sags (#64).

## Not this season

A full setpoint generator, Choreo as a second path follower, our own physics simulator, a separate filter per tag, QuestNav, constrained SolvePnP, BLine, a battery model, a robot template repo, and new work on the Java 17 subset. We found no real-robot proof that they help, or they cost more time than we have.
