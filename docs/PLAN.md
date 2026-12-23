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

**Rules for this plan**

- At most three code tasks at once. High-risk phases are done with Dan, grouped into sittings.
- If time runs out before kickoff (Saturday, Jan 9), drop phases in this order: 16, 14, 13. Never drop 5 to 10.
- **Feature freeze on Jan 7.** After that, only fixes until the game is known.
- The two headline features are the **CAN fault monitor** (Phases 13 and 22,
  [design](design/can-health.md)) and the **pit check** (Phases 19 and 23,
  [design](design/pit-check.md)). Both designs need Dan's yes before their first phase starts.

### Stage 1: before kickoff (to Jan 9)

5. [ ] **Phase 5.** Fix the robot clock (#142) and test start-up. Do this first. Files: `robot/MrtRobot.java`, a new start-up test. **Agent:** Codex / Claude. **Tier:** standard.
6. [ ] **Phase 6.** First hardware day on Testy. Hands-on with Dan and students, on today's code, never dispatched. Files: Testy's results log. **Agent:** none. **Tier:** high-risk.
7. [ ] **Phase 7.** Odometry survives a dead device (#56, #118, #119, #149). Files: `drive/PhoenixOdometryThread.java`, `drive/SwerveDrive.java`, `drive/Module.java`, `drive/ModuleIOTalonFX.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
8. [ ] **Phase 8.** A camera cannot stop the robot program (#143). Files: `vision/VisionIOPhotonVision.java`, `vision/Vision.java`, `vision/CameraTransformCheck.java`, tests. **Agent:** Codex / Claude. **Tier:** standard.
9. [ ] **Phase 9.** Reject bad vision numbers (#139, #140). Files: `vision/VisionProcessor.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
10. [ ] **Phase 10.** Recover from a restart in the middle of a match (#86). Files: `vision/`, `drive/GyroIOPigeon2.java`, `util/PhoenixUtil.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
11. [ ] **Phase 11.** Record power and brownouts. Files: `util/EnergyTracker.java`, `robot/MrtRobot.java`, the match summary, tests. **Agent:** Codex / Claude. **Tier:** standard.
12. [ ] **Phase 12.** Set supply current limits on purpose (part of #64). Files: `drive/` config and `ModuleIOTalonFX.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
13. [ ] **Phase 13.** CAN fault monitor, part 1: see it. Needs Phase 5. Files: `drive/CanBusIO*.java`, `drive/ModuleIO*.java`, `drive/GyroIO*.java`, a new pure rules class, tests. **Agent:** Claude / Codex. **Tier:** standard.
14. [ ] **Phase 14.** Find and cut loop time. Needs a log from Phase 6. Files: `util/LoggedTracer.java`, `mechanisms/`, `drive/ModuleIOTalonFX.java`, tests. **Agent:** Codex / Claude. **Tier:** standard.
15. [ ] **Phase 15.** One owner for the field frame, and a tag-map check for each camera. Files: `util/AllianceFlipUtil.java`, `auto/AutoSetup.java`, `vision/TagMap.java`, `vision/Vision.java`, tests. **Agent:** Claude / Codex. **Tier:** standard.
16. [ ] **Phase 16.** Beta 1 on a parked branch (replaces #57). Go or no-go on Jan 7. Files: `build.gradle`, `vendordeps/`, renames across `src/`. **Agent:** Claude. **Tier:** standard.
17. [ ] **Phase 17.** Event basics and correct docs (#144, #145, #146, #147). Files: `docs/`, `robot/`, `mrtlib.gradle`. **Agent:** Codex / Claude. **Tier:** standard.

### Stage 2: build season (Jan 9 to the first event)

18. [ ] **Phase 18.** DriveToPose that stops where it should. Do this before anyone uses it at speed. Files: `auto/DriveToPose.java`, `vision/TagApproach.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
19. [ ] **Phase 19.** Measure the drive (#128), and Step 0 of the pit check. Files: `drive/ModuleIO*.java`, `drive/SwerveDrive.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
20. [ ] **Phase 20.** Simple speed and acceleration limits. Needs the numbers from Phase 19. Files: `drive/SwerveDrive.java`, `drive/Module.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
21. [ ] **Phase 21.** Set vision trust from our own logs (#112, #113, #151). Needs Phases 7, 9 and 10. Files: `vision/VisionProcessor.java`, `vision/Vision.java`, `drive/SwerveDrive.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
22. [ ] **Phase 22.** CAN fault monitor, parts 2 and 3: bench faults, wiggle test and pre-match line. Files: `drive/`, `robot/`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
23. [ ] **Phase 23.** Pit check, version 1, swerve only. Needs Phase 19's go-ahead. Files: new package `check/`, `drive/ModuleIOSim.java`, tests. **Agent:** Claude with Dan. **Tier:** high-risk.
24. [ ] **Phase 24.** A mechanism base that students can copy (#36, #120, #125, #127). Files: `mechanisms/`, `docs/how-to-add-a-mechanism.md`, tests. **Agent:** Claude / Codex. **Tier:** standard.
25. [ ] **Phase 25.** One "ready to play" list for the pit. Files: new class in `check/`, `robot/`, tests. **Agent:** Codex / Claude. **Tier:** standard.
26. [ ] **Phase 26.** CI that builds both robots and tests the real hardware classes. Files: `.github/workflows/build.yml` (Dan approves CI changes), tests. **Agent:** Claude. **Tier:** standard.
27. [ ] **Phase 27.** A report after every match. Try existing tools before writing one. Files: `docs/`. **Agent:** Claude. **Tier:** light.
28. [ ] **Phase 28.** Features for the actual game (#126). Planned after Jan 9, not before. Files: `shooting/`, `drive/DriveCommands.java`, `vision/`. **Agent:** Claude / Codex. **Tier:** standard.

**High-risk sittings with Dan:** A: 7 and 9. B: 10 and 12. C: 18 and 19. D: 20 and 21. E: 22 and 23.

## Phase 5

1. In `MrtRobot.robotPeriodic`, stop dividing the nanosecond timestamp by `1e6`. Keep using a **logged** time so that a replay gives the same answer (`Logger.getTimestamp() / 1e9`).
2. Add a test that really starts an `MrtRobot`, runs 100 loops, and expects no false overruns and a low-battery alert only after 1.5 s.
3. Raise the CPU alert only when loops are late too (`base-m1`). Another team reports about 88% CPU on a healthy SystemCore, so today's 85% limit may always be on.

**Done when:** the new test fails on the old code and passes on the new.

## Phase 6

Follow Testy's first-day test plan, phases 0 to 3.

1. Write down the SystemCore type (alpha, beta or production), its image, and the CANivore firmware. On alpha 7 use **image 17**: earlier images rebooted in matches. Never reflash the only working unit.
2. Record: power-on to drivable in seconds, loop time, CPU, real odometry rate, and battery voltage next to a multimeter. SystemCore's own voltage reading is known to be off until the kickoff image.
3. Check the coupling sign (`drive-3`) on one left and one right module: hold the wheel still, turn the module three times by hand, and read the drive position. It should not change.
4. Bring home one log with 10 minutes of sitting still and 5 minutes of driving.
5. Until image 2027.1.0, wait 30 s after disabling before switching off, or the end of the log can be lost.

**Done when:** the results log is filled in and the log opens in AdvantageScope.

## Phase 7

1. Average the delay only over signals whose status is OK, and cap the age at about 20 ms. Pass "this sample is good" out as a logged input, per signal.
2. Leave a module out of odometry when its samples are bad. With fewer than two good modules, hold the position. Reject a jump that is larger than the wheel could travel in the time between samples (at least 0.02 s) plus about 2 cm. That allowance must not grow while samples keep being rejected.
3. When the gyro comes back, keep the heading that the robot had (`drive-2`). Do this together with #118.
4. Use the drive inversion for the coupling sign in all three places. CTRE's beta 1 does the same. Merge only after the bench check in Phase 6.
5. Do not drive a module whose steer motor is dead (`drive-m1`).
6. While the gyro is out, let multi-tag vision correct the heading (`vision-m2`).
7. Before PR #149 merges, log the raw gyro link beside the debounced one. Phase 13 needs it.
8. Remove the rate re-send after a motor reset (`drive-17`), once a bench power-cycle shows that Phoenix restores the rates.
9. Catch and report errors in the odometry thread, and raise an alert if it stops.

**Tests:** nine simulated TalonFX with one silenced: sample age stays under 20 ms. A dead module on a 4 m drive: distance within 5%.

## Phase 8

1. Catch an exception from a camera read. Mark that camera disconnected, clear its frames, and raise a HIGH alert that names the camera and the reason. The other cameras keep working.
2. Clear the old target when a camera dies (#143).
3. Add a reject reason for "no 3D solve", and an alert for a camera that sees several tags but never sends a multi-tag result (`vision-m3`).
4. Fix the mount check that reads about 360° for a perfect mount (`vision-9`).

**Tests:** publish a packet with the wrong version, as the review did. The robot keeps running.

## Phase 9

1. Reject a frame if any number in its pose, time or tag distance is not finite (#139). The heading trust value is infinite on purpose, so do not test that one.
2. Check the range again after the alternate solve is chosen (#140).

**Tests:** one case per number, and one where only the alternate solve is too far away.

## Phase 10

1. While disabled, set the heading from multi-tag vision when several frames agree (#86).
2. If the code starts already enabled, allow one such correction. If only the code restarted and the gyro did not, keep the gyro's yaw instead of setting it to 0.
3. If auto is entered twice in one match, do not reset the pose a second time.
4. Log how long start-up took. After one device on a bus times out, stop retrying the rest five times each.
5. Correct #86: the driver's reset button on both robots is Menu, not Y.

**Tests:** in sim, restart while enabled and facing 90°, and drive forward: the direction is right. Then repeat on Testy.

## Phase 11

1. Log lowest battery voltage, time under 8 V, and the number and length of brownouts. Put them in the match summary.
2. Log the voltage at the Pigeon or a TalonFX beside SystemCore's own reading.
3. Call `EnergyTracker`, and log the power distribution module.
4. Log supply current per motor, so a brownout shows who was pulling.

**Done when:** one line in the match summary can say "4 brownouts, lowest 6.4 V".

## Phase 12

1. Make supply limits a required part of the drive config. Today the drive silently uses Phoenix's default.
2. Add the same required value to the mechanism config, with a test that fails when it is missing.
3. Pick the numbers with Dan from a Phase 6 log. Supply limits protect the battery. Stator limits stop wheel slip. Both are needed.

## Phase 13

Build part 1 of the [design](design/can-health.md): background status read, frame age for each device before any debounce, three alerts, and match-summary fields. Also:

1. Check the status of every signal-rate request, retry it, then compare the rate measured with the rate asked for. Log the odometry rate and alert under 90% (`drive-n1`).
2. Ask for the CANcoder's position and velocity rates directly (`drive-11`).
3. Log battery voltage and brownouts beside each event, so the two are never confused.

**Tests:** all devices silent gives one alert, not 13. One device silent names that device. A slow loop gives none.

## Phase 14

Our 2026 robot used about 14 ms of each 20 ms loop while disabled. Logging was about 2 ms. Do not start by cutting logs.

1. Give each mechanism its own `LoggedTracer` stage, so a slow one has a name.
2. Refresh all signals on a bus with **one** call per loop. Today each module makes four and the gyro up to three.
3. Measure the first minute after boot. Java is slow until it warms up. If Testy shows late loops there, exercise the drive and vision code while disabled.
4. Write a loop budget from the Phase 6 log, with an alert when a stage passes its share.

**Done when:** a Testy log shows 95% of loop work under 12 ms, or the slow stage is named.

## Phase 15

1. One class holds field length, width, symmetry and origin. `AllianceFlipUtil` and PathPlanner's `FlippingUtil` both read it.
2. WPILib 2027 beta moves the origin to the **center of the field, +X toward the blue wall**. Old poses convert with `x = L/2 - xOld`, `y = W/2 - yOld`, heading + 180°. The driver's flip is then for **blue**. Stay on the old frame for alpha 7, behind this class, so the switch is one change.
3. Log the frame's name in every log.
4. Check each camera's stored tag map: the camera's tag position from a multi-tag solve must match the code's map within about 2 cm and 1° (`vision-5`). Alert and name the camera. The Lib, robot code and every coprocessor must change frame together.

**Tests:** fixed poses on both alliances, in both frames.

## Phase 16

1. Keep the port on its own branch. Do not merge it before every vendor library has a beta build: AdvantageKit, Phoenix, PathPlanner, PhotonLib and YAMS.
2. **Jan 7:** if all five exist, both robots build and Testy drives, move. Otherwise stay on alpha 7 and look again each Friday.
3. Skip alpha 8. Ask Dan first if a new SystemCore arrives with an image that cannot run alpha 7.

## Phase 17

1. One printed event card: who may deploy, how to hotfix, how to go back to the last good commit, and how to deploy with no internet. Practise the last two once on Testy.
2. Fix #144, #145, #146 and #147, each in its own PR.
3. Treat a missing branch name as an event deploy, ignore capital letters in the name, and show the tuning-mode alert from `MrtRobot` (`base-6`).
4. Add a log fallback to internal storage only together with a size cap and a cleanup (`base-2`). A full disk has stopped other teams' robots.
5. Correct the ShotSolver drag note (`auto-mech-m1`), the mechanism guide's testing section, and the dated parts of `elite-practices.md` and `systemcore-notes.md`.
6. A one-page student path: build, run the sim, deploy, open the log, change one constant and explain the result.

## Phase 18

1. Limit the starting speed to `min(vMax, sqrt(2 * aMax * distance))`, on start and when the target moves. Limit the command's acceleration too, or the first step is a jerk.
2. Use a small output deadband (3 to 5 mm), separate from the finish tolerance (`auto-mech-m3`).
3. Add the heading override and a short settle time.
4. When choosing a tag, prefer one in front of the robot (`vision-16`).

**Tests:** start at 3 m/s from 0.5, 0.7, 1.0, 1.4 and 2.0 m. Overshoot stays under 3 cm wherever the wheels could physically stop.

## Phase 19

1. Add a voltage call and a coast call to `ModuleIO` (#128).
2. Give SysId a distance stop and a speed stop. Keep it out of the match auto chooser.
3. Measure on carpet: wheel radius, slip current, and top speed. Repeat when the tread wears.
4. Do not overwrite the Pigeon's mount calibration when no config is given (`drive-12`).
5. **Pit check Step 0:** four sessions on blocks. If readings change by more than about 8% between visits, stop and decide again.

## Phase 20

1. Stop the boot if the drive's top speed is set above what its motors can reach.
2. Limit acceleration from the measured slip current. Keep it simple.
3. Hold the wheel angles when the command is almost zero (`drive-m2`).

## Phase 21

1. First set how far a good frame moves the pose: about 5 to 15%. Only the ratio of the two trust values matters.
2. Then keep newer corrections when an older frame arrives late (`vision-1`).
3. Then use the gyro's heading for the position from a single tag (`vision-3`). It needs Phase 10 first, because it stops helping at about 1° of heading error at 2 m.
4. Compare multi-tag poses with the gyro (`vision-11`), and keep the allowed tags when one is not allowed (`vision-8`).
5. Check "Always Do Single-Target Estimation" on each camera and record it.

**Tests:** #151 with the real estimator: a wheel slip, a camera dropout and a late frame. Compare before and after on Testy logs.

## Phase 22

Follow parts 2 and 3 of the [design](design/can-health.md). The bench session comes first. Delete any alert that the bench shows cannot work.

## Phase 23

Follow version 1 of the [design](design/pit-check.md). Every safety rule in it has a test before the first run on a robot.

## Phase 24

1. A base class with the safe command shape of `BenchMechanism`.
2. A connected flag and a reboot flag in every mechanism's inputs (#125, #120). A reboot marks the position as not trusted.
3. A homing helper. Soft limits are off only while homing. This step is high-risk and is done with Dan.
4. A velocity mechanism for rollers and a flywheel.
5. State the unit of every gain, and read it back in a test.
6. On enable, hold the present position until the first command.

**Done when:** a student adds a new mechanism from the guide in under a day.

## Phase 25

One list with GO or NO-GO: devices present, firmware, battery, tag maps, heading set, auto chosen, alliance known, tuning off, log space, and the last match's CAN faults. It **never** blocks enabling.

## Phase 26

1. Build both robot repos against a Lib PR.
2. Test the real `ModuleIOTalonFX` and odometry thread with Phoenix's simulated devices. They work without hardware.
3. Run one scripted auto in sim, and replay a robot log to the same answer.

## Phase 27

1. Try team 3061's log analyzer and team 6829's Flashpoint on one Testy log.
2. Make our own log tools read 2027 logs. AdvantageKit renamed the match-mode and clock entries.
3. Write our own only if neither fits.

## Phase 28

Choose after the game is known. Ready to start: a correct "aimed" check and drag number in `ShotSolver`, an aim command that uses its heading rate (#126), a shot map, and object detection.

## Later (after the season)

Swerve on SystemCore's own CAN FD bus (**needed for 2028**, when FIRST ends the CANivore's extra-bus rule), Commands v3, wheel-force feedforward behind a flag, tilt-scaled odometry, skid detection (#62), and easing off as the battery sags (#64).

## Not this season

A full setpoint generator, Choreo as a second path follower, our own physics simulator, a separate filter per tag, QuestNav, constrained SolvePnP, BLine, a battery model, a robot template repo, and new work on the Java 17 subset. We found no real-robot proof that they help, or they cost more time than we have.
