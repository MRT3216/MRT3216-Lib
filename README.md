# MRT3216-Lib

Shared robot code for FRC Team 3216, used by MRT3216-2027-Testy and the 2027 competition robot.

- WPILib **2027.0.0-alpha-7** (Systemcore), Java 25, Commands v2
- AdvantageKit for logging and replay, Phoenix 6 swerve, PhotonVision and Limelight vision,
  PathPlanner autos, YAMS mechanisms

Robot-specific things (CAN IDs, gear ratios, camera mounts, button bindings, autos) live in each
robot repo. Code that more than one robot would copy lives here.

## What is in it

| Package | What it gives you |
|---|---|
| `drive` | `SwerveDrive` subsystem (AdvantageKit TalonFX swerve template), `SwerveConfig` built from Tuner X constants, real and sim module/gyro IO, `DriveFactory` (builds the drive for real, sim or replay), 250 Hz odometry thread, `DriveCommands` (joystick drive, drive at angle, face a point, characterization) |
| `vision` | `Vision` subsystem for any number of cameras; IOs for PhotonVision (real and sim) and Limelight that report raw camera data only; `VisionProcessor`, the unit-tested rules that accept or reject each pose and set its trust; `CameraTransformCheck` for proving a camera's CAD mount; `TagMap` (official or practice AprilTag layout from `deploy/apriltags/`), `TagMapInterlock` (a practice map can never steer the robot on a real field) and `TagApproach` (drive-to-nearest-tag target) |
| `auto` | `AutoSetup` (PathPlanner `AutoBuilder`, pathfinding, logged chooser), `DriveToPose` |
| `mechanisms` | `MechanismIO` (hardware boundary), `MechanismIOYams`, `MechanismIOSim`, `MotorInputs` (log a YAMS motor as AdvantageKit inputs), `MechanismTelemetry`, `BenchMechanism` (reference mechanism); see [`docs/how-to-add-a-mechanism.md`](docs/how-to-add-a-mechanism.md) |
| `shooting` | `ShotSolver`: where to aim a launcher while driving (phase delay, launcher offset, time-of-flight lookahead, aim-rate feedforward, range check), unit tested, not wired to any robot yet |
| `util` | `AllianceFlipUtil`, `LoggedTunableNumber`, `ControllerUtil`, `GeometryUtil`, `EnergyTracker`, `PhoenixUtil`, `LoggedTracer`, `MatchSummary`, `ImuMountCheck` |

Every subsystem follows the AdvantageKit IO pattern: hardware is read into an `@AutoLog` inputs
object, and all decisions are made from those logged inputs, so a log replays exactly.

## Vision rules in short

- The gyro owns heading: vision never changes it (heading std dev is infinite). The two exceptions, off
  unless the robot asks for them, are `Vision.correctHeadingAfterRestart()`: once, after a restart mid-match, and
  `Vision.correctHeadingWhileDisabled()`: while the robot is disabled and stands still, see below.
- Multi-tag poses are trusted by `k * d^2 / n`; single-tag poses pick whichever of the two
  possible solutions matches the gyro, and are rejected if neither does.
- Every rejected pose is logged with its reason (`Vision/Camera<i>/RejectReasons`), so a camera
  whose poses are all thrown out is obvious in AdvantageScope.
- A camera with `logOnly` set is processed and logged but never fused. Testy's Limelight starts
  this way so it can be compared with PhotonVision against the same ground truth.
- Every `k` and limit is a tunable number under `/Tuning/Vision` (with tuning mode on).

### Where the robot stands before a match (`StartPosition`)

With `vision.correctHeadingWhileDisabled()` and a `StartPosition` whose `periodic()` runs every loop, the robot may
be placed at any angle. `Drive/HeadingSource` says where its heading comes from:

- `GUESS`: the start of the chosen auto or, without one, facing away from our drivers. Made again when the auto or
  the alliance changes, until the robot is first enabled.
- `CAMERAS`: at least half a second of steady views of two or more tags, from one camera and with no other camera
  against it. Once the robot was enabled they replace only a guess, as a camera can be knocked in a match. After a
  restart of the code while the robot is enabled, this waits for the next disable. To correct the heading before that,
  the robot also has to call `correctHeadingAfterRestart()`, which then works only while enabled. The cameras set the
  heading once after such a restart, by one of the two.
- `DRIVER`: the heading button (`drive.setPose`), also when it is pressed during auto. The cameras can't turn it. Once they agree with it, it is `DRIVER_CONFIRMED`: the light
  can be green then, but they still can't turn it. If the robot is turned afterwards without the gyro noticing, the
  light says `CHECK HEADING`: press the button again.
- `AUTO`: an auto set the pose to its start. PathPlanner's autos do; an auto of your own calls `drive.setPoseForAuto`.

`GUESS`, `DRIVER` and `AUTO` are meant for one alliance. If ours turns out to be the other one, such a heading no
longer counts and becomes a new guess, but only until the robot is first enabled. After that no start is assumed until
the code restarts: the heading stays and the light is red. In a match the robot is not at its start any more, also not
after a restart of the code while enabled, and a Driver Station that restarts can say the wrong alliance for a while.

So restart the code before each match, as a battery swap does. Without a restart, the heading of the last match stays
and the cameras don't turn it. Then place the robot facing away from our drivers, press the heading button, and turn
it to its start.

If the code restarts while the robot is disabled in the middle of a match, that looks like before a match: the robot
is taken to be at its auto's start. The cameras can correct the heading only while it is still disabled. In teleop the
driver has to press the heading button.

`Dashboard/Start/Color` and `Message` tell the drive team whether auto can start from there:

- Green, `READY`: the cameras saw the robot in the last 2 seconds, while disabled and since the last enable, each camera
  whose picture is used, within 1 m and 5 degrees of its start, and by its wheels and gyro it is still there. Turned
  with the cameras covered and without the gyro noticing, it can stay green for up to 2 seconds. No view since then is
  more than 4 degrees from our heading; after one that is, of any camera, it takes a second of good ones to be green
  again. If our heading was set or corrected after it, or the gyro noticed a turn, half a second is enough. One camera
  that is steadily wrong is believed. A second one that sees two tags less than about twice a second can say so too
  late: green comes first then.
- Yellow: nobody has checked (`NO TAG SEEN`, `CAMERAS DISAGREE`), the cameras are not sure yet (`CHECKING HEADING`, for
  half a second after our heading was set, and for up to 1.5 seconds after a turn that the gyro missed), or the auto is
  no PathPlanner auto with a start (`START NOT KNOWN`).
- Red, `TURN TO START`: turned more than 5 degrees from its start. An auto that sets the pose to its start keeps
  that whole angle, and so does teleop. Turn the robot.
- Red, `CHECK HEADING`: the cameras see another heading than ours and may not change it, or ours was set for the other
  alliance. Place the robot facing away from our drivers and press the heading button. If that does not help, a
  camera's mount is off.
- Also red: no alliance, no auto chosen on a field, too far from the start, or at the other end of the field.

Nothing of this changes what an auto does, unless the robot takes its autos from
`startPosition.autosFromHere(DriveToPose.Config.defaults())`: call that once at boot, and return its `get()` from
`getAutonomousCommand()`. `TURN TO START` is then gone, because such an auto begins where the robot really stands:

- It drives straight to the start of its path, for 3 seconds at most and around nothing, and then follows the path.
  It does not set the pose, also when the auto says "reset odometry".
- More than 1 m from its start, or without an alliance, it stands still. If the alliance changes while it runs, it
  stops for good. `Dashboard/Start/StandsStill` and the alert say why.
- Without a heading from the cameras it takes the robot to stand at its start, as an auto does without this. A robot
  that was placed wrong then drives wrong; the light was yellow.
- After an auto that was cut off, the robot goes by where that left it, whatever the field or the cameras say: over
  1 m from its start it stands still. Nobody has moved it in a match. In practice without tags in view, put it back
  and enable teleop once, or restart the code while disabled; else it stands still. An
  auto that begins for the other alliance takes it as placed anew.
- When the code restarts while the robot is enabled, an auto stands still (`POSITION NOT KNOWN`), unless the cameras
  gave it a heading. Teleop, once enabled, allows the next auto.
- An auto that was cut off within 1 m of its start runs again, from where it really is. So does one that ended there.
- Don't schedule the chooser's command itself any more: the scheduler throws.

What this does not cover:

- An auto without a starting pose has no distance check: it runs at every enable, also after it was cut off.
- A robot that does not use `autosFromHere`: its auto starts over at every enable, also with an unknown alliance, goes
  on when the alliance changes, and is not stopped at a disable if its command may run while disabled.
- The light is not green (`CHECKING HEADING`, `CHECK HEADING`) and someone enables auto anyway: it drives by our heading.
- The code restarts in the disabled moment after an auto was cut off. That looks like a normal start, so without
  tags in view the next auto takes the robot to stand at its start.

The sticks of the drive commands in `DriveCommands` do nothing during auto. `joystickDriveAtAngle` and
`joystickDriveFacingPoint` still turn the robot to their heading then, so don't make one the default command of the
drive if the robot must stand still. Buttons are the robot's own: bind them so that they do nothing in auto either.

The design and the step-by-step tuning procedure (calibration, mount check, measuring `k`) are in
the 2027 vision review doc.

## How robots use it

A robot repo adds this repo as a **git submodule** at `lib/`, and its `build.gradle` has:

```groovy
apply from: 'lib/mrtlib.gradle'
```

That compiles the lib's source files as part of the robot. There is no jar to publish: an edit
under `lib/` is in the next build and deploy, and the debugger steps into lib code.

`mrtlib.gradle` also stops the build with a clear message if `lib/` was never checked out, or if
the robot's `vendordeps/` versions differ from the lib's.

### Portable subset for WPILib 2026

Check out the Lib submodule at `lib/` and apply this script in the robot's `build.gradle`
after the Java plugin:

```groovy
apply from: 'lib/mrtlib-portable.gradle'
```

This adds the Java 17 sources in `src/portable/java`. They include `LowBatteryMonitor`,
`CollisionDetector`, `ImuMountCheck`, `RateHistory`, `SystemLoadRules`,
`MatchSummaryWriter`, and `VisionParams`. The robot uses its own WPILib and vendordeps.
Use this script on its own for WPILib 2026. The full 2027 integration already includes
these sources. Lib's standalone build also compiles them with `--release 17` and an
independent classpath.

If your robot's Spotless targets scan the whole repository, add `lib/**` to the
exclusions for those targets so imported files keep Lib's formatting policy.

### Robot start-up (`org.mrt3216.lib.robot`)

A robot's `Robot` extends `MrtRobot`, passes a `RobotSetup` (name, mode, tuning mode, expected
controller serial, its `BuildConstants`) and builds its `RobotContainer` in `createBody()`. The base
sets up AdvantageKit logging for real, sim and replay; records robot and Lib git metadata; runs the
wrong-robot serial check, command logging, `LoggedTracer` and a low-battery alert. Design:
`docs/design/robot-base.md`.

`mrtlib.gradle` also guards event deploys (branch names starting with `event`): it refuses to
deploy while `tuningMode` is true (`-PallowTuningMode` overrides) or while `lib/` has uncommitted
changes (`-PallowDirtyLib` overrides), then commits the robot repo's changes before deploying.

## Student cheat sheet

**Clone a robot repo (once):**

```bash
git clone --recurse-submodules https://github.com/MRT3216/MRT3216-2027-Testy.git
```

Already cloned without it, or `lib/` is empty?

```bash
git submodule update --init --recursive
```

**Pull the latest robot code (and the lib commit it uses):**

```bash
git pull --recurse-submodules
```

To make this the default for every pull: `git config --global submodule.recurse true`

**Update the robot to the newest lib:**

```bash
cd lib
git checkout main
git pull
cd ..
git add lib
git commit -m "Update MRT3216-Lib"
```

**Change lib code while working on a robot:**

1. `cd lib` and make a branch: `git checkout -b my-change`
2. Edit and test with the robot as usual (build, sim, deploy all pick up the change).
3. Commit and push **inside `lib/`**, then open a PR on MRT3216-Lib and wait until it is merged.
4. Then point the robot at the merged code, on a branch of the robot repo:

   ```bash
   cd lib
   git switch main
   git pull
   cd ..
   git add lib
   git commit -m "Update MRT3216-Lib"
   ```

Do not commit `lib` in the robot repo before the lib PR is merged: the robot would point at a commit
that may never reach the lib's `main`, and the robot's CI fails at checkout if it was not pushed. The
[guides](https://guides.missoularobotics.org/team/git-and-lib/#changing-lib-code-from-inside-a-robot-repo)
explain each step.

`./gradlew libStatus` (from the robot repo) shows the lib commit in use and any uncommitted lib
changes.

**Bump a vendor library:** change it here first (in `vendordeps/`), get the lib PR merged, then
copy the same JSON file into each robot's `vendordeps/` and update the lib pin. The robot build
refuses to run with mismatched versions.

## Building the lib on its own

```bash
./gradlew build
```

This compiles the lib and runs its unit tests (`src/test`). CI runs the same command on every PR.

## Versions

| Library | Version |
|---|---|
| WPILib / GradleRIO | 2027.0.0-alpha-7 |
| AdvantageKit | 27.0.0-alpha-7 |
| Phoenix 6 | 26.70.0-alpha-2 |
| PathPlannerLib | 2027.0.0-alpha-4.1 |
| PhotonLib | dev-v2027.0.0-alpha-2-88-g14cc2298 (last build on alpha 7) |
| YAMS (Commands v2) | 2026.12.03 |

Alpha 8 was tried Dec 13 (Daniel said yes on #57, Lib PR 93) and reverted the same day: the pinned
PhotonLib is built on alpha 7 and does not load on alpha 8 (`libphotontargetingJNI.so` needs
`libcscore.so`, which alpha 8 does not ship), so Testy's simulator test failed. Lib's own tests never
create a camera, so they passed. All vendor libraries move to a newer WPILib alpha together, once
every one of them (PhotonLib included) has a build for it.

Hardware and version facts about SystemCore itself (3.3 V analog, shared USB bus, IMU drift,
CANivore timesync, which image each alpha needs) are in [`docs/systemcore-notes.md`](docs/systemcore-notes.md).

## License

BSD 3-Clause, see `LICENSE`. The swerve, vision and pathfinding code is based on the AdvantageKit
templates (`AdvantageKit-License.md`); WPILib terms are in `WPILib-License.md`.
