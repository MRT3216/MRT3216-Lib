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

`TagApproach` gives a target, it does not plan the drive there. It refuses a target when its straight drive can
run over a tag the robot is behind (turning the short way to its new heading), or ends on or runs over one that faces
it with the heading it arrives with. A known limit, older than
that check (issue #277): a corner can pass over the field wall while the robot turns on the way (9 cm at most in a
count on the 2025 and 2026 fields).
With a 0.84 m robot, stop 0.55 m or more in front of the tag: closer, more drives are refused on the 2026 field.

Every subsystem follows the AdvantageKit IO pattern: hardware is read into an `@AutoLog` inputs
object, and all decisions are made from those logged inputs, so a log replays exactly.

## Vision rules in short

- The gyro owns heading: vision never changes it (heading std dev is infinite). The one exception, off
  unless the robot asks for it, is `Vision.correctHeadingAfterRestart()`: once, after a restart mid-match.
- Multi-tag poses are trusted by `k * d^2 / n`; single-tag poses pick whichever of the two
  possible solutions matches the gyro, and are rejected if neither does.
- Every rejected pose is logged with its reason (`Vision/Camera<i>/RejectReasons`), so a camera
  whose poses are all thrown out is obvious in AdvantageScope.
- A camera with `logOnly` set is processed and logged but never fused. Testy's Limelight starts
  this way so it can be compared with PhotonVision against the same ground truth.
- Every `k` and limit is a tunable number under `/Tuning/Vision` (with tuning mode on).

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
`ImuMountCheck`, `RateHistory`, `SystemLoadRules`,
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
deploy while `tuningMode` is true (`-PallowTuningMode` overrides), while `lib/` has uncommitted
changes (`-PallowDirtyLib` overrides) or while the commit in `lib/` was not pushed
(`-PallowUnpushedLib` overrides, for a pit with no network: push it later), then commits the robot
repo's changes before deploying. Each flag overrides only its own check.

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

## Where the logs are

The log and the match summary go to `/U/logs` on the USB stick. If no stick is ready when the robot code
starts, they are also saved on the robot, in `/home/systemcore/logs`. A stick that is ready within 15 seconds
still gets everything; after that, only the robot has them. The "No USB stick" alert says so.

To copy them off the robot, connect to it and run this on a laptop (user and password are both `systemcore`):

```bash
scp -r systemcore@robot.local:/home/systemcore/logs .
```

Copy them soon. When less than 1 GB is free, the next start without a stick deletes the oldest `.wpilog` files
in that folder, and logging there stops when less than 500 MB is free. Nothing on a stick is ever deleted.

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
