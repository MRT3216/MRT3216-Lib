# Design sketch: robot start-up and deploy checks in Lib (issue #35)

Status: **design approved by Dan (Dec 10)**: Q1 base class, Q2 block an event deploy while `lib/` is dirty, with `-PallowDirtyLib` to override.

## Problem

Testy holds the only copy of the code every 2027 robot needs on day one: AdvantageKit logger setup,
real/sim/replay mode selection, build metadata, command logging, loop timing, the wrong-robot
serial check (`RobotIdentity`), and the Gradle event-deploy and tuning-mode checks. The comp bot
would copy it, and the copies would drift (as Hermit and the older robots did). Hermit's
low-battery alert is not in Testy at all. Log metadata records the robot commit but not the Lib
commit.

## What moves into Lib

### 1. `org.mrt3216.lib.robot.MrtRobot` (abstract, extends `LoggedRobot`)

The robot's `Robot` becomes a short subclass:

```java
public class Robot extends MrtRobot {
    public Robot() {
        super(new RobotSetup(
                "Testy",                       // robot name, used in alerts
                Constants.currentMode,          // REAL / SIM / REPLAY (lib RobotMode enum)
                Constants.tuningMode,
                Constants.EXPECTED_SERIAL,
                new BuildInfo(                  // robot repo git info, from its generated BuildConstants
                        BuildConstants.MAVEN_NAME, BuildConstants.BUILD_DATE, BuildConstants.GIT_SHA,
                        BuildConstants.GIT_DATE, BuildConstants.GIT_BRANCH, BuildConstants.DIRTY)));
    }

    @Override
    protected RobotBody createBody() { return new RobotContainer(); }
}
```

`MrtRobot` does, in this order (same order as Testy today):

1. Metadata: robot `ProjectName`, `BuildDate`, `GitSHA`, `GitDate`, `GitBranch`, `GitDirty`, plus
   **new** `LibGitSHA`, `LibGitDirty`, `LibGitDate` (see section 3), and `RobotSerial` on real.
2. Data receivers by mode (USB WPILOG + NT4 on real, also WPILOG on the robot's storage when there is
   no stick; NT4 in sim; WPILOG reader/writer and no timing in replay).
3. `Logger.start()`, then `LoggedTunableNumber.setTuningMode`, then `RobotIdentity` on real.
4. Command logging (`CommandsUnique/`, `CommandsAll/`).
5. Builds the robot body (`createBody()`), so subsystems are created after the logger starts.

Every loop, `robotPeriodic` runs `LoggedTracer.reset()`, the scheduler, `body.periodic()`, and the
low-battery check. The lifecycle methods (auto start, cancel at teleop, cancel all in Utility mode,
Blue 1 in sim) live in the base and call `body.getAutonomousCommand()`. A robot can still override
any of them.

`RobotBody` is a two-method interface (`periodic()`, `getAutonomousCommand()`), which Testy's
`RobotContainer` already has.

**Q1: base class or helper?** The sketch uses a base class, because the lifecycle methods are
identical across robots and the order of start-up steps matters (subsystems must be built after
`Logger.start()`). The other way is a static `RobotStartup.init(setup)` the robot calls from its
own constructor; that keeps `Robot` fully visible to students but leaves the lifecycle methods
copied. Recommendation: base class.

### 2. `org.mrt3216.lib.robot.RobotIdentity`

Moves as is, with its test. The expected serial and robot name come in through `RobotSetup`, so
the alert text says "This code is Testy's" or "the comp bot's" without editing Lib. Serials stay
in each robot's `Constants`.

### 3. Lib commit in the log

`mrtlib.gradle` gets a `createLibVersionFile` task that runs `git rev-parse HEAD`,
`git log -1 --format=%cI` and `git status --porcelain` inside `lib/` and writes
`mrtlib-version.properties` into the robot's resources (`build/generated/mrtlib-resources/`).
`LibVersion.load()` reads it at start-up. A resource file rather than a generated class, so Lib's
own build (which has no robot) still compiles; if the file or git is missing, the values are
`unknown` and nothing fails. Metadata also gains `RobotName` and `TuningMode`.

### 4. Low-battery alert

Hermit's tested logic, unchanged: on only after the robot has sat disabled at or below 11.8 V for
1.5 s; the disabled timer restarts every loop while enabled; off once voltage is above 12.3 V. Logs
`Battery/Voltage`. The thresholds are fields of `RobotSetup` with these defaults. Hermit keeps its
own copy (WPILib 2026, not on Lib).

### 5. Gradle checks in `mrtlib.gradle`

- `eventDeploy` (commit working changes when deploying from a branch starting with `event`) and
  `checkTuningMode` (registered only if the robot's `build.gradle` does not define its own, so a
  robot that moves its `lib` pointer before removing its copies still builds) (refuse an event deploy while `tuningMode = true`, `-PallowTuningMode` to
  override) move into `mrtlib.gradle` unchanged. The robot's `build.gradle` keeps one line naming
  its constants file: `ext.mrtConstantsFile = 'src/main/java/frc/robot/Constants.java'` (default
  that path, so Testy needs nothing).
- **New, and Q2:** on an event deploy, uncommitted edits under `lib/` cannot be committed by the
  robot repo; committing them inside the submodule makes a lib commit that is not on Lib `main`,
  and robot CI then fails at checkout. Proposal: **refuse the event deploy while `lib/` has
  uncommitted changes**, with `-PallowDirtyLib` to override; the log still records
  `LibGitDirty`. Alternative: allow it and rely on the metadata only.

These build changes stop for Dan's review (owner-reviewed path).

## Robot side (separate PRs)

- Testy: move the `lib` pointer, shrink `Robot.java` to the subclass above, delete
  `RobotIdentity.java` (its test moves to Lib), remove the two Gradle tasks from `build.gradle`.
  `RobotContainerTest` keeps passing; a new test checks that `Robot` builds in sim.
- Comp bot: same, after its lib pointer catches up (comp bot issue 5).
- Hermit: unchanged.

## Tests in Lib

- `RobotIdentityTest` (moved).
- `LowBatteryTest`: the state cases from Hermit's test plus the timer reset.
- `RobotSetup` defaults.
- The base class itself is exercised by Testy's sim start-up test (Lib has no `Robot` to start).

## Out of scope

`RobotContainer`, bindings and autos. Re-applying motor configs. Hermit.
