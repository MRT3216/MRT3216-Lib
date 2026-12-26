# The WPILib beta branch

Lib and Testy on WPILib 2027.1-1.0-beta with Commands v3 and BLine (Daniel, December 24, 2026). It is
for simulation. `main` stays on alpha 7, Commands v2 and PathPlanner.

## Before this can go to `main`

- YAMS and BLine release their own beta builds, and `betalibs/` goes away.
- PhotonVision publishes a release for the beta. We use a snapshot.
- The robot has the SystemCore image the beta needs and Phoenix 27.0 firmware on every CTRE device.
- Testy drives on blocks, then on the floor, on blue and on red (`docs/plans/center-origin.md`).

## What is different

- **Field origin:** the center of the field, X toward the blue wall. A blue robot facing away from its
  drivers reads 180 degrees. `FieldFrame.CURRENT` is `CENTER`.
- **BLine paths** are still drawn from the blue corner, because that is how its editor works. Load
  them with `BLinePaths.load("name")`, never `new Path("name")`. BLine's own red-side flip assumes a
  corner origin, and always turns the path half way round. `AutoSetup` corrects the first, and
  `BLineFollower` the second on a mirrored field.
- **Limelight** poses and heading are turned half a turn both ways. Not checked on a Limelight.
- **Commands v3:** a class with a `periodic` registers it itself, `whenCanceled` replaces `finally`,
  and every loop needs `co.yield()`. A command scheduled while disabled is refused, not saved for later.
- If a step of a v3 routine cannot start, the whole routine is cancelled silently. `MrtRobot` reports
  it as a Driver Station warning.
- **Dashboard values** are WPILib Tunables now. They keep their old names (`/Tuning/...`).
- **Logs** stay `.wpilog`. AdvantageKit's new default is the compressed `.wpilogxz`, which the team's
  Logs site does not read yet.
- `disabledInit`, `teleopInit` and the rest are now `disabledStart`, `teleopStart` and so on. A method
  with the old name still compiles without `@Override` and never runs.
- **The robot mode is unknown until the robot code has started.** `RobotState.isAutonomous()` is false
  in every constructor, also when the code restarts during autonomous.
