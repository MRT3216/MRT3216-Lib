# Moving to WPILib 2027's center origin

**Done on the beta branch, in Lib and Testy, in simulation (docs/wpilib-beta.md).**

WPILib 2027 beta 1 moves the field origin from the blue corner to the center of the field and points
X toward the blue wall ([coordinate system](https://docs.wpilib.org/en/2027/docs/software/basic-programming/coordinate-system.html),
[allwpilib #9590](https://github.com/wpilibsuite/allwpilib/pull/9590)). Nothing fails to compile: a
missed spot drives the wrong way. Robots stay on alpha 7 until BLine, PhotonVision and YAMS support
the beta. The same move switches to commands v3 and replaces PathPlanner with BLine (Dan, December 24,
2026; trial on `claude/project-thread-eyo993`).

## Handled by one line

Change `FieldFrame.CURRENT` to `CENTER` in the same PR that moves WPILib. `FieldFrameTest` fails until
the two match, and `mrtlib.gradle` keeps a robot on the lib's WPILib version. That line moves:

- `AllianceFlipUtil`: flipping positions to the red side.
- `DriveCommands`: which way "forward" on the stick is for each alliance.
- `VisionProcessor`: the check that a vision pose is on the field.
- `TagApproach`: the check that the robot fits on the field at its target.

The unit tests of those four are written in blue-corner coordinates, so they fail then too: convert
their numbers, not the rules they check.

## Check by hand in that PR

- **Limelight** (`VisionIOLimelight`): it reads `botpose_wpiblue` and `botpose_orb_wpiblue`, which are
  blue-corner poses, and sends the heading in the same frame. Find out what the Limelight firmware of
  that day publishes; until it has a center-origin topic, convert both ways.
- **PhotonVision**: upload the new field layout to every coprocessor. A camera left on the old one
  reports blue-corner poses.
- **BLine** (`AutoSetup`, which uses PathPlanner until the move): the lib only tells it when to flip.
  Confirm that its release flips about the center and which side paths are drawn on.
- **Practice tag maps** (`TagMap`): files saved in the old frame must be saved again.
- **Simulation**: `SwerveDrive` starts at (0, 0), which becomes the middle of the field.

## In each robot, in its own PR

- Convert every field position in the constants, and make the PathPlanner paths and autos again in BLine,
  in the new frame.
- A heading reset uses `AllianceFlipUtil.awayFromDrivers()`, not `apply(Rotation2d.ZERO)`. This can
  change before the move: today both give the same answer.
- AdvantageScope needs the matching field setting, and old logs keep the old one.

## Try before a match

On blocks, then on the floor, once as blue and once as red: reset the heading, push the stick
forward, and the robot must go away from the drivers. Then show a camera two tags and compare the
position on the dashboard with where the robot stands.
