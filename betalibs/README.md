# betalibs: YAMS and BLine built for the WPILib beta

YAMS and BLine have no release for WPILib 2027.1-1.0-beta (checked December 24, 2026), so we built
them. **For the beta branch only, never for `main`.** When a project releases its own beta build, use
that: delete the folder and its line in `betalibs.gradle`, and add its normal vendordep file.

| Library | Built from | Our changes |
|---|---|---|
| `yams-core`, `yams-commands3` 2026.12.18-mrtbeta1 | [YAMS](https://github.com/Yet-Another-Software-Suite/YAMS) `fb9998f` | Moved to the beta's changed WPILib and Phoenix APIs. Only TalonFX and Commands v3 are kept: no swerve, SPARK, TalonFXS, Nova, or Commands v2. |
| `bline-lib` 2027.0.0-beta.3-mrtbeta1 | [BLine-Lib](https://github.com/edanliahovetsky/BLine-Lib) `9d3985e`, branch `wpilib-2027` | The WPILib version number only, plus one test. |

- `maven/`: the jars, each with its source jar.
- `patches/`: every change as a git patch. YAMS also has the list of files we deleted.
- `licenses/`: YAMS is LGPL-3.0 and BLine is BSD-3-Clause.

## What was checked

- BLine: all 134 of its own tests pass on the beta. One test needed its fake drive marked as usable
  while disabled, because the beta refuses mechanism commands on a disabled robot.
- YAMS: 100 of its own tests pass. The rest were left out: they cover the parts we removed, or need
  code we did not port. `MechanismIOYamsSimTest` here also drives its Arm, Elevator and FlyWheel on a
  simulated TalonFX.
- Nothing has run on a real motor.

## Build them again

Needs JDK 25. Clone the project, check out the commit above, delete the files in the `-deleted.txt`
list (YAMS), then `git apply` the patch.

- YAMS, in `vendordep/`: `./gradlew coreJar commands3Jar coreSourcesJar commands3SourcesJar
  -PskipCpp=true -Ptoolchain-optional-systemcore -Ptoolchain-optional-linuxarm64`
- BLine: `./gradlew jar sourcesJar`

Copy the jars from `build/libs` into `maven/` under the names used there. If the code changed, raise
the `mrtbeta` number.
