# How to add a mechanism

Written from `BenchMechanism`, the reference mechanism in `org.mrt3216.lib.mechanisms`, and its
tests. Copy its shape for an arm, elevator, roller or flywheel. A mechanism is one subsystem, one
IO interface, and logged inputs.

## The three rules

1. **Hardware only behind a `MechanismIO`.** The subsystem never touches a motor. Replay passes
   `new MechanismIO() {}`, so no motor is created.
2. **Log inputs first, decide from them.** `periodic` calls `io.updateInputs(inputs)` then
   `Logger.processInputs(name, inputs)` before anything else. Every decision (at the setpoint,
   holding a piece, safe to move) reads `inputs`, never the motor or a status signal.
3. **Only the superstructure (or one command) moves the mechanism**, so two commands never fight
   over it.

## Files to create (per mechanism, in the robot repo)

| File | What it holds |
| --- | --- |
| `Foo.java` | The subsystem. Takes `Function<Subsystem, MechanismIO>` (YAMS needs the subsystem to build its motor). `periodic`: updateInputs, processInputs, decide, `recordOutput`, `io.periodic()`. |
| `FooConstants.java` | Gear ratio, current limits, tolerances, CAN ID reference (the ID itself lives in `RobotMap`). Robot values never go in the lib. |
| `FooIOTalonFX.java` | `extends MechanismIOYams`; builds a YAMS `TalonFXWrapper` and the YAMS mechanism on it (`FlyWheel`, `Arm`, `Elevator`...), and passes the mechanism to `super(...)` (the constructor takes a `SmartMechanism` and gets the motor from it). Use `MechanismTelemetry.verbosity()` in every `withTelemetry(...)`. |
| `FooTest.java` | See "What to test". |

Wire it in `RobotContainer` with a switch on the robot mode: real hardware uses `FooIOTalonFX::new`
(YAMS also simulates the motor and physics, so the same class runs in simulation); replay uses
`owner -> new MechanismIO() {}`. For a quick physics sim with no vendor library, `MechanismIOSim`
(DC motor model plus PID) implements the same interface.

A go-to-position command (`BenchMechanism.goToCommand`) ends when the mechanism arrives but keeps
its closed-loop goal, so an arm, elevator or wrist holds its position until another command or
`stop()` changes it. Only an interrupted command stops the motor. Copy that: a command that cuts
power on arrival lets a mechanism under gravity fall.

## What to log

- **Inputs**: `MotorInputs` already holds position, velocity, setpoint, applied volts, stator and
  supply current and temperature, all in mechanism units after gearing. Add a mechanism-specific
  inputs class only when a sensor is not a motor (beam break, limit switch).
- **Outputs** with `Logger.recordOutput`: what was asked for (goal, requested volts) and each
  decision (`AtSetpoint`, `HasGamePiece`). Outputs are not replayed; they are recomputed, which is
  how a replay shows a decision changing.

## What to test

1. **Decisions as static methods on logged values** (`BenchMechanism.isAtSetpoint(goal, inputs,
   tolerance)`): plain unit tests with a `MotorInputsAutoLogged`.
2. **A sim run to a setpoint** with `MechanismIOSim`: run `goToCommand`, step `periodic` and the
   command each loop, assert it finishes within the time and lands inside the tolerance, and that
   the goal is still set after it finishes. Also that an interrupted command stops the motor.
3. **A replay check**: record the inputs of a sim run, then build a second subsystem whose IO only
   plays those inputs back (and ignores commands). Same commands in, the same decisions out. See
   `recordedInputsReplayToTheSameDecisions`. `MotorInputsReplayTest` checks every `MotorInputs`
   field survives the log round trip, including a NaN setpoint.

A real match log is the full proof: replay it through the robot code and compare the logged
outputs with the recorded ones.

## Not covered by unit tests

`MechanismIOYams` and `MotorInputs.update` talk to a YAMS `SmartMotorController`, which needs a
motor controller to exist. They are checked by the first bench run: command the motor, watch
`/<Name>/Position`, `AppliedVolts` and `StatorCurrentAmps` in AdvantageScope, and confirm the
numbers follow the command.
