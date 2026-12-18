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

## The goal lifecycle (hold, stop, disable)

A go-to-position command (`BenchMechanism.goToCommand`) ends when the mechanism arrives but keeps
its closed-loop goal, so an arm, elevator or wrist holds its position. Copy that: a command that
cuts power on arrival lets a mechanism under gravity fall. Because the hold outlives the command,
every copied mechanism needs all four of these:

| Event | What happens | How |
| --- | --- | --- |
| The go-to command arrives | The goal stays set; the motor keeps holding it. | `finallyDo` stops only when `interrupted`. |
| The go-to command is interrupted | Goal cleared, motor at zero output. | `finallyDo(interrupted -> stop())`. |
| Release the hold after the command finished | Goal cleared, motor at zero output. | `stopCommand()` (requires the subsystem, so it also interrupts a running command; use it from bindings) or the public `stop()` (now, without touching commands). |
| The robot is disabled | Goal cleared every disabled loop. On re-enable the motor stays stopped until a new command sets a goal; it never jumps back to the old one. | `periodic` calls `stop()` when `RobotState.isDisabled()`. |

Another command that requires the subsystem also ends a hold by setting its own goal or output.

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
   the goal is still set after it finishes. Enable the robot in the test first
   (`DriverStationSim.setEnabled(true)`, then `DriverStationSim.notifyNewData()`), because a disabled
   mechanism drops its goal.
3. **The lifecycle**, checked through the IO and not only the subsystem's own state (a spy IO that
   wraps `MechanismIOSim` and keeps the last applied volts and setpoint, as `BenchMechanismTest`
   does). An unloaded sim sits still with the motor off, so a test that only waits proves nothing:
   - **Hold:** after the command finishes, move the sim off the goal (`resetPosition`) and check
     that `periodic` alone drives it back.
   - **Interrupt, `stop()`, `stopCommand()` and disable:** each leaves no position setpoint and zero
     applied volts on the next update. After `stop()` and after a disable, a mechanism moved off the
     old goal stays where it was put.
   - **Re-enable:** no goal and no output until a new command, which then works as before.
4. **A replay check**: record the inputs of a sim run, then build a second subsystem whose IO only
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
