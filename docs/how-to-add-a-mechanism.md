# How to add a mechanism

Read `BenchMechanism`, the reference mechanism in `org.mrt3216.lib.mechanisms`, and its tests for the
rules and for what to test. To start a real mechanism, copy the closest one in your robot's repo. A
mechanism is one subsystem, one IO interface, and logged inputs.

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
its closed-loop goal, so the mechanism holds its position. This lifecycle is written and tested for
the unloaded bench fixture only: an unloaded motor that is safe when it outputs nothing. Because
the hold outlives the command, a mechanism that copies it needs all seven of these:

| Event | What happens | How |
| --- | --- | --- |
| The go-to command arrives | The goal stays set; the motor keeps holding it. | The command's end action does nothing on a normal finish. |
| The go-to command is interrupted | Goal cleared, motor at zero output. | The `FunctionalCommand` end action: `interrupted -> { if (interrupted) { release(); } }` (`release()` is the private zero output, no goal). |
| Stop, while the command runs or after it finished | Goal cleared, motor at zero output. | `stopCommand()` (requires the subsystem, so it also interrupts a running command; use it from bindings and inside groups) or the public `stop()` (now; it cancels the command that owns the subsystem, the whole group if it runs in one, because a command left running would set its goal again next loop). |
| Another command takes the subsystem | Goal cleared, motor at zero output, even if that command (a default command, say) sets no output itself. A group that ran the go-to command still owns the hold while it runs. | `goToCommand` notes the subsystem's owner when it starts and each time it sets the goal; `periodic` forgets the owner once no command owns the subsystem (so a reused command object counts as new) and calls `release()` when a held goal's owner is not the command that owns the subsystem now. |
| The motor has no Phoenix Pro license (a swapped-in spare) | If it is set up to use one, it works on without FOC, so weaker; with torque-current control it does not run. If not, nothing changes, but the alert comes on too. | Nothing to write: `MechanismIOYams` raises an alert that names the CAN ID, and logs `inputs.proLicenseMissing`. |
| The robot is disabled | Goal cleared every disabled loop. On re-enable the motor stays stopped until a new command sets a goal; it never jumps back to the old one. | `periodic` calls `release()` when `RobotState.isDisabled()`. |
| The motor controller reboots | It forgot where the mechanism is. The command (and its group) ends, zero output, and no goal is accepted until `setHome(...)` and the motor confirms the new position. If it does not within half a second, the position stays lost and the alert stays on. | on `inputs.resetOccurred`, `periodic` calls `stop()` and marks the position lost in a `MotorResetMonitor`; `setGoal` returns early while `positionLost()`. End the homing routine with `setHome`, with the mechanism at rest; the write to the motor can fail, so `checkHoming` waits until the logged inputs show that the motor took this position (`confirmedResetRotations`) and reads it. For a TalonFX, `MechanismIOYams` fills that only on a position that arrived at least 0.1 s after the motor's answer, and forgets again when the position gets older than 0.06 s, so a motor that goes quiet for longer than that before it is homed (a reboot should do that; not measured on a real one) is not homed, even if it comes back reading home. A robot loop that stalls for the whole reboot can't see that. An IO that does not fill it is never homed. A homed motor that reboots gets the goal until it reports the reboot. |
| The motor stops answering | Goal cleared, never at the setpoint. A go-to command waits, and carries on if the motor returns without a reboot. | `periodic` calls `release()` when `inputs.connected` is false; `isAtSetpoint` needs it true. A TalonFX takes up to half a second to be called silent, so a goal also counts as reached only after five loops in a row (`ARRIVED_LOOPS`, about 0.1 s) at it with a recent position (`positionRecent`: for a TalonFX, at most 0.06 s old). One from just before the goal is too old by then. An IO that cannot tell the age leaves it true. Only the alert waits half a second more. |
| Its position stops arriving, the motor answers | Never at the setpoint, so a go-to command waits. No alert says so. The goal stays with the motor, so a loaded arm is not dropped. | `MechanismIOYams` logs the TalonFX's own position and takes its age from the same signal; the log shows `PositionRecent` false. |
| Its encoder is outside the motor (a CANcoder or CANdi that YAMS uses for feedback) | It does not home and takes no goal: the motor gets no position, a go-to command waits, and an alert says why from the start. Voltage and speed still work. | `inputs.externalEncoder` makes `positionLost()` true for good. `MechanismIOYams` refuses `setPosition` and `resetPosition` too, so a mechanism that forgets this does not move either. See "An encoder outside the motor" below. |

The enabled state comes from the Driver Station, which AdvantageKit logs and replays, so the disable
rule makes the same decisions in replay.

**An encoder outside the motor.** Such an encoder can fail and go on sending its last position; only the
motor notices, and reports `RemoteSensorDataInvalid`. How long a real motor takes for that was never
measured, so nobody can say which position is current. A move could end, or a homing be confirmed, where
the mechanism is not. So the lib refuses both, and there is no setting to allow them. To allow them, first
measure on the bench, for each kind of encoder: with the mechanism moving slowly by voltage, unplug the
encoder (and, for a CANcoder, pull its magnet away) at least ten times, and log its position and the
fault. The longest time from the last real position to the fault is the number that the code needs. The
change is then its own pull request. Until then use the motor's own sensor, with
`withUseExternalFeedbackEncoder(false)`.

**Continuous wrapping (YAMS) is only for a mechanism that can turn round and round.** With it on, the motor
takes the short way to a goal. A mechanism with limited travel, such as a turret with a cable, can then
be sent into its limit, and the go-to command never ends. Leave it off there.

**A loaded mechanism (arm, elevator, wrist, anything gravity or a spring acts on) is not covered.**
Zero output clears the command; it does not hold the load. A loaded arm or elevator can fall or
drift when it is stopped or disabled, and nothing here tests that. Before you use this pattern on
one, decide and check its safe de-energized state separately (brake mode, a mechanical rest or
hard stop, a counterbalance, or a held position that stops on disable), and test it on the real
mechanism with a mentor. Holding after arrival keeps a loaded mechanism up while enabled; it says
nothing about what happens when power goes.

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
   - **Through the scheduler**, as on the robot: a scheduled `stopCommand()` interrupts a running
     go-to command and its goal never comes back; disabling during a running command cancels it;
     another command taking the subsystem ends the hold even when it sets no output, and so does a
     reused command object scheduled again. A plain `stop()` during a running command ends the
     command (and its group), and the motor stays stopped.
4. **A replay check**: record the inputs of a sim run, then build a second subsystem whose IO only
   plays those inputs back (and ignores commands). Same commands in, the same decisions out. See
   `recordedInputsReplayToTheSameDecisions`, and across a disable and re-enable
   `recordedInputsReplayToTheSameDecisionsAcrossADisableAndReEnable`. `MotorInputsReplayTest` checks every `MotorInputs`
   field survives the log round trip, including a NaN setpoint.
5. **A reboot and a dropped motor**: set `resetOccurred` or `connected` in the test IO's inputs. A
   reboot ends the command, leaves zero output and refuses goals until `setHome` is confirmed; a home position the motor never takes on
   leaves it locked; a disconnected
   motor is never at the setpoint.

A real match log is the full proof: replay it through the robot code and compare the logged
outputs with the recorded ones.

## Not covered by unit tests

`MechanismIOYams` and `MotorInputs.update` talk to a YAMS `SmartMotorController`. Unit tests only
check them on a simulated TalonFX: the connection and reboot flags, homing, and whether a position is
recent. The simulated one never refuses a home position. The rest is checked by the first bench run: command the motor, watch
`/<Name>/Position`, `AppliedVolts` and `StatorCurrentAmps` in AdvantageScope, and confirm the
numbers follow the command.
