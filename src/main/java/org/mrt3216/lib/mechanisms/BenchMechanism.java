// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;

/**
 * The reference mechanism: one motor behind a {@link MechanismIO}, used to bench-test the pattern
 * (and a spare motor on a real bench) before any competition mechanism is built. Copy its shape
 * for every new mechanism; {@code docs/how-to-add-a-mechanism.md} walks through it.
 *
 * <ol>
 *   <li>Hardware only behind a {@link MechanismIO}; replay passes an empty one.
 *   <li>{@link #periodic} reads the IO into {@link MotorInputs} and logs them first thing.
 *   <li>Every decision ({@link #atSetpoint}) reads the logged inputs, never the motor.
 *   <li>Outputs (what was asked for, the decision) are logged with {@code recordOutput}.
 * </ol>
 *
 * <p>Lifecycle of a goal: {@link #goToCommand} sets a closed-loop goal and keeps it after it
 * finishes, so the mechanism holds there. The hold belongs to the command that owned the
 * subsystem when the goal was set (the go-to command itself, or a group it runs in). It ends when
 * another command takes the subsystem, even one that sets no output of its own (a default command
 * included), when {@link #stop} or {@link #stopCommand} runs, or when the robot is disabled.
 * Disabling clears the goal, so on re-enable the motor stays stopped until a new command sets one;
 * it never jumps back to a goal from before the disable. The robot's enabled state comes from the
 * Driver Station, which AdvantageKit logs and replays, so replay makes the same decisions.
 */
public class BenchMechanism extends SubsystemBase {
    private final String logName;
    private final MechanismIO io;
    private final double toleranceRotations;
    private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

    private double goalRotations = Double.NaN;
    private boolean atSetpoint = false;
    /**
     * The command that owned this subsystem when the goal was set; null when none (a command run
     * outside the scheduler, as in unit tests). A different owner ends the hold.
     */
    private Command goalOwner = null;

    /**
     * @param logName log key prefix, e.g. {@code "BenchMechanism"}
     * @param ioFactory builds the IO for this subsystem. YAMS needs the subsystem to build its
     *     motor, which is why this takes a factory: {@code owner -> new MechanismIOSim(...)} in
     *     simulation, a YAMS-backed IO on the robot, {@code owner -> new MechanismIO() {}} in replay.
     * @param toleranceRotations how close to the goal counts as at the setpoint
     */
    public BenchMechanism(
            String logName, Function<Subsystem, MechanismIO> ioFactory, double toleranceRotations) {
        this.logName = logName;
        this.io = ioFactory.apply(this);
        this.toleranceRotations = toleranceRotations;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logName, inputs);
        MatchSummary.shared().recordMotorTemperature(logName, inputs.temperatureCelsius);

        // A disabled robot drops any held goal, so re-enabling never resumes a stale one.
        if (RobotState.isDisabled()) {
            stop();
        }
        // Another command took the subsystem after the goal was set: the hold is not its own, so it
        // ends here even if that command never sets an output.
        Command owner = getCurrentCommand();
        if (!Double.isNaN(goalRotations) && owner != null && owner != goalOwner) {
            stop();
        }

        atSetpoint = isAtSetpoint(goalRotations, inputs, toleranceRotations);

        Logger.recordOutput(logName + "/GoalRotations", goalRotations);
        Logger.recordOutput(logName + "/AtSetpoint", atSetpoint);
        io.periodic();
    }

    /**
     * True when a goal is set and the logged position is within the tolerance of it. Static on the
     * logged values, so it is unit-testable and replays exactly.
     */
    static boolean isAtSetpoint(double goalRotations, MotorInputs inputs, double toleranceRotations) {
        return !Double.isNaN(goalRotations)
                && Math.abs(inputs.positionRotations - goalRotations) <= toleranceRotations;
    }

    /** The goal in rotations, NaN when none (open loop or stopped). */
    double getGoalRotations() {
        return goalRotations;
    }

    /** From the logged position, as of the last {@link #periodic}. */
    public boolean atSetpoint() {
        return atSetpoint;
    }

    /** The logged position, mechanism rotations, as of the last {@link #periodic}. */
    public double getPositionRotations() {
        return inputs.positionRotations;
    }

    /**
     * Drives to a position and ends when there. On a normal finish the closed-loop goal stays set,
     * so the mechanism holds its position until another command takes the subsystem (even one that
     * sets no output), {@link #stop}, {@link #stopCommand} or a disable ends it. Stops the motor only if interrupted. Zero output is
     * safe for this unloaded bench fixture; a loaded mechanism needs its own safe de-energized
     * state (see docs/how-to-add-a-mechanism.md).
     */
    public Command goToCommand(double rotations) {
        if (Double.isNaN(rotations)) {
            throw new IllegalArgumentException("goToCommand needs a real position, not NaN");
        }
        return Commands.run(() -> setGoal(rotations), this)
                // At schedule time, before the next periodic: the scheduler already lists the
                // command (or the group it runs in) as this subsystem's owner.
                .beforeStarting(() -> goalOwner = getCurrentCommand())
                .until(() -> atSetpoint && goalRotations == rotations)
                .finallyDo(
                        interrupted -> {
                            if (interrupted) {
                                stop();
                            }
                        });
    }

    /**
     * Stops the mechanism and ends any hold: zero output, no goal. It requires this subsystem, so
     * scheduling it first interrupts whatever command is running here (an interrupted {@link
     * #goToCommand} stops too), then clears the goal left by a finished one, for example from a
     * button binding.
     */
    public Command stopCommand() {
        return Commands.runOnce(this::stop, this).withName(logName + "/Stop");
    }

    /** Runs open loop at a voltage until interrupted, then stops. */
    public Command runVoltsCommand(double volts) {
        return Commands.run(() -> setVoltage(volts), this).finallyDo(interrupted -> stop());
    }

    private void setGoal(double rotations) {
        if (rotations != goalRotations) {
            atSetpoint = false;
        }
        goalRotations = rotations;
        io.setPosition(rotations);
    }

    private void setVoltage(double volts) {
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.setVoltage(volts);
    }

    /**
     * Stops the motor now and clears the goal, so {@link #atSetpoint} turns false at once and a hold
     * left by a finished {@link #goToCommand} ends. Safe to call at any time. It does not cancel a
     * running command, which would set its goal again next loop; from robot code prefer {@link
     * #stopCommand}, which takes the subsystem first.
     */
    public void stop() {
        goalOwner = null;
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.stop();
    }
}
