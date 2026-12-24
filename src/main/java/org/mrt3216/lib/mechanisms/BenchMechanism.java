// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import java.util.HashMap;
import java.util.Map;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.util.Alert;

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
 * included), when {@link #stop} or {@link #stopCommand} runs, or when the robot is disabled. Both
 * stops also end a go-to command that is still running.
 *
 * <p>Disabling clears the goal, so on re-enable the motor stays stopped until a new command sets
 * one; it never jumps back to a goal from before the disable. The robot's enabled state comes from
 * the Driver Station, which AdvantageKit logs and replays, so replay makes the same decisions.
 *
 * <p>A motor controller that reboots forgets where the mechanism is, so every goal would then be
 * wrong. The mechanism stops, ends the running command, and takes no new goal until {@link
 * #setHome}; {@link #runVoltsCommand} still works, for a homing routine. A motor that stops
 * answering drops its goal and never counts as at the setpoint, but needs no new homing when it
 * comes back without a reboot. Both raise an alert.
 */
public class BenchMechanism extends SubsystemBase {
    private final String logName;
    private final MechanismIO io;
    private final double toleranceRotations;
    private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

    /** Shared by name: an alert name can be used once per program, and tests build several of these. */
    private static final Map<String, Alert> ALERTS = new HashMap<>();

    private final Alert positionLostAlert;
    private final Alert disconnectedAlert;
    /** Homed from boot, as the bench fixture starts at its zero; a reboot loses that. */
    private final MotorResetMonitor resetMonitor = new MotorResetMonitor();

    private double goalRotations = Double.NaN;
    private boolean atSetpoint = false;
    /**
     * The command that owned this subsystem when the goal was set; null once it has finished, or
     * when there was none (a command run outside the scheduler, as in unit tests). A different owner
     * ends the hold.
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
        resetMonitor.markHomed();
        positionLostAlert =
                alert(
                        logName + "/PositionLost",
                        logName + " motor rebooted and lost its position. It stays stopped until it is homed.");
        disconnectedAlert = alert(logName + "/Disconnected", logName + " motor is disconnected.");
    }

    private static Alert alert(String name, String text) {
        return ALERTS.computeIfAbsent(name, key -> new Alert(key, text, Alert.Level.HIGH));
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logName, inputs);
        MatchSummary.shared().recordMotorTemperature(logName, inputs.temperatureCelsius);

        MatchSummary.shared().recordConnection(logName, inputs.connected);

        resetMonitor.update(inputs.resetOccurred);
        if (inputs.resetOccurred) {
            // Not only the goal: a group would go on to its next step without the mechanism.
            stop();
        }
        if (!inputs.connected && !Double.isNaN(goalRotations)) {
            // The motor would act on a goal left behind the moment it returns, before a reboot shows.
            release();
        }
        positionLostAlert.set(resetMonitor.positionLost());
        disconnectedAlert.set(!inputs.connected);

        // A disabled robot drops any held goal, so re-enabling never resumes a stale one.
        if (RobotState.isDisabled()) {
            release();
        }
        Command owner = getCurrentCommand();
        if (owner == null) {
            // The owner finished. The goal stays held, but any later command is a new owner, even
            // the same command object scheduled again (a reused group or conditional command).
            goalOwner = null;
        } else if (!Double.isNaN(goalRotations) && owner != goalOwner) {
            // Another command took the subsystem after the goal was set: the hold is not its own,
            // so it ends here even if that command never sets an output.
            release();
        }

        atSetpoint = isAtSetpoint(goalRotations, inputs, toleranceRotations);

        Logger.recordOutput(logName + "/GoalRotations", goalRotations);
        Logger.recordOutput(logName + "/AtSetpoint", atSetpoint);
        Logger.recordOutput(logName + "/PositionLost", resetMonitor.positionLost());
        io.periodic();
    }

    /**
     * True when a goal is set, the motor answers and the logged position is within the tolerance of it. Static on the
     * logged values, so it is unit-testable and replays exactly.
     */
    static boolean isAtSetpoint(double goalRotations, MotorInputs inputs, double toleranceRotations) {
        return inputs.connected
                && !Double.isNaN(goalRotations)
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

    /** True from a motor reboot until {@link #setHome}: no goal is accepted. */
    public boolean positionLost() {
        return resetMonitor.positionLost();
    }

    /**
     * Tells the motor where the mechanism is now, at the end of a homing routine, and accepts goals
     * again. Drops any goal: it was measured from the old zero.
     */
    public void setHome(double rotations) {
        release();
        io.resetPosition(rotations);
        resetMonitor.markHomed();
        positionLostAlert.set(false);
    }

    /**
     * Drives to a position and ends when there. On a normal finish the closed-loop goal stays set,
     * so the mechanism holds its position until another command takes the subsystem (even one that
     * sets no output), {@link #stop}, {@link #stopCommand} or a disable ends it. Stops the motor
     * only if interrupted; {@link #stop} during the command interrupts it. Zero output is safe for
     * this unloaded bench fixture; a loaded mechanism needs its own safe de-energized state (see
     * docs/how-to-add-a-mechanism.md).
     *
     * <p>While the position is lost or the motor does not answer it moves nothing and does not finish,
     * so a sequence waits here instead of going on without the mechanism.
     */
    public Command goToCommand(double rotations) {
        if (Double.isNaN(rotations)) {
            throw new IllegalArgumentException("goToCommand needs a real position, not NaN");
        }
        return new FunctionalCommand(
                // The scheduler already lists the command (or the group it runs in) as this
                // subsystem's owner. Claiming a hold left by an earlier command here keeps periodic
                // from stopping the motor in the loop before the first setGoal.
                () -> goalOwner = getCurrentCommand(),
                () -> setGoal(rotations),
                interrupted -> {
                    if (interrupted) {
                        release();
                    }
                },
                () -> atSetpoint && goalRotations == rotations,
                this);
    }

    /**
     * Stops the mechanism and ends any hold: zero output, no goal. It requires this subsystem, so
     * scheduling it first interrupts whatever command is running here (an interrupted {@link
     * #goToCommand} stops too), then clears the goal left by a finished one, for example from a
     * button binding.
     */
    public Command stopCommand() {
        return Commands.runOnce(this::release, this).withName(logName + "/Stop");
    }

    /** Runs open loop at a voltage until interrupted, then stops. */
    public Command runVoltsCommand(double volts) {
        return Commands.run(() -> setVoltage(volts), this).finallyDo(interrupted -> release());
    }

    private void setGoal(double rotations) {
        if (resetMonitor.positionLost() || !inputs.connected) {
            return;
        }
        if (rotations != goalRotations) {
            atSetpoint = false;
        }
        goalRotations = rotations;
        // Always with the goal: a goal without its owner would look like another command's hold.
        goalOwner = getCurrentCommand();
        io.setPosition(rotations);
    }

    private void setVoltage(double volts) {
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.setVoltage(volts);
    }

    /**
     * Stops the mechanism now: cancels the command that owns this subsystem, if any (the whole group
     * when it runs in one), sets zero output and clears the goal, so {@link #atSetpoint} turns false
     * at once and a hold left by a finished {@link #goToCommand} ends. Without the cancel, a running
     * command would set its output again next loop. A default command starts again on the next loop,
     * as after any cancel.
     *
     * <p>Inside a command or group that requires this subsystem use {@link #stopCommand} instead:
     * this method would cancel that command itself.
     */
    public void stop() {
        Command owner = getCurrentCommand();
        if (owner != null) {
            owner.cancel();
        }
        // Also here, not only in the command's end: there may be no command, or the scheduler may
        // finish the cancel later in its loop.
        release();
    }

    /** Zero output and no goal, without touching commands. */
    private void release() {
        goalOwner = null;
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.stop();
    }
}
