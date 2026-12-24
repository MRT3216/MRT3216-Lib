// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import java.util.List;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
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
 * mechanism when the goal was set (the go-to command itself, or a group it runs in). It ends when
 * another command takes the mechanism, even one that sets no output of its own (a default command
 * included), when {@link #stop} or {@link #stopCommand} runs, or when the robot is disabled. Both
 * stops also end a go-to command that is still running.
 *
 * <p>Disabling clears the goal, so on re-enable the motor stays stopped until a new command sets
 * one; it never jumps back to a goal from before the disable. The robot's enabled state comes from
 * the Driver Station, which AdvantageKit logs and replays, so replay makes the same decisions.
 */
public class BenchMechanism implements Mechanism {
    private final String logName;
    private final MechanismIO io;
    private final double toleranceRotations;
    private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

    private double goalRotations = Double.NaN;
    private boolean atSetpoint = false;
    /**
     * The command that owned this mechanism when the goal was set; null once it has finished, or
     * when there was none (a command run outside the scheduler, as in unit tests). A different owner
     * ends the hold.
     */
    private Command goalOwner = null;

    /**
     * @param logName log key prefix, e.g. {@code "BenchMechanism"}
     * @param ioFactory builds the IO for this mechanism. YAMS needs the mechanism to build its
     *     motor, which is why this takes a factory: {@code owner -> new MechanismIOSim(...)} in
     *     simulation, a YAMS-backed IO on the robot, {@code owner -> new MechanismIO() {}} in replay.
     * @param toleranceRotations how close to the goal counts as at the setpoint
     */
    public BenchMechanism(
            String logName, Function<Mechanism, MechanismIO> ioFactory, double toleranceRotations) {
        this.logName = logName;
        this.io = ioFactory.apply(this);
        this.toleranceRotations = toleranceRotations;
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    /**
     * Reads the motor and updates the goal state. The constructor registers this with the scheduler,
     * which runs it every loop before buttons and commands, also while disabled.
     */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logName, inputs);
        MatchSummary.shared().recordMotorTemperature(logName, inputs.temperatureCelsius);

        // A disabled robot drops any held goal, so re-enabling never resumes a stale one.
        if (RobotState.isDisabled()) {
            release();
        }
        Command owner = currentOwner();
        if (owner == null) {
            // The owner finished. The goal stays held, but any later command is a new owner, even
            // the same command object scheduled again (a reused group or conditional command).
            goalOwner = null;
        } else if (!Double.isNaN(goalRotations) && owner != goalOwner) {
            // Another command took the mechanism after the goal was set: the hold is not its own,
            // so it ends here even if that command never sets an output.
            release();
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
     * so the mechanism holds its position until another command takes the mechanism (even one that
     * sets no output), {@link #stop}, {@link #stopCommand} or a disable ends it. Stops the motor
     * only if interrupted; {@link #stop} during the command interrupts it. Zero output is safe for
     * this unloaded bench fixture; a loaded mechanism needs its own safe de-energized state (see
     * docs/how-to-add-a-mechanism.md).
     */
    public Command goToCommand(double rotations) {
        if (Double.isNaN(rotations)) {
            throw new IllegalArgumentException("goToCommand needs a real position, not NaN");
        }
        return run(co -> {
                    while (true) {
                        setGoal(rotations);
                        if (atSetpoint) {
                            return;
                        }
                        co.yield();
                    }
                })
                .whenCanceled(this::release)
                .named(logName + "/GoTo " + rotations);
    }

    /**
     * Stops the mechanism and ends any hold: zero output, no goal. It requires this mechanism, so
     * scheduling it first interrupts whatever command is running here (an interrupted {@link
     * #goToCommand} stops too), then clears the goal left by a finished one, for example from a
     * button binding.
     */
    public Command stopCommand() {
        return run(co -> release()).named(logName + "/Stop");
    }

    /** Runs open loop at a voltage until interrupted, then stops. */
    public Command runVoltsCommand(double volts) {
        return runRepeatedly(() -> setVoltage(volts))
                .whenCanceled(this::release)
                .named(logName + "/Run " + volts + " V");
    }

    private void setGoal(double rotations) {
        if (rotations != goalRotations) {
            atSetpoint = false;
        }
        goalRotations = rotations;
        // Always with the goal: a goal without its owner would look like another command's hold.
        goalOwner = currentOwner();
        io.setPosition(rotations);
    }

    private void setVoltage(double volts) {
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.setVoltage(volts);
    }

    /**
     * Stops the mechanism now: cancels the command that owns this mechanism, if any (the whole group
     * when it runs in one), sets zero output and clears the goal, so {@link #atSetpoint} turns false
     * at once and a hold left by a finished {@link #goToCommand} ends. Without the cancel, a running
     * command would set its output again next loop. A default command starts again on the next loop,
     * as after any cancel.
     *
     * <p>Inside a command or group that requires this mechanism use {@link #stopCommand} instead:
     * this method would cancel that command itself.
     */
    public void stop() {
        Scheduler scheduler = Scheduler.getDefault();
        // A command scheduled since the last loop is still queued: it must not start after this.
        for (Command queued : List.copyOf(scheduler.getQueuedCommands())) {
            if (queued.requires(this)) {
                scheduler.cancel(queued);
            }
        }
        Command owner = currentOwner();
        if (owner != null) {
            // The outermost command, even one that does not require this mechanism itself (an auto
            // that awaits its steps): left running, it would go on to its next step here.
            for (Command parent = owner; parent != null; parent = scheduler.getParentOf(parent)) {
                owner = parent;
            }
            scheduler.cancel(owner);
        }
        // Also here, not only when the command is cancelled: a hold can outlive its command.
        release();
    }

    /** The outermost running command that holds this mechanism, null when there is none. */
    private Command currentOwner() {
        List<Command> running = getRunningCommands();
        return running.isEmpty() ? null : running.get(0);
    }

    /** Zero output and no goal, without touching commands. */
    private void release() {
        goalOwner = null;
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.stop();
    }
}
