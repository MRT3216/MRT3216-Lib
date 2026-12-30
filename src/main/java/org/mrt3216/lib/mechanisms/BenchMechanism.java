// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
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
 * mechanism when the goal was set (the go-to command itself, or a group it runs in). It ends when
 * another command takes the mechanism, even one that sets no output of its own (a default command
 * included), when {@link #stop} or {@link #stopCommand} runs, or when the robot is disabled. Both
 * stops also end a go-to command that is still running.
 *
 * <p>Disabling clears the goal, so on re-enable the motor stays stopped until a new command sets
 * one; it never jumps back to a goal from before the disable. The robot's enabled state comes from
 * the Driver Station, which AdvantageKit logs and replays, so replay makes the same decisions.
 *
 * <p>A motor controller that reboots forgets where the mechanism is, so every goal would then be
 * wrong. The mechanism stops, ends the running command, and takes no new goal until {@link
 * #setHome} is called and the motor confirms that position; {@link #runVoltsCommand} still works, for
 * a homing routine. A motor that stops answering drops its goal and never counts as at the setpoint,
 * but needs no new homing when it comes back without a reboot. It takes a moment to be sure that a
 * motor is silent, so a goal is reached only on positions sent after it was set. Both raise an alert.
 *
 * <p>A motor can answer while its position no longer arrives. Then no goal counts as reached, and an
 * alert says so. The goal stays with the motor: dropping it here could drop a loaded arm that is still
 * held.
 *
 * <p>With an encoder outside the motor ({@code inputs.externalEncoder}) it takes no home position and
 * no goal, and an alert says why from the start: such an encoder can fail and go on sending its last
 * position, and how soon a motor reports that was never measured. {@link #runVoltsCommand} still works.
 */
public class BenchMechanism implements Mechanism {
    private final String logName;
    private final MechanismIO io;
    private final double toleranceRotations;
    private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

    /** Shared by name: an alert name can be used once per program, and tests build several of these. */
    private static final Map<String, Alert> ALERTS = new HashMap<>();

    private final Alert positionLostAlert;
    private final Alert disconnectedAlert;
    private final Alert noPositionAlert;
    private final Alert externalEncoderAlert;
    /**
     * Holds whether the position is lost. At boot it is not, as the bench fixture starts at its zero;
     * after that only {@link #checkHoming} says it is known again.
     */
    private final MotorResetMonitor resetMonitor = new MotorResetMonitor();

    /**
     * Loops a new home position has to be confirmed (0.5 s at 20 ms). Counted in loops, not seconds,
     * so a replay decides the same.
     */
    static final int HOME_CONFIRM_LOOPS = 25;

    /**
     * New positions in a row, all at the home position, that confirm it. The first may have been on
     * its way since before the motor took the home position, so one is not enough.
     */
    static final int HOME_FRESH_READINGS = 5;

    /**
     * New positions in a row, all at the goal and since it was set, before it counts as reached: one
     * alone could be the last thing a motor said while passing it. The first may also have arrived
     * just before the goal, so one is not enough.
     */
    static final int GOAL_FRESH_READINGS = 2;

    /** Loops without an answer (0.5 s at 20 ms) before the alert: rides out a short CAN hiccup. */
    static final int DISCONNECTED_ALERT_LOOPS = 25;

    /**
     * Loops in a row without a new position after which a goal no longer counts as reached: a silent
     * TalonFX still counts as connected for up to half a second.
     */
    static final int GOAL_STALE_LOOPS = 3;

    private int goalFreshReadings = 0;
    private int stalePositionLoops = 0;
    private int silentLoops = 0;

    /** Where {@link #setHome} said the mechanism is, until that is confirmed; NaN when not homing. */
    private double pendingHomeRotations = Double.NaN;
    private int homeFreshReadings = 0;
    private int homeLoopsLeft = 0;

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
     * @param toleranceRotations how close to the goal counts as at the setpoint, and to the home
     *     position as homed; above zero
     */
    public BenchMechanism(
            String logName, Function<Mechanism, MechanismIO> ioFactory, double toleranceRotations) {
        if (!Double.isFinite(toleranceRotations) || toleranceRotations <= 0.0) {
            throw new IllegalArgumentException(
                    logName + " needs a tolerance above zero, in rotations. Got " + toleranceRotations);
        }
        this.logName = logName;
        this.io = ioFactory.apply(this);
        this.toleranceRotations = toleranceRotations;
        positionLostAlert =
                alert(
                        logName + "/PositionLost",
                        logName + " lost its position (motor reboot or failed homing)."
                                + " It stays stopped until homed.");
        disconnectedAlert = alert(logName + "/Disconnected", logName + " motor is disconnected.");
        noPositionAlert =
                alert(
                        logName + "/NoPosition",
                        logName + " motor answers but its position is not updating."
                                + " No goal counts as reached.");
        externalEncoderAlert =
                alert(
                        logName + "/ExternalEncoder",
                        logName + " will not home or go to a position. Its encoder is outside the motor,"
                                + " and how fast the motor notices a dead one is not measured yet.");
        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    private static Alert alert(String name, String text) {
        return ALERTS.computeIfAbsent(name, key -> new Alert(key, text, Alert.Level.HIGH));
    }

    /**
     * Reads the motor and updates the goal state. The constructor registers this with the scheduler,
     * which runs it every loop before buttons and commands, also while disabled.
     */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logName, inputs);
        MatchSummary.shared().recordMotorTemperature(logName, inputs.temperatureCelsius);

        // Only the alert and the summary wait; every decision below uses the answer of this loop.
        silentLoops = inputs.connected ? 0 : silentLoops + 1;
        boolean disconnected = silentLoops >= DISCONNECTED_ALERT_LOOPS;
        MatchSummary.shared().recordConnection(logName, !disconnected);

        if (inputs.resetOccurred) {
            // Not only the goal: a group would go on to its next step without the mechanism.
            stop();
            failHoming(); // a home position on its way is forgotten again, or never arrived
        }
        if (inputs.externalEncoder && (isHoming() || !Double.isNaN(goalRotations))) {
            // Asked for before the first loop, when nobody knew yet. The IO refused it as well.
            pendingHomeRotations = Double.NaN;
            release();
        }
        checkHoming();
        if (!inputs.connected && !Double.isNaN(goalRotations)) {
            // The motor would act on a goal left behind the moment it returns, before a reboot shows.
            release();
        }
        externalEncoderAlert.set(inputs.externalEncoder);
        // Homing it would not help with an encoder outside the motor
        positionLostAlert.set(resetMonitor.positionLost() && !inputs.externalEncoder);
        disconnectedAlert.set(disconnected);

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

        if (inputs.positionFresh) {
            goalFreshReadings =
                    isAtSetpoint(goalRotations, inputs, toleranceRotations) ? goalFreshReadings + 1 : 0;
            stalePositionLoops = 0;
        } else {
            stalePositionLoops++;
            if (stalePositionLoops >= GOAL_STALE_LOOPS) {
                goalFreshReadings = 0; // positions on both sides of a silence are not in a row
            }
        }
        noPositionAlert.set(
                inputs.connected
                        && inputs.positionTimed
                        && !inputs.externalEncoder // has its own alert
                        && stalePositionLoops >= DISCONNECTED_ALERT_LOOPS);
        boolean positionIsCurrent =
                !inputs.positionTimed
                        || (goalFreshReadings >= GOAL_FRESH_READINGS && stalePositionLoops < GOAL_STALE_LOOPS);
        atSetpoint = positionIsCurrent && isAtSetpoint(goalRotations, inputs, toleranceRotations);

        Logger.recordOutput(logName + "/GoalRotations", goalRotations);
        Logger.recordOutput(logName + "/AtSetpoint", atSetpoint);
        Logger.recordOutput(logName + "/PositionLost", positionLost());
        io.periodic();
    }

    /**
     * True when a goal is set, the motor answers and the logged position is within the tolerance of it. A
     * mechanism that wraps goes the shortest way round, so a whole number of rotations away is there
     * too: from 0.4 to a goal of -0.4 it turns on to 0.6. Static on the logged values, so it is
     * unit-testable and replays exactly.
     */
    static boolean isAtSetpoint(double goalRotations, MotorInputs inputs, double toleranceRotations) {
        double error = inputs.positionRotations - goalRotations;
        if (inputs.continuousWrap) {
            error -= Math.rint(error);
        }
        return isWithinTolerance(error, inputs, toleranceRotations);
    }

    /** For the home position: the motor counts from there, so a whole rotation away is not it. */
    private boolean isAtHome(double homeRotations) {
        return isWithinTolerance(inputs.positionRotations - homeRotations, inputs, toleranceRotations);
    }

    /** False too when the error is NaN: no goal, or no position. */
    private static boolean isWithinTolerance(
            double errorRotations, MotorInputs inputs, double toleranceRotations) {
        return inputs.connected && Math.abs(errorRotations) <= toleranceRotations;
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
     * True when the position may be wrong, so no goal is accepted: from a motor reboot, and from
     * {@link #setHome}, until the motor confirms the position it was homed to. Always with an encoder
     * outside the motor.
     */
    public boolean positionLost() {
        return resetMonitor.positionLost() || isHoming() || inputs.externalEncoder;
    }

    /**
     * Tells the motor where the mechanism is now, at the end of a homing routine with the mechanism
     * at rest. Drops any goal: it was measured from the old zero.
     *
     * <p>Goals are accepted again once the motor has said that it took this very position, and has then
     * sent {@link #HOME_FRESH_READINGS} new readings within the tolerance of it: normally about 0.1 s
     * later. A {@link #goToCommand} started before that waits. An old reading that happens to match
     * proves nothing, nor does a new one from a motor that never took the position. If that does not
     * happen in {@link #HOME_CONFIRM_LOOPS} loops, or the mechanism is driven before it does, the
     * position counts as lost, with the alert on, until it is homed again. So does a home position
     * that is not a real number.
     *
     * <p>With an encoder outside the motor it is refused: nothing is sent to the motor but a stop.
     */
    public void setHome(double rotations) {
        release();
        if (inputs.externalEncoder) {
            return;
        }
        if (!Double.isFinite(rotations)) {
            failHoming();
            return;
        }
        pendingHomeRotations = rotations;
        homeLoopsLeft = HOME_CONFIRM_LOOPS;
        homeFreshReadings = 0;
        io.resetPosition(rotations);
    }

    private boolean isHoming() {
        return !Double.isNaN(pendingHomeRotations);
    }

    private void failHoming() {
        pendingHomeRotations = Double.NaN;
        resetMonitor.markLost();
    }

    /** Ends a homing once the logged inputs prove it, or once it has had its time. */
    private void checkHoming() {
        if (!isHoming()) {
            return;
        }
        if (inputs.confirmedResetRotations != pendingHomeRotations
                || !isAtHome(pendingHomeRotations)) {
            homeFreshReadings = 0;
        } else if (inputs.positionFresh) {
            homeFreshReadings++;
        }
        if (homeFreshReadings >= HOME_FRESH_READINGS) {
            pendingHomeRotations = Double.NaN;
            resetMonitor.markHomed();
        } else if (--homeLoopsLeft <= 0) {
            failHoming();
        }
    }

    /**
     * Drives to a position and ends when there. On a normal finish the closed-loop goal stays set,
     * so the mechanism holds its position until another command takes the mechanism (even one that
     * sets no output), {@link #stop}, {@link #stopCommand} or a disable ends it. Stops the motor
     * only if interrupted; {@link #stop} during the command interrupts it. Zero output is safe for
     * this unloaded bench fixture; a loaded mechanism needs its own safe de-energized state (see
     * docs/how-to-add-a-mechanism.md).
     *
     * <p>While the position is lost, the motor does not answer or its encoder is outside it, it moves
     * nothing and does not finish, so a sequence waits here instead of going on without the mechanism.
     */
    public Command goToCommand(double rotations) {
        if (!Double.isFinite(rotations)) {
            throw new IllegalArgumentException("goToCommand needs a real position. Got " + rotations);
        }
        return run(co -> {
                    // Claims a hold left by an earlier command, so periodic does not stop the motor
                    // while this one still waits for the motor or its home position.
                    goalOwner = currentOwner();
                    // Also for a goal that is held already: the motor may have gone silent since.
                    startGoal();
                    while (true) {
                        setGoal(rotations);
                        if (atSetpoint && goalRotations == rotations) {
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

    private void startGoal() {
        atSetpoint = false;
        goalFreshReadings = 0;
    }

    private void setGoal(double rotations) {
        if (positionLost() || !inputs.connected) {
            return;
        }
        if (rotations != goalRotations) {
            startGoal();
        }
        goalRotations = rotations;
        // Always with the goal: a goal without its owner would look like another command's hold.
        goalOwner = currentOwner();
        io.setPosition(rotations);
    }

    private void setVoltage(double volts) {
        if (isHoming()) {
            // Moving, it could pass the home position in the old count and look confirmed.
            failHoming();
        }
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
