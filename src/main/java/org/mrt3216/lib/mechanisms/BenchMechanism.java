// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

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
 */
public class BenchMechanism implements Mechanism {
    private final String logName;
    private final MechanismIO io;
    private final double toleranceRotations;
    private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

    private double goalRotations = Double.NaN;
    private boolean atSetpoint = false;

    /**
     * @param logName log key prefix, e.g. {@code "BenchMechanism"}
     * @param ioFactory builds the IO for this subsystem. YAMS needs the subsystem to build its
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

    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(logName, inputs);
        MatchSummary.shared().recordMotorTemperature(logName, inputs.temperatureCelsius);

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

    /** Drives to a position and ends when there; stops the motor if interrupted. */
    public Command goToCommand(double rotations) {
        if (Double.isNaN(rotations)) {
            throw new IllegalArgumentException("goToCommand needs a real position, not NaN");
        }
        return run(co -> {
                    do {
                        setGoal(rotations);
                        co.yield();
                    } while (!atSetpoint);
                    stop();
                })
                .whenCanceled(this::stop)
                .named(logName + " Go To " + rotations);
    }

    /** Runs open loop at a voltage until interrupted, then stops. */
    public Command runVoltsCommand(double volts) {
        return runRepeatedly(() -> setVoltage(volts))
                .whenCanceled(this::stop)
                .named(logName + " Run " + volts + " V");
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

    private void stop() {
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.stop();
    }
}
