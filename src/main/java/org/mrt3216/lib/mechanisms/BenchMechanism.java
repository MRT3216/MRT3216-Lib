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
public class BenchMechanism extends SubsystemBase {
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
     * so the mechanism holds its position (an arm or elevator copied from this would otherwise fall)
     * until another command or {@link #stop} changes it. Stops the motor only if interrupted.
     */
    public Command goToCommand(double rotations) {
        if (Double.isNaN(rotations)) {
            throw new IllegalArgumentException("goToCommand needs a real position, not NaN");
        }
        return Commands.run(() -> setGoal(rotations), this)
                .until(() -> atSetpoint && goalRotations == rotations)
                .finallyDo(
                        interrupted -> {
                            if (interrupted) {
                                stop();
                            }
                        });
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

    private void stop() {
        goalRotations = Double.NaN;
        atSetpoint = false;
        io.stop();
    }
}
