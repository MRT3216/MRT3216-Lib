// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;
import yams.core.motorcontrollers.SmartMotorController;

/**
 * Logged inputs for one YAMS motor. This is the replay boundary for a YAMS mechanism: read the
 * motor into these inputs, call {@code Logger.processInputs}, and make every decision (at-setpoint
 * checks, state machines, interlocks) from these fields, never from the motor directly. Then a
 * match log replays through the subsystem with the same results.
 *
 * <p>Usage in a subsystem:
 *
 * <pre>{@code
 * private final MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
 *
 * public void periodic() {
 *     MotorInputs.update(inputs, motor);          // real/sim only; no-op values in replay
 *     Logger.processInputs("Intake/Pivot", inputs);
 *     pivot.updateTelemetry();
 * }
 *
 * public boolean atAngle(double rotations) {
 *     return Math.abs(inputs.positionRotations - rotations) < 0.01;
 * }
 * }</pre>
 */
@AutoLog
public class MotorInputs {
    /** Mechanism position (after gearing), rotations. */
    public double positionRotations = 0.0;
    /** Mechanism velocity (after gearing), rotations per second. */
    public double velocityRotationsPerSec = 0.0;
    /** Closed-loop position setpoint, rotations; NaN when not in position control. */
    public double setpointRotations = Double.NaN;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double temperatureCelsius = 0.0;
    /**
     * True for the loop in which the motor controller reported that it rebooted (TalonFX {@code
     * hasResetOccurred()}). Feed it to {@link MotorResetMonitor}. Always false in sim unless a test
     * sets it.
     */
    public boolean resetOccurred = false;
    /**
     * True when the motor controller says that it has no Phoenix Pro license, whether it needs one or
     * not. False when it has one, has not answered yet, or the IO cannot tell.
     */
    public boolean proLicenseMissing = false;
    /**
     * Whether the motor controller answers, as far as the IO knows right now: no delay is added. A
     * TalonFX itself takes up to half a second to be called silent; {@link #positionRecent} notices it
     * sooner. While false every other field is its last known value, so
     * no decision may trust them. True unless the IO says otherwise (a sim, a log from before this
     * field).
     */
    public boolean connected = true;
    /**
     * The position of the last {@link MechanismIO#resetPosition}, once the motor controller has said
     * that it took it and, for a TalonFX, has sent a position 0.1 s later. NaN from the call until
     * then, when it refused or did not answer, after a reboot, and when the IO cannot tell. For a
     * TalonFX also after a gap in its positions: that can be a reboot that is not reported yet.
     */
    public double confirmedResetRotations = Double.NaN;
    /**
     * Whether {@link #positionRotations} is recent enough to say that the mechanism has arrived. True
     * unless the IO says otherwise (one that cannot tell, a log from before this field). Known limit: such
     * an old log can replay a move as finished that was still waiting for a new position.
     */
    public boolean positionRecent = true;
    /**
     * Whether the motor takes the shortest way round to a goal (YAMS continuous wrapping), so that it
     * can stop a whole number of rotations away from it: the same angle. {@link #positionRotations} is
     * not wrapped.
     */
    public boolean continuousWrap = false;
    /**
     * Whether the position is that of an encoder outside the motor (CANcoder, CANdi). It can fail and
     * go on sending an old position, so nothing may home or go to a position on it.
     */
    public boolean externalEncoder = false;

    /**
     * Copies the motor's current state into {@code inputs}. Call before {@code processInputs}.
     *
     * @param inputs the inputs to fill
     * @param motor the YAMS motor controller
     */
    public static void update(MotorInputs inputs, SmartMotorController motor) {
        update(inputs, motor, false);
    }

    /**
     * Same as {@link #update(MotorInputs, SmartMotorController)}, with the reset flag the IO read from
     * the device (for a TalonFX, {@code hasResetOccurred()}; it reports each reset once).
     *
     * @param inputs the inputs to fill
     * @param motor the YAMS motor controller
     * @param resetOccurred whether the device reported a reboot since the last call
     */
    public static void update(MotorInputs inputs, SmartMotorController motor, boolean resetOccurred) {
        inputs.resetOccurred = resetOccurred;
        inputs.positionRotations = motor.getMechanismPosition().in(Rotations);
        inputs.velocityRotationsPerSec = motor.getMechanismVelocity().in(RotationsPerSecond);
        inputs.setpointRotations =
                motor.getMechanismPositionSetpoint().map(angle -> angle.in(Rotations)).orElse(Double.NaN);
        inputs.appliedVolts = motor.getVoltage().in(Volts);
        inputs.statorCurrentAmps = motor.getStatorCurrent().in(Amps);
        inputs.supplyCurrentAmps = motor.getSupplyCurrent().map(current -> current.in(Amps)).orElse(0.0);
        inputs.temperatureCelsius = motor.getTemperature().in(Celsius);
    }
}
