// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.hardware.TalonFX;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.Debouncer;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;

/**
 * {@link MechanismIO} backed by any YAMS mechanism (Arm, Elevator, FlyWheel, Pivot...).
 *
 * <p>The same class runs on the real robot and in simulation: YAMS simulates the motor and the
 * mechanism physics itself ({@code simIterate}). Each mechanism's {@code ...IOTalonFX} class only
 * builds the YAMS objects and passes the mechanism here.
 */
public class MechanismIOYams implements MechanismIO {
    private final SmartMechanism mechanism;
    private final SmartMotorController motor;
    private final BooleanSupplier connected;
    private final BooleanSupplier resetOccurred;

    /** Rides out a short CAN hiccup, like the drive modules. */
    private final Debouncer connectedDebounce =
            new Debouncer(0.5, Debouncer.DebounceType.FALLING);

    private boolean resetBaselineTaken = false;

    /**
     * For a TalonFX, the motor's connection and reboots are read too. For any other motor controller
     * they are not known: it always counts as connected and never as rebooted. Use the other
     * constructor to supply them.
     *
     * @param mechanism the YAMS mechanism to drive; its motor controller is read for the logged inputs
     */
    public MechanismIOYams(SmartMechanism mechanism) {
        this(mechanism, talonFX(mechanism));
    }

    private MechanismIOYams(SmartMechanism mechanism, Optional<TalonFX> talon) {
        this(
                mechanism,
                () -> talon.map(TalonFX::isConnected).orElse(true),
                () -> talon.map(TalonFX::hasResetOccurred).orElse(false));
    }

    /**
     * @param mechanism the YAMS mechanism to drive; its motor controller is read for the logged inputs
     * @param connected whether the motor controller answers right now
     * @param resetOccurred whether the motor controller rebooted since the last call; the first
     *     answer is ignored, because it reports the boot itself
     */
    public MechanismIOYams(
            SmartMechanism mechanism, BooleanSupplier connected, BooleanSupplier resetOccurred) {
        this.mechanism = mechanism;
        this.motor = mechanism.getMotorController();
        this.connected = connected;
        this.resetOccurred = resetOccurred;
    }

    private static Optional<TalonFX> talonFX(SmartMechanism mechanism) {
        return mechanism.getMotorController().getMotorController() instanceof TalonFX talon
                ? Optional.of(talon)
                : Optional.empty();
    }

    @Override
    public void updateInputs(MotorInputs inputs) {
        boolean reset = resetOccurred.getAsBoolean() && resetBaselineTaken;
        resetBaselineTaken = true;
        MotorInputs.update(inputs, motor, reset);
        inputs.connected = connectedDebounce.calculate(connected.getAsBoolean());
    }

    @Override
    public void setPosition(double rotations) {
        mechanism.setMechanismPositionSetpoint(Rotations.of(rotations));
    }

    @Override
    public void setVelocity(double rotationsPerSec) {
        mechanism.setMechanismVelocitySetpoint(RotationsPerSecond.of(rotationsPerSec));
    }

    @Override
    public void setVoltage(double volts) {
        mechanism.setVoltageSetpoint(Volts.of(volts));
    }

    @Override
    public void stop() {
        mechanism.setDutyCycleSetpoint(0.0);
    }

    @Override
    public void setPid(double kP, double kI, double kD) {
        motor.setFeedback(kP, kI, kD);
    }

    @Override
    public void resetPosition(double rotations) {
        motor.setEncoderPosition(Rotations.of(rotations));
    }

    @Override
    public void periodic() {
        if (RobotBase.isSimulation()) {
            mechanism.simIterate();
        }
        mechanism.updateTelemetry();
    }
}
