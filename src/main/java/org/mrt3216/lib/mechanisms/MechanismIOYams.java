// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import org.wpilib.framework.RobotBase;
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

    /**
     * @param mechanism the YAMS mechanism to drive; its motor controller is read for the logged inputs
     */
    public MechanismIOYams(SmartMechanism mechanism) {
        this.mechanism = mechanism;
        this.motor = mechanism.getMotorController();
    }

    @Override
    public void updateInputs(MotorInputs inputs) {
        MotorInputs.update(inputs, motor);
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
