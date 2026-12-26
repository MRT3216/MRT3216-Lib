// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.DCMotorSim;

/**
 * Plain WPILib physics {@link MechanismIO}: a DC motor model turning an inertia through a gearbox,
 * with a PID loop standing in for the motor controller. No vendor library, so unit tests and
 * simulation can run any mechanism that goes through {@link MechanismIO}.
 *
 * <p>Position and velocity are mechanism rotations, after gearing. The sim steps once per {@link
 * #updateInputs}, which the subsystem calls once per 20 ms loop.
 */
public class MechanismIOSim implements MechanismIO {
    private static final double LOOP_SECONDS = 0.02;
    private static final double SIM_TEMPERATURE_CELSIUS = 25.0;
    private static final double NOMINAL_BATTERY_VOLTS = 12.0;

    private enum Mode {
        VOLTAGE,
        POSITION,
        VELOCITY
    }

    private final DCMotorSim sim;
    private final PIDController controller;
    private Mode mode = Mode.VOLTAGE;
    private double appliedVolts = 0.0;
    private double setpointRotations = Double.NaN;
    private double confirmedResetRotations = Double.NaN;
    private final double velocityFeedForwardVoltsPerRps;

    /**
     * @param motor the motor model, e.g. {@code DCMotor.getKrakenX60(1)}
     * @param gearReduction motor turns per mechanism turn (greater than 1 slows the mechanism)
     * @param inertiaKgM2 moment of inertia of the mechanism about its axis, kg m^2
     * @param kP position or velocity loop gain, volts per rotation (or per rotation per second)
     */
    public MechanismIOSim(DCMotor motor, double gearReduction, double inertiaKgM2, double kP) {
        sim =
                new DCMotorSim(
                        Models.angularPositionFromPhysicalConstants(motor, inertiaKgM2, gearReduction),
                        motor);
        controller = new PIDController(kP, 0.0, 0.0);
        // Volts per (mechanism rotation per second) to hold a speed against back-EMF.
        velocityFeedForwardVoltsPerRps = UnitConversions.rotationsToRadians(1.0) / motor.Kv * gearReduction;
    }

    @Override
    public void updateInputs(MotorInputs inputs) {
        switch (mode) {
            case POSITION ->
                    appliedVolts = controller.calculate(UnitConversions.radiansToRotations(sim.getAngularPosition()));
            case VELOCITY ->
                    appliedVolts =
                            velocityFeedForwardVoltsPerRps * setpointRotations
                                    + controller.calculate(
                                            UnitConversions.radiansToRotations(sim.getAngularVelocity()));
            case VOLTAGE -> {}
        }
        appliedVolts = Math.clamp(appliedVolts, -NOMINAL_BATTERY_VOLTS, NOMINAL_BATTERY_VOLTS);
        sim.setInputVoltage(appliedVolts);
        sim.update(LOOP_SECONDS);

        inputs.positionRotations = UnitConversions.radiansToRotations(sim.getAngularPosition());
        inputs.velocityRotationsPerSec = UnitConversions.radiansToRotations(sim.getAngularVelocity());
        inputs.setpointRotations = mode == Mode.POSITION ? setpointRotations : Double.NaN;
        inputs.appliedVolts = appliedVolts;
        inputs.statorCurrentAmps = Math.abs(sim.getMotorCurrent());
        inputs.supplyCurrentAmps =
                Math.abs(inputs.statorCurrentAmps * appliedVolts / NOMINAL_BATTERY_VOLTS);
        inputs.temperatureCelsius = SIM_TEMPERATURE_CELSIUS;
        inputs.confirmedResetRotations = confirmedResetRotations;
        inputs.positionFresh = true;
        inputs.positionTimed = true;
    }

    @Override
    public void setPosition(double rotations) {
        if (mode != Mode.POSITION) {
            controller.reset();
        }
        mode = Mode.POSITION;
        setpointRotations = rotations;
        controller.setSetpoint(rotations);
    }

    @Override
    public void setVelocity(double rotationsPerSec) {
        if (mode != Mode.VELOCITY) {
            controller.reset();
        }
        mode = Mode.VELOCITY;
        setpointRotations = rotationsPerSec;
        controller.setSetpoint(rotationsPerSec);
    }

    @Override
    public void setVoltage(double volts) {
        mode = Mode.VOLTAGE;
        appliedVolts = volts;
    }

    @Override
    public void stop() {
        setVoltage(0.0);
    }

    @Override
    public void setPid(double kP, double kI, double kD) {
        controller.setPID(kP, kI, kD);
    }

    @Override
    public void resetPosition(double rotations) {
        sim.setAngle(UnitConversions.rotationsToRadians(rotations));
        confirmedResetRotations = rotations;
    }
}
