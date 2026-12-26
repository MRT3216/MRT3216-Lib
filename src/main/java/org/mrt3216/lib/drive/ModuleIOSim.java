// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.Timer;

/**
 * Physics-sim module IO. Uses a DC motor model for drive and turn, with simple PID + feedforward in
 * place of the Talon's onboard loops. Always voltage controlled.
 */
public class ModuleIOSim implements ModuleIO {
    // Tuner X has no separate sim gains, so they live here.
    private static final double DRIVE_KP = 0.05;
    private static final double DRIVE_KD = 0.0;
    private static final double DRIVE_KS = 0.0;
    private static final double DRIVE_KV_ROT = 0.91035; // (volt * secs) / rotation, Tuner X units
    private static final double DRIVE_KV = 1.0 / UnitConversions.rotationsToRadians(1.0 / DRIVE_KV_ROT);
    private static final double TURN_KP = 8.0;
    private static final double TURN_KD = 0.0;

    /** Sim motors do not heat up; they report room temperature. */
    private static final double SIM_TEMPERATURE_CELSIUS = 25.0;
    private static final double SIM_NOMINAL_BATTERY_VOLTS = 12.0;

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;

    private boolean driveClosedLoop = false;
    private boolean turnClosedLoop = false;
    private final PIDController driveController = new PIDController(DRIVE_KP, 0, DRIVE_KD);
    private final PIDController turnController = new PIDController(TURN_KP, 0, TURN_KD);
    private double driveFFVolts = 0.0;
    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;

    /**
     * @param constants Tuner X constants for this module (gear ratios and inertias)
     * @param driveMotor drive motor model, e.g. {@code DCMotor.getKrakenX60Foc(1)}
     * @param turnMotor turn motor model
     */
    public ModuleIOSim(
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                    constants,
            DCMotor driveMotor,
            DCMotor turnMotor) {
        // A DC motor turning an inertia is the same plant as an arm with no gravity.
        driveSim =
                new DCMotorSim(
                        Models.angularPositionFromPhysicalConstants(
                                driveMotor, constants.DriveInertia, constants.DriveMotorGearRatio),
                        driveMotor);
        turnSim =
                new DCMotorSim(
                        Models.angularPositionFromPhysicalConstants(
                                turnMotor, constants.SteerInertia, constants.SteerMotorGearRatio),
                        turnMotor);

        turnController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        // Closed-loop control
        if (driveClosedLoop) {
            driveAppliedVolts =
                    driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
        } else {
            driveController.reset();
        }
        if (turnClosedLoop) {
            turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
        } else {
            turnController.reset();
        }

        // Step the physics
        driveSim.setInputVoltage(Math.clamp(driveAppliedVolts, -12.0, 12.0));
        turnSim.setInputVoltage(Math.clamp(turnAppliedVolts, -12.0, 12.0));
        driveSim.update(0.02);
        turnSim.update(0.02);

        // Drive inputs
        inputs.driveConnected = true;
        inputs.drivePositionRad = driveSim.getAngularPosition();
        inputs.driveVelocityRadPerSec = driveSim.getAngularVelocity();
        inputs.driveAppliedVolts = driveAppliedVolts;
        inputs.driveCurrentAmps = Math.abs(driveSim.getMotorCurrent());
        inputs.driveSupplyCurrentAmps = supplyCurrent(inputs.driveCurrentAmps, driveAppliedVolts);
        inputs.driveTemperatureCelsius = SIM_TEMPERATURE_CELSIUS;
        inputs.driveFaultField = 0;

        // Turn inputs
        inputs.turnConnected = true;
        inputs.turnEncoderConnected = true;
        inputs.turnAbsolutePosition = new Rotation2d(turnSim.getAngularPosition());
        inputs.turnPosition = new Rotation2d(turnSim.getAngularPosition());
        inputs.turnVelocityRadPerSec = turnSim.getAngularVelocity();
        inputs.turnAppliedVolts = turnAppliedVolts;
        inputs.turnCurrentAmps = Math.abs(turnSim.getMotorCurrent());
        inputs.turnSupplyCurrentAmps = supplyCurrent(inputs.turnCurrentAmps, turnAppliedVolts);
        inputs.turnTemperatureCelsius = SIM_TEMPERATURE_CELSIUS;
        inputs.turnFaultField = 0;

        // One odometry sample per loop; high-rate odometry does not matter in sim.
        inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
        inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
        inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
    }

    /**
     * Supply current from stator current: stator current times the duty cycle (applied volts over
     * battery volts), the same relation a real motor controller uses.
     */
    private static double supplyCurrent(double statorAmps, double appliedVolts) {
        return Math.abs(statorAmps * appliedVolts / SIM_NOMINAL_BATTERY_VOLTS);
    }

    @Override
    public void setDriveOpenLoop(double output) {
        driveClosedLoop = false;
        driveAppliedVolts = output;
    }

    @Override
    public void setTurnOpenLoop(double output) {
        turnClosedLoop = false;
        turnAppliedVolts = output;
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {
        driveClosedLoop = true;
        driveFFVolts = DRIVE_KS * Math.signum(velocityRadPerSec) + DRIVE_KV * velocityRadPerSec;
        driveController.setSetpoint(velocityRadPerSec);
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
        turnClosedLoop = true;
        turnController.setSetpoint(rotation.getRadians());
    }
}
