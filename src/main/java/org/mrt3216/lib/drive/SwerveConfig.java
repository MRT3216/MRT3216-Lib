// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;

/**
 * Everything the shared swerve code needs to know about one robot's drivetrain.
 *
 * <p>Each robot builds one of these in its own {@code DriveConstants} from the CTRE Tuner X
 * generated {@code TunerConstants}, plus a few values Tuner X does not know (mass, MOI, wheel
 * friction, PathPlanner gains). Nothing robot-specific should live in the lib itself.
 *
 * @param canBus CAN bus that all drivetrain devices share (a Systemcore port or a CANivore)
 * @param pigeonId CAN ID of the Pigeon 2
 * @param pigeonConfigs Pigeon 2 configs to apply, or null to keep what is stored in it, such as the
 *     mount calibration from Tuner X. Configs given here replace that calibration too
 * @param frontLeft Tuner X module constants for the front-left module
 * @param frontRight Tuner X module constants for the front-right module
 * @param backLeft Tuner X module constants for the back-left module
 * @param backRight Tuner X module constants for the back-right module
 * @param maxLinearSpeedMetersPerSec measured free speed of the robot at 12 V
 * @param odometryFrequencyHz rate the odometry thread samples the modules (250 Hz on CAN FD)
 * @param canFd true if the bus is CAN FD, so the odometry thread can block on synchronized signals
 * @param robotMassKg robot mass with bumpers and battery, for PathPlanner
 * @param robotMoiKgMetersSq robot moment of inertia about its center, for PathPlanner
 * @param wheelCof wheel coefficient of friction, for PathPlanner
 * @param driveMotor one drive motor model (e.g. {@code DCMotor.getKrakenX60Foc(1)})
 * @param pathTranslationPid PathPlanner translation feedback gains
 * @param pathRotationPid PathPlanner rotation feedback gains
 */
public record SwerveConfig(
        CANBus canBus,
        int pigeonId,
        Pigeon2Configuration pigeonConfigs,
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                frontLeft,
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                frontRight,
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                backLeft,
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                backRight,
        double maxLinearSpeedMetersPerSec,
        double odometryFrequencyHz,
        boolean canFd,
        double robotMassKg,
        double robotMoiKgMetersSq,
        double wheelCof,
        DCMotor driveMotor,
        PIDConstants pathTranslationPid,
        PIDConstants pathRotationPid) {

    /**
     * Refuses numbers the drive cannot work with, when the robot program starts. Later they fail
     * quietly: a top speed that is not a real number, for example, turns off {@link OdometryGuard}'s
     * check for wheels that jump.
     *
     * @throws IllegalArgumentException if a number is not finite and above zero
     */
    public SwerveConfig {
        requirePositive("maxLinearSpeedMetersPerSec", maxLinearSpeedMetersPerSec);
        requirePositive("odometryFrequencyHz", odometryFrequencyHz);
        requirePositive("robotMassKg", robotMassKg);
        requirePositive("robotMoiKgMetersSq", robotMoiKgMetersSq);
        requirePositive("wheelCof", wheelCof);
        requireWheelRadius("frontLeft", frontLeft);
        requireWheelRadius("frontRight", frontRight);
        requireWheelRadius("backLeft", backLeft);
        requireWheelRadius("backRight", backRight);
    }

    private static void requirePositive(String name, double value) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(
                    "SwerveConfig needs " + name + " above zero. Got " + value);
        }
    }

    /** A config without modules is allowed: the gyro alone needs none. */
    private static void requireWheelRadius(String name, SwerveModuleConstants<?, ?, ?> module) {
        if (module != null) {
            requirePositive(name + ".WheelRadius", module.WheelRadius);
        }
    }

    /** Module constants in the order FL, FR, BL, BR. */
    public List<
                    SwerveModuleConstants<
                            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>>
            modules() {
        return List.of(frontLeft, frontRight, backLeft, backRight);
    }

    /** Module positions relative to the robot center, in the order FL, FR, BL, BR. */
    public Translation2d[] moduleTranslations() {
        return new Translation2d[] {
            new Translation2d(frontLeft.LocationX, frontLeft.LocationY),
            new Translation2d(frontRight.LocationX, frontRight.LocationY),
            new Translation2d(backLeft.LocationX, backLeft.LocationY),
            new Translation2d(backRight.LocationX, backRight.LocationY)
        };
    }

    /** Distance from the robot center to the farthest module, in meters. */
    public double driveBaseRadiusMeters() {
        double radius = 0.0;
        for (Translation2d translation : moduleTranslations()) {
            radius = Math.max(radius, translation.getNorm());
        }
        return radius;
    }

    /** Maximum angular speed in radians per second, from the linear speed and base radius. */
    public double maxAngularSpeedRadPerSec() {
        return maxLinearSpeedMetersPerSec / driveBaseRadiusMeters();
    }

    /** Wheel radius in meters (taken from the front-left module; all modules must match). */
    public double wheelRadiusMeters() {
        return frontLeft.WheelRadius;
    }

    /** Builds the PathPlanner robot config from this drivetrain. */
    public RobotConfig pathPlannerConfig() {
        return new RobotConfig(
                robotMassKg,
                robotMoiKgMetersSq,
                new ModuleConfig(
                        frontLeft.WheelRadius,
                        maxLinearSpeedMetersPerSec,
                        wheelCof,
                        driveMotor.withReduction(frontLeft.DriveMotorGearRatio),
                        frontLeft.SlipCurrent,
                        1),
                moduleTranslations());
    }
}
