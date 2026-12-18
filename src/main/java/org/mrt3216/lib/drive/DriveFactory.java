// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.mrt3216.lib.robot.RobotMode;
import org.wpilib.math.system.DCMotor;

/**
 * Builds the {@link SwerveDrive} for the mode the code is running in, so each robot stops copying
 * the same real / sim / replay switch.
 *
 * <ul>
 *   <li>{@link RobotMode#REAL}: a Pigeon 2, four TalonFX modules and the CAN bus health logger
 *       ({@link GyroIOPigeon2}, {@link ModuleIOTalonFX}, {@link CanBusIOPhoenix}).
 *   <li>{@link RobotMode#SIM}: no gyro IO (the drive integrates module motion), four {@link
 *       ModuleIOSim} and no CAN bus logging.
 *   <li>{@link RobotMode#REPLAY}: empty IO, so every input comes from the log.
 * </ul>
 *
 * Button bindings and vision stay in each robot.
 */
public final class DriveFactory {
    private DriveFactory() {}

    /**
     * Builds the drive for {@code mode}.
     *
     * @param mode where the code is running
     * @param config this robot's drivetrain description
     * @param simSteerMotor steer motor model for the sim modules (the drive motor model comes from
     *     {@link SwerveConfig#driveMotor()}); ignored outside sim
     */
    public static SwerveDrive create(RobotMode mode, SwerveConfig config, DCMotor simSteerMotor) {
        return new SwerveDrive(
                config,
                gyroIO(mode, config),
                canBusIO(mode, config),
                moduleIO(mode, config, config.frontLeft(), simSteerMotor),
                moduleIO(mode, config, config.frontRight(), simSteerMotor),
                moduleIO(mode, config, config.backLeft(), simSteerMotor),
                moduleIO(mode, config, config.backRight(), simSteerMotor));
    }

    /** The gyro IO for {@code mode}: the Pigeon 2 on a robot, a no-op in sim and replay. */
    static GyroIO gyroIO(RobotMode mode, SwerveConfig config) {
        return switch (mode) {
            case REAL -> new GyroIOPigeon2(config);
            case SIM, REPLAY -> new GyroIO() {};
        };
    }

    /**
     * The CAN bus health source for {@code mode}: {@link CanBusIOPhoenix} on a robot (so {@code
     * Drive/CanBus/*} is logged), a no-op in sim and replay.
     */
    static CanBusIO canBusIO(RobotMode mode, SwerveConfig config) {
        return switch (mode) {
            case REAL -> new CanBusIOPhoenix(config.canBus());
            case SIM, REPLAY -> new CanBusIO() {};
        };
    }

    /** The module IO for one module in {@code mode}. */
    static ModuleIO moduleIO(
            RobotMode mode,
            SwerveConfig config,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                    constants,
            DCMotor simSteerMotor) {
        return switch (mode) {
            case REAL -> new ModuleIOTalonFX(config, constants);
            case SIM -> new ModuleIOSim(constants, config.driveMotor(), simSteerMotor);
            case REPLAY -> new ModuleIO() {};
        };
    }
}
