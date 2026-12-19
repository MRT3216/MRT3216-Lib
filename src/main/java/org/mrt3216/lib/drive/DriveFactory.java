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

    /** Creates the pieces of a drive; one implementation per mode. */
    interface Parts {
        GyroIO gyro(SwerveConfig config);

        CanBusIO canBus(SwerveConfig config);

        ModuleIO module(
                SwerveConfig config,
                SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                        constants);
    }

    /**
     * Builds the drive for {@code mode}.
     *
     * @param mode where the code is running
     * @param config this robot's drivetrain description
     * @param simSteerMotor steer motor model for the sim modules (the drive motor model comes from
     *     {@link SwerveConfig#driveMotor()}); ignored outside sim, so replay may pass null
     */
    public static SwerveDrive create(RobotMode mode, SwerveConfig config, DCMotor simSteerMotor) {
        return build(config, parts(mode, simSteerMotor));
    }

    /** Assembles the drive from {@code parts}: the modules in the order FL, FR, BL, BR. */
    static SwerveDrive build(SwerveConfig config, Parts parts) {
        GyroIO gyro = parts.gyro(config);
        CanBusIO canBus = parts.canBus(config);
        ModuleIO fl = parts.module(config, config.frontLeft());
        ModuleIO fr = parts.module(config, config.frontRight());
        ModuleIO bl = parts.module(config, config.backLeft());
        ModuleIO br = parts.module(config, config.backRight());
        return new SwerveDrive(config, gyro, canBus, fl, fr, bl, br);
    }

    /** The parts for {@code mode}. */
    static Parts parts(RobotMode mode, DCMotor simSteerMotor) {
        return switch (mode) {
            case REAL ->
                    new Parts() {
                        @Override
                        public GyroIO gyro(SwerveConfig config) {
                            return new GyroIOPigeon2(config);
                        }

                        @Override
                        public CanBusIO canBus(SwerveConfig config) {
                            return new CanBusIOPhoenix(config.canBus());
                        }

                        @Override
                        public ModuleIO module(
                                SwerveConfig config,
                                SwerveModuleConstants<
                                                TalonFXConfiguration,
                                                TalonFXConfiguration,
                                                CANcoderConfiguration>
                                        constants) {
                            return new ModuleIOTalonFX(config, constants);
                        }
                    };
            case SIM ->
                    new Parts() {
                        @Override
                        public GyroIO gyro(SwerveConfig config) {
                            return new GyroIO() {};
                        }

                        @Override
                        public CanBusIO canBus(SwerveConfig config) {
                            return new CanBusIO() {};
                        }

                        @Override
                        public ModuleIO module(
                                SwerveConfig config,
                                SwerveModuleConstants<
                                                TalonFXConfiguration,
                                                TalonFXConfiguration,
                                                CANcoderConfiguration>
                                        constants) {
                            return new ModuleIOSim(constants, config.driveMotor(), simSteerMotor);
                        }
                    };
            case REPLAY ->
                    new Parts() {
                        @Override
                        public GyroIO gyro(SwerveConfig config) {
                            return new GyroIO() {};
                        }

                        @Override
                        public CanBusIO canBus(SwerveConfig config) {
                            return new CanBusIO() {};
                        }

                        @Override
                        public ModuleIO module(
                                SwerveConfig config,
                                SwerveModuleConstants<
                                                TalonFXConfiguration,
                                                TalonFXConfiguration,
                                                CANcoderConfiguration>
                                        constants) {
                            return new ModuleIO() {};
                        }
                    };
        };
    }
}
