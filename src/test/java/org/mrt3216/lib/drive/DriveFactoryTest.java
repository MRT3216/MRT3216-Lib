// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertFalse;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.robot.RobotMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;

/**
 * Which IO the factory picks per mode, and that {@code create} builds a drive in sim and replay. The
 * real-hardware modules and gyro need CAN devices, so they are checked on the robot.
 */
class DriveFactoryTest {
    private static final DCMotor MOTOR = DCMotor.getKrakenX60Foc(1);

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module() {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> c =
                new SwerveModuleConstants<>();
        c.DriveMotorGearRatio = 6.0;
        c.SteerMotorGearRatio = 12.0;
        c.DriveInertia = 0.01;
        c.SteerInertia = 0.004;
        c.WheelRadius = 0.05;
        return c;
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            at(double x, double y) {
        var c = module();
        c.LocationX = x;
        c.LocationY = y;
        return c;
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null, 0, null, at(0.3, 0.3), at(0.3, -0.3), at(-0.3, 0.3), at(-0.3, -0.3), 4.0, 250.0, true, 50.0, 5.0, 1.5, MOTOR, null, null);
    }

    @BeforeAll
    static void initHal() {
        HAL.initialize();
    }

    @Test
    void simBuildsSimModules() {
        ModuleIO io = DriveFactory.moduleIO(RobotMode.SIM, config(), module(), MOTOR);
        assertInstanceOf(ModuleIOSim.class, io);
    }

    @Test
    void replayModuleIOIsInert() {
        ModuleIO io = DriveFactory.moduleIO(RobotMode.REPLAY, config(), module(), null);
        assertEquals(0, io.getClass().getDeclaredMethods().length);
        ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
        io.updateInputs(inputs);
        assertFalse(inputs.driveConnected);
        assertFalse(inputs.turnConnected);
    }

    @Test
    void simAndReplayGyroAreInert() {
        for (RobotMode mode : new RobotMode[] {RobotMode.SIM, RobotMode.REPLAY}) {
            GyroIO gyro = DriveFactory.gyroIO(mode, config());
            assertEquals(0, gyro.getClass().getDeclaredMethods().length);
            GyroIO.GyroIOInputs inputs = new GyroIO.GyroIOInputs();
            gyro.updateInputs(inputs);
            assertFalse(inputs.connected);
        }
    }

    @Test
    void canBusLoggingIsOnlyForRealRobots() {
        assertInstanceOf(CanBusIOPhoenix.class, DriveFactory.canBusIO(RobotMode.REAL, config()));
        for (RobotMode mode : new RobotMode[] {RobotMode.SIM, RobotMode.REPLAY}) {
            assertEquals(
                    0, DriveFactory.canBusIO(mode, config()).getClass().getDeclaredMethods().length);
        }
    }

    @Test
    void createBuildsADriveInSimAndReplay() {
        // Replay needs no steer motor model: it is ignored outside sim.
        for (RobotMode mode : new RobotMode[] {RobotMode.SIM, RobotMode.REPLAY}) {
            SwerveDrive drive =
                    DriveFactory.create(mode, config(), mode == RobotMode.SIM ? MOTOR : null);
            try {
                drive.periodic();
                assertEquals(0.0, drive.getPose().getX(), 1e-9);
            } finally {
                CommandScheduler.getInstance().unregisterSubsystem(drive);
            }
        }
    }
}
