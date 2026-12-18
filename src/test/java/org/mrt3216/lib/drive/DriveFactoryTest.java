// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertSame;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.robot.RobotMode;
import org.wpilib.math.system.DCMotor;

/**
 * Which IO the factory picks per mode. The real-hardware branch needs CAN devices, so it is checked
 * on the robot; building a whole drive is skipped here because alert IDs are global to a JVM.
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
        return c;
    }

    private static SwerveConfig config() {
        var m = module();
        return new SwerveConfig(
                null, 0, null, m, m, m, m, 4.0, 250.0, true, 50.0, 5.0, 1.5, MOTOR, null, null);
    }

    @Test
    void simBuildsSimModules() {
        ModuleIO io = DriveFactory.moduleIO(RobotMode.SIM, config(), module(), MOTOR);
        assertInstanceOf(ModuleIOSim.class, io);
    }

    @Test
    void replayBuildsEmptyModuleIO() {
        ModuleIO io = DriveFactory.moduleIO(RobotMode.REPLAY, config(), module(), MOTOR);
        assertEquals(ModuleIO.class, io.getClass().getInterfaces()[0]);
        assertEquals(0, io.getClass().getDeclaredFields().length);
    }

    @Test
    void simAndReplayGyroAreEmpty() {
        for (RobotMode mode : new RobotMode[] {RobotMode.SIM, RobotMode.REPLAY}) {
            GyroIO gyro = DriveFactory.gyroIO(mode, config());
            assertSame(GyroIO.class, gyro.getClass().getInterfaces()[0]);
        }
    }
}
