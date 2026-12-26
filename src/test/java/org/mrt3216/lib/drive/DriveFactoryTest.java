// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertFalse;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.BeforeAll;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.robot.RobotMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;

/**
 * Which IO the factory picks per mode, and that {@code create} builds a drive in sim and replay. The
 * parts for a real robot are built on devices that Phoenix simulates.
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
        return config(MOTOR);
    }

    private static SwerveConfig config(DCMotor driveMotor) {
        return new SwerveConfig(
                null, 0, null, at(0.3, 0.3), at(0.3, -0.3), at(-0.3, 0.3), at(-0.3, -0.3), 4.0, 250.0, true, 50.0, 5.0, 1.5, driveMotor, null, null);
    }

    @BeforeAll
    static void initHal() {
        HAL.initialize();
    }

    /** Records what {@code build} asks for, so the wiring can be checked without hardware. */
    private static final class RecordingParts implements DriveFactory.Parts {
        final GyroIO gyro = new GyroIO() {};
        final CanBusIO canBus = new CanBusIO() {};
        final List<SwerveConfig> gyroConfigs = new ArrayList<>();
        final List<SwerveConfig> canBusConfigs = new ArrayList<>();
        final List<SwerveConfig> moduleConfigs = new ArrayList<>();
        final List<SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>>
                moduleConstants = new ArrayList<>();

        @Override
        public GyroIO gyro(SwerveConfig config) {
            gyroConfigs.add(config);
            return gyro;
        }

        @Override
        public CanBusIO canBus(SwerveConfig config) {
            canBusConfigs.add(config);
            return canBus;
        }

        @Override
        public ModuleIO module(
                SwerveConfig config,
                SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                        constants) {
            moduleConfigs.add(config);
            moduleConstants.add(constants);
            return new ModuleIO() {};
        }
    }

    @Test
    void buildAsksForOneGyroOneCanBusAndFourModulesInCornerOrder() {
        SwerveConfig config = config();
        RecordingParts parts = new RecordingParts();
        SwerveDrive drive = DriveFactory.build(config, parts);
        try {
            assertEquals(1, parts.gyroConfigs.size());
            assertSame(config, parts.gyroConfigs.get(0));
            assertEquals(1, parts.canBusConfigs.size());
            assertSame(config, parts.canBusConfigs.get(0));
            assertEquals(4, parts.moduleConstants.size());
            assertSame(config.frontLeft(), parts.moduleConstants.get(0));
            assertSame(config.frontRight(), parts.moduleConstants.get(1));
            assertSame(config.backLeft(), parts.moduleConstants.get(2));
            assertSame(config.backRight(), parts.moduleConstants.get(3));
            parts.moduleConfigs.forEach(c -> assertSame(config, c));
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
    }

    @Test
    void realModeUsesTheHardwareClasses() {
        // Constructing them needs CAN devices, so check the CAN logger (which does not) and that the
        // real parts are a different set from the sim and replay ones.
        DriveFactory.Parts real = DriveFactory.parts(RobotMode.REAL, null);
        assertTrue(real.canBus(config()) instanceof CanBusIOPhoenix);
        for (RobotMode mode : new RobotMode[] {RobotMode.SIM, RobotMode.REPLAY}) {
            DriveFactory.Parts parts = DriveFactory.parts(mode, MOTOR);
            assertEquals(0, parts.canBus(config()).getClass().getDeclaredMethods().length);
            assertEquals(0, parts.gyro(config()).getClass().getDeclaredMethods().length);
        }
    }

    /** On the devices Phoenix simulates, a real robot gets the classes that talk to them. */
    @Test
    void realModeBuildsTheGyroAndTheModulesOnTheCanBus() throws Exception {
        try (SimulatedModule devices = new SimulatedModule(new CANBus("factory"), 1)) {
            SwerveConfig config =
                    new SwerveConfig(
                            new CANBus("factory"), 4, null, devices.constants, null, null, null, 4.0, 250.0, true,
                            50.0, 5.0, 1.5, MOTOR, null, null);
            DriveFactory.Parts real = DriveFactory.parts(RobotMode.REAL, null);
            devices.onItsThread(
                    () -> {
                        assertInstanceOf(GyroIOPigeon2.class, real.gyro(config));
                        // Handed over, so that it is closed with the devices.
                        devices.io =
                                assertInstanceOf(ModuleIOTalonFX.class, real.module(config, devices.constants));
                    });
        }
    }

    /** Each part must also reach its own place in the drive, not only be asked for. */
    @Test
    void theDriveReadsTheFactorysGyroCanBusAndModulesEachInItsPlace() {
        List<String> read = new ArrayList<>();
        SwerveConfig config = config();
        List<Object> corners =
                List.of(config.frontLeft(), config.frontRight(), config.backLeft(), config.backRight());
        DriveFactory.Parts parts =
                new DriveFactory.Parts() {
                    @Override
                    public GyroIO gyro(SwerveConfig c) {
                        return new GyroIO() {
                            @Override
                            public void updateInputs(GyroIOInputs inputs) {
                                read.add("gyro");
                            }
                        };
                    }

                    @Override
                    public CanBusIO canBus(SwerveConfig c) {
                        return new CanBusIO() {
                            @Override
                            public void updateInputs(CanBusIOInputs inputs) {
                                read.add("CAN bus");
                            }
                        };
                    }

                    @Override
                    public ModuleIO module(
                            SwerveConfig c,
                            SwerveModuleConstants<
                                            TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                                    constants) {
                        double radians = 1.0 + corners.indexOf(constants);
                        return new ModuleIO() {
                            @Override
                            public void updateInputs(ModuleIOInputs inputs) {
                                inputs.drivePositionRad = radians;
                            }
                        };
                    }
                };
        SwerveDrive drive = DriveFactory.build(config, parts);
        try {
            drive.periodic();
            assertTrue(read.contains("gyro"), "gyro");
            assertTrue(read.contains("CAN bus"), "CAN bus");
            for (int i = 0; i < 4; i++) {
                // 1 to 4 radians of a wheel with a radius of 0.05 m
                assertEquals(0.05 * (i + 1), drive.getModulePositions()[i].distance, 1e-9, "module " + i);
            }
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
    }

    @Test
    void simModulesUseTheConfigDriveMotorAndTheGivenSteerMotor() {
        double drive1 = driveSpeedAfterOneStep(DCMotor.getKrakenX60Foc(1), DCMotor.getKrakenX60Foc(1));
        double drive2 = driveSpeedAfterOneStep(DCMotor.getNEO(1), DCMotor.getKrakenX60Foc(1));
        assertNotEquals(drive1, drive2, 1e-6);
        double steer1 = steerSpeedAfterOneStep(DCMotor.getKrakenX60Foc(1), DCMotor.getKrakenX60Foc(1));
        double steer2 = steerSpeedAfterOneStep(DCMotor.getKrakenX60Foc(1), DCMotor.getNEO(1));
        assertNotEquals(steer1, steer2, 1e-6);
    }

    @Test
    void eachSimModuleHasItsOwnGears() {
        SwerveConfig config = config();
        config.backRight().DriveMotorGearRatio = 2.0 * config.frontLeft().DriveMotorGearRatio;
        DriveFactory.Parts sim = DriveFactory.parts(RobotMode.SIM, MOTOR);
        ModuleIO.ModuleIOInputs front = new ModuleIO.ModuleIOInputs();
        ModuleIO.ModuleIOInputs back = new ModuleIO.ModuleIOInputs();
        ModuleIO frontIo = sim.module(config, config.frontLeft());
        ModuleIO backIo = sim.module(config, config.backRight());
        frontIo.setDriveOpenLoop(12.0);
        backIo.setDriveOpenLoop(12.0);
        for (int i = 0; i < 500; i++) {
            frontIo.updateInputs(front);
            backIo.updateInputs(back);
        }
        assertEquals(0.5, back.driveVelocityRadPerSec / front.driveVelocityRadPerSec, 0.02);
    }

    private static double driveSpeedAfterOneStep(DCMotor driveMotor, DCMotor steerMotor) {
        ModuleIO io = simModule(driveMotor, steerMotor);
        io.setDriveOpenLoop(6.0);
        ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
        io.updateInputs(inputs);
        return inputs.driveVelocityRadPerSec;
    }

    private static double steerSpeedAfterOneStep(DCMotor driveMotor, DCMotor steerMotor) {
        ModuleIO io = simModule(driveMotor, steerMotor);
        io.setTurnOpenLoop(6.0);
        ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
        io.updateInputs(inputs);
        return inputs.turnVelocityRadPerSec;
    }

    private static ModuleIO simModule(DCMotor driveMotor, DCMotor steerMotor) {
        SwerveConfig config = config(driveMotor);
        return DriveFactory.parts(RobotMode.SIM, steerMotor).module(config, config.frontLeft());
    }

    @Test
    void createdSimDriveMovesAndReplayDriveStaysStill() {
        for (RobotMode mode : new RobotMode[] {RobotMode.SIM, RobotMode.REPLAY}) {
            // Replay needs no steer motor model: it is ignored outside sim.
            SwerveDrive drive =
                    DriveFactory.create(mode, config(), mode == RobotMode.SIM ? MOTOR : null);
            try {
                for (int i = 0; i < 25; i++) {
                    drive.runVelocity(new ChassisVelocities(1.0, 0.0, 0.0));
                    drive.periodic();
                }
                double travelled = Math.abs(drive.getModulePositions()[0].distance);
                if (mode == RobotMode.SIM) {
                    assertTrue(travelled > 0.01, "sim wheels should turn, moved " + travelled);
                } else {
                    assertEquals(0.0, travelled, 1e-9);
                }
            } finally {
                CommandScheduler.getInstance().unregisterSubsystem(drive);
            }
        }
    }
}
