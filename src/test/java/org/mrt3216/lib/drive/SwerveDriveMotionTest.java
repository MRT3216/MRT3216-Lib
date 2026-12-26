// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.CapturedLog;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DriverStationSim;

/**
 * What {@link SwerveDrive} tells its wheels to do, and what it says they are doing. The modules are
 * 0.3 m ahead of or behind the center and 0.3 m to the side; the robot tops out at 4 m/s.
 */
class SwerveDriveMotionTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double ARM = Math.hypot(0.3, 0.3);
    /** Where each wheel points to turn the robot left in place: at right angles to its arm. */
    private static final double[] LEFT_TURN_DEGREES = {135.0, 45.0, -135.0, -45.0};

    private static final class FakeModuleIO implements ModuleIO {
        double turnDegrees = 0.0;
        double metersPerSec = 0.0;
        double toldMetersPerSec = Double.NaN;
        double toldDegrees = Double.NaN;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.turnPosition = Rotation2d.fromDegrees(turnDegrees);
            inputs.driveVelocityRadPerSec = metersPerSec / WHEEL_RADIUS;
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            toldMetersPerSec = velocityRadPerSec * WHEEL_RADIUS;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            toldDegrees = rotation.getDegrees();
        }
    }

    private final FakeModuleIO[] io = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private SwerveDrive drive;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        drive = new SwerveDrive(config(), new GyroIO() {}, io[0], io[1], io[2], io[3]);
        drive.periodic();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().unregisterSubsystem(drive);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    @Test
    void everyWheelGetsItsOwnShareOfATurn() {
        for (int i = 0; i < 4; i++) {
            io[i].turnDegrees = LEFT_TURN_DEGREES[i];
        }
        drive.periodic();
        drive.runVelocity(new ChassisVelocities(0.0, 0.0, 2.0));
        for (int i = 0; i < 4; i++) {
            assertEquals(LEFT_TURN_DEGREES[i], io[i].toldDegrees, 1e-6, "module " + i);
            assertEquals(2.0 * ARM, io[i].toldMetersPerSec, 1e-6, "module " + i);
        }
    }

    /**
     * Forward while turning: held for one loop of 20 ms, the wheels' velocities take the robot
     * straight to where it was told to go, not off to the side.
     */
    @Test
    void turningDoesNotPushTheRobotSideways() {
        drive.runVelocity(new ChassisVelocities(1.5, 0.0, 4.0));
        ChassisVelocities sent = drive.getCommandedFieldVelocities(); // facing 0, so robot-relative
        Transform2d moved = new Twist2d(sent.vx * 0.02, sent.vy * 0.02, sent.omega * 0.02).exp();
        assertEquals(1.5 * 0.02, moved.getX(), 1e-9);
        assertEquals(0.0, moved.getY(), 1e-9);
        assertEquals(4.0 * 0.02, moved.getRotation().getRadians(), 1e-9);
    }

    /** More than the wheels can do: all of them slow down alike, so the robot keeps its path. */
    @Test
    void aCommandBeyondTheTopSpeedIsScaledDownAsAWhole() {
        for (FakeModuleIO module : io) {
            module.turnDegrees = 0.0;
        }
        drive.periodic();
        drive.runVelocity(new ChassisVelocities(6.0, 0.0, 0.0));
        for (int i = 0; i < 4; i++) {
            assertEquals(4.0, io[i].toldMetersPerSec, 1e-6, "module " + i);
        }
        assertEquals(4.0, drive.getCommandedFieldVelocities().vx, 1e-6, "aiming must know");

        // Turning alone: 4 m/s on an arm of 0.42 m is 9.43 rad/s.
        drive.runVelocity(new ChassisVelocities(0.0, 0.0, 20.0));
        assertEquals(4.0 / ARM, drive.getCommandedFieldVelocities().omega, 1e-6);
    }

    @Test
    void theTopSpeedsAreThoseOfTheConfig() {
        assertEquals(4.0, drive.getMaxLinearSpeedMetersPerSec());
        assertEquals(4.0 / ARM, drive.getMaxAngularSpeedRadPerSec(), 1e-9);
    }

    /** Each wheel along its own arm: whichever way the robot is pushed, most of them resist. */
    @Test
    void stoppingWithAnXPointsEveryWheelAtTheCenter() {
        double[] arms = {45.0, -45.0, 135.0, -135.0};
        drive.runVelocity(new ChassisVelocities(1.0, 0.0, 0.0));
        drive.stopWithX();
        for (int i = 0; i < 4; i++) {
            assertEquals(0.0, io[i].toldMetersPerSec, 1e-9, "module " + i);
            // A wheel turned by 180 degrees holds as well.
            double off = Math.abs(Math.sin(Math.toRadians(io[i].toldDegrees - arms[i])));
            assertEquals(0.0, off, 1e-9, "module " + i + " points to " + io[i].toldDegrees);
        }
        drive.runVelocity(new ChassisVelocities(1.0, 0.0, 0.0));
        for (int i = 0; i < 4; i++) {
            assertEquals(0.0, io[i].toldDegrees, 1e-9, "module " + i + " drives on");
        }
    }

    /** Facing left, driving forward: that is to the left on the field. */
    @Test
    void measuredVelocitiesAreTurnedToTheField() {
        drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0)));
        for (FakeModuleIO module : io) {
            module.metersPerSec = 1.5;
        }
        try (CapturedLog log = new CapturedLog()) {
            drive.periodic();
            ChassisVelocities robot =
                    log.outputs()
                            .get(
                                    "SwerveChassisVelocities/Measured",
                                    ChassisVelocities.struct,
                                    new ChassisVelocities());
            assertEquals(1.5, robot.vx, 1e-9, "logged relative to the robot");
            assertEquals(0.0, robot.vy, 1e-9);
        }
        assertEquals(1.5, drive.getChassisVelocities().vx, 1e-9);
        assertEquals(0.0, drive.getFieldVelocities().vx, 1e-9);
        assertEquals(1.5, drive.getFieldVelocities().vy, 1e-9);
    }

    @Test
    void measuredModuleVelocitiesAreLoggedAndAveraged() {
        for (int i = 0; i < 4; i++) {
            io[i].metersPerSec = i + 1.0;
            io[i].turnDegrees = 10.0 * i;
        }
        try (CapturedLog log = new CapturedLog()) {
            drive.periodic();
            SwerveModuleVelocity[] logged =
                    log.outputs()
                            .get(
                                    "SwerveStates/Measured",
                                    SwerveModuleVelocity.struct,
                                    new SwerveModuleVelocity[0]);
            assertEquals(4, logged.length);
            for (int i = 0; i < 4; i++) {
                assertEquals(i + 1.0, logged[i].velocity, 1e-9);
                assertEquals(10.0 * i, logged[i].angle.getDegrees(), 1e-9);
            }
        }
        // 2.5 m/s on average, one turn of the wheel is 0.314 m
        assertEquals(
                2.5 / (2.0 * Math.PI * WHEEL_RADIUS), drive.getFFCharacterizationVelocity(), 1e-9);
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(0.3, 0.3),
                module(0.3, -0.3),
                module(-0.3, 0.3),
                module(-0.3, -0.3),
                4.0,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                null,
                null,
                null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }
}
