// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

/**
 * {@link DriveCommands}: the alliance flip of the drive sticks, the heading-hold sign, and snap45.
 */
class DriveCommandsTest {
    private static final double EPS = 1e-6;

    /** A drive that records the last commanded robot-relative velocity at a fixed heading. */
    private static final class FakeDrive extends SwerveDrive {
        ChassisVelocities lastCommand = null;
        Rotation2d heading = Rotation2d.ZERO;

        FakeDrive() {
            super(
                    config(),
                    new FakeGyroIO(),
                    new FakeModuleIO(),
                    new FakeModuleIO(),
                    new FakeModuleIO(),
                    new FakeModuleIO());
        }

        @Override
        public Rotation2d getRotation() {
            return heading;
        }

        @Override
        public void runVelocity(ChassisVelocities velocities) {
            lastCommand = velocities;
        }
    }

    private static final class FakeGyroIO implements GyroIO {
        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = true;
            inputs.yawPosition = Rotation2d.ZERO;
            inputs.odometryYawTimestamps = new double[0];
            inputs.odometryYawPositions = new Rotation2d[0];
        }
    }

    private static final class FakeModuleIO implements ModuleIO {
        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.odometryTimestamps = new double[0];
            inputs.odometryDrivePositionsRad = new double[0];
            inputs.odometryTurnPositions = new Rotation2d[0];
        }
    }

    /** Runs two scheduler cycles of the command with the robot enabled, then cancels it. */
    private static void runOnce(Command command) {
        CommandScheduler scheduler = CommandScheduler.getInstance();
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        scheduler.schedule(command);
        scheduler.run();
        scheduler.run();
        scheduler.cancel(command);
        scheduler.run();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** When an auto ends early or none runs, the default drive command has the drive during auto. */
    @Test
    void sticksDoNothingDuringAuto() {
        FakeDrive drive = new FakeDrive();
        DriveCommands.TeleopConfig config = DriveCommands.TeleopConfig.defaults();
        for (int axis = 0; axis < 3; axis++) {
            double x = axis == 0 ? 1.0 : 0.0;
            double y = axis == 1 ? 1.0 : 0.0;
            double turn = axis == 2 ? 1.0 : 0.0;
            for (RobotMode mode : new RobotMode[] {RobotMode.AUTONOMOUS, RobotMode.TELEOPERATED}) {
                boolean auto = mode == RobotMode.AUTONOMOUS;
                DriverStationSim.setRobotMode(mode);

                runOnce(DriveCommands.joystickDrive(drive, config, () -> x, () -> y, () -> turn));
                assertEquals(auto, still(drive.lastCommand), mode + ", axis " + axis);

                runOnce(
                        DriveCommands.joystickDriveAtAngle(
                                drive, config, () -> x, () -> y, () -> Rotation2d.ZERO));
                assertEquals(auto || axis == 2, still(drive.lastCommand), mode + ", at an angle, axis " + axis);

                runOnce(
                        DriveCommands.joystickDriveAtAngle(
                                drive, config, () -> x, () -> y, () -> Rotation2d.fromDegrees(90.0)));
                assertTrue(drive.lastCommand.omega > 0.0, "an auto may use it to turn");

                // Straight ahead of the robot, so that it need not turn.
                runOnce(
                        DriveCommands.joystickDriveFacingPoint(
                                drive, config, () -> x, () -> y, () -> new Translation2d(100.0, 0.0)));
                assertEquals(
                        auto || axis == 2, still(drive.lastCommand), mode + ", at a point, axis " + axis);
            }
        }
    }

    private static boolean still(ChassisVelocities velocities) {
        return Math.abs(velocities.vx) < EPS
                && Math.abs(velocities.vy) < EPS
                && Math.abs(velocities.omega) < EPS;
    }

    @Test
    void forwardStickIsFieldForwardOnBlueAndFieldBackwardOnRed() {
        FakeDrive drive = new FakeDrive();
        Command forward =
                DriveCommands.joystickDrive(
                        drive, DriveCommands.TeleopConfig.defaults(), () -> 1.0, () -> 0.0, () -> 0.0);
        try {
            // Blue: +X on the stick is +X on the field, so +X robot-relative at heading zero.
            DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
            DriverStationSim.notifyNewData();
            runOnce(forward);
            assertNotNull(drive.lastCommand);
            assertTrue(drive.lastCommand.vx > 0.0, "blue forward stick should drive forward");
            assertEquals(0.0, drive.lastCommand.vy, EPS);

            // Red: the driver faces the other way, so the same stick means -X robot-relative.
            drive.lastCommand = null;
            DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
            DriverStationSim.notifyNewData();
            runOnce(forward);
            assertNotNull(drive.lastCommand);
            assertTrue(drive.lastCommand.vx < 0.0, "red forward stick should drive backward");
            assertEquals(0.0, drive.lastCommand.vy, EPS);
        } finally {
            DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
            DriverStationSim.notifyNewData();
        }
    }

    @Test
    void headingHoldTurnsTowardTheTarget() {
        FakeDrive drive = new FakeDrive();
        drive.heading = Rotation2d.ZERO;
        // Target 90 degrees CCW: the controller must command a positive (CCW) turn rate.
        Command hold =
                DriveCommands.joystickDriveAtAngle(
                        drive,
                        DriveCommands.TeleopConfig.defaults(),
                        () -> 0.0,
                        () -> 0.0,
                        () -> Rotation2d.fromDegrees(90.0));
        runOnce(hold);
        assertNotNull(drive.lastCommand);
        assertTrue(drive.lastCommand.omega > 0.0, "holding +90 degrees from 0 should turn CCW");
    }

    @Test
    void snap45RoundsToTheNearestDiagonal() {
        assertEquals(45.0, DriveCommands.snap45(Rotation2d.fromDegrees(44.0)).getDegrees(), EPS);
        assertEquals(45.0, DriveCommands.snap45(Rotation2d.fromDegrees(46.0)).getDegrees(), EPS);
        assertEquals(0.0, DriveCommands.snap45(Rotation2d.fromDegrees(22.0)).getDegrees(), EPS);
        assertEquals(-45.0, DriveCommands.snap45(Rotation2d.fromDegrees(-44.0)).getDegrees(), EPS);
        assertEquals(90.0, DriveCommands.snap45(Rotation2d.fromDegrees(89.0)).getDegrees(), EPS);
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
        m.WheelRadius = 0.05;
        return m;
    }
}
