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
import org.mrt3216.lib.drive.DriveCommands.TeleopConfig;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

/**
 * How fast the sticks and the heading controller of {@link DriveCommands} may move the robot: the
 * deadband, the scale from stick to speed, and the heading profile's own limits. The robot of these
 * tests drives 4 m/s and has its wheels 0.3 m out in x and y.
 */
class TeleopDriveLimitsTest {
    private static final double EPS = 1e-6;
    /** 4 m/s at a wheel sqrt(0.3^2 + 0.3^2) m from the center. */
    private static final double MAX_OMEGA = 4.0 / Math.sqrt(0.18);

    /** Records the velocities it is told to drive, at a heading and place the test sets. */
    private static final class RecordingDrive extends SwerveDrive {
        ChassisVelocities last = null;
        Rotation2d heading = Rotation2d.ZERO;
        Translation2d place = Translation2d.ZERO;

        RecordingDrive() {
            super(
                    config(), new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {});
        }

        @Override
        public Rotation2d getRotation() {
            return heading;
        }

        @Override
        public Pose2d getPose() {
            return new Pose2d(place, heading);
        }

        @Override
        public void runVelocity(ChassisVelocities velocities) {
            last = velocities;
        }
    }

    private RecordingDrive drive;

    @BeforeEach
    void enableOnBlue() {
        assertTrue(HAL.initialize());
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        drive = new RecordingDrive();
    }

    @AfterEach
    void disable() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterSubsystem(drive);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** The command's own loops, with nothing else running. */
    private static void loops(Command command, int count) {
        for (int i = 0; i < count; i++) {
            command.execute();
        }
    }

    private ChassisVelocities sticks(TeleopConfig config, double x, double y, double omega) {
        Command command = DriveCommands.joystickDrive(drive, config, () -> x, () -> y, () -> omega);
        command.initialize();
        loops(command, 1);
        return drive.last;
    }

    private static void assertVelocities(
            double vx, double vy, double omega, ChassisVelocities actual, String when) {
        assertEquals(vx, actual.vx, EPS, when + ": vx");
        assertEquals(vy, actual.vy, EPS, when + ": vy");
        assertEquals(omega, actual.omega, EPS, when + ": omega");
    }

    /** The values the AdvantageKit template drives with. */
    @Test
    void theDefaultsAreTheTemplates() {
        assertEquals(new TeleopConfig(0.1, 5.0, 0.4, 8.0, 20.0), TeleopConfig.defaults());
        assertEquals(0.1, TeleopConfig.defaults().deadband());
        assertEquals(5.0, TeleopConfig.defaults().angleKp());
        assertEquals(0.4, TeleopConfig.defaults().angleKd());
        assertEquals(8.0, TeleopConfig.defaults().angleMaxVelocity());
        assertEquals(20.0, TeleopConfig.defaults().angleMaxAcceleration());
    }

    @Test
    void aFullStickAsksForTheRobotsTopSpeedAndNoMore() {
        TeleopConfig config = TeleopConfig.defaults();
        assertVelocities(4.0, 0.0, 0.0, sticks(config, 1.0, 0.0, 0.0), "forward");
        assertVelocities(0.0, 4.0, 0.0, sticks(config, 0.0, 1.0, 0.0), "left");
        assertVelocities(0.0, 0.0, MAX_OMEGA, sticks(config, 0.0, 0.0, 1.0), "counterclockwise");
        assertVelocities(0.0, 0.0, -MAX_OMEGA, sticks(config, 0.0, 0.0, -1.0), "clockwise");
        double each = 4.0 / Math.sqrt(2.0);
        assertVelocities(each, each, 0.0, sticks(config, 1.0, 1.0, 0.0), "into the corner");
        // Halfway between the deadband and the end, squared.
        assertVelocities(1.0, 0.0, 0.0, sticks(config, 0.55, 0.0, 0.0), "halfway");
    }

    @Test
    void sticksInsideTheConfiguredDeadbandDoNotMoveTheRobot() {
        TeleopConfig wide = new TeleopConfig(0.4, 5.0, 0.4, 8.0, 20.0);
        assertVelocities(0.0, 0.0, 0.0, sticks(wide, 0.39, 0.0, 0.0), "x");
        assertVelocities(0.0, 0.0, 0.0, sticks(wide, 0.0, -0.39, 0.0), "y");
        assertVelocities(0.0, 0.0, 0.0, sticks(wide, 0.0, 0.0, 0.39), "rotation");

        Command atAngle =
                DriveCommands.joystickDriveAtAngle(drive, wide, () -> 0.27, () -> -0.27, () -> Rotation2d.ZERO);
        atAngle.initialize();
        loops(atAngle, 2);
        assertVelocities(0.0, 0.0, 0.0, drive.last, "holding a heading");
    }

    /** The driver's forward is the field's, whichever way the robot points. */
    @Test
    void aTurnedRobotDrivesTheSameWayAcrossTheField() {
        drive.heading = Rotation2d.fromDegrees(90.0); // the field's x is now to the robot's right
        TeleopConfig config = TeleopConfig.defaults();
        assertVelocities(0.0, -4.0, 0.0, sticks(config, 1.0, 0.0, 0.0), "forward");
        assertVelocities(4.0, 0.0, 0.0, sticks(config, 0.0, 1.0, 0.0), "left");
    }

    @Test
    void theSticksWorkTheSameWhileAHeadingIsHeld() {
        double[][] sticksAndSpeeds = {{1.0, 0.0, 4.0, 0.0}, {0.0, -1.0, 0.0, -4.0}, {0.0, 0.55, 0.0, 1.0}};
        for (double[] c : sticksAndSpeeds) {
            Command hold =
                    DriveCommands.joystickDriveAtAngle(
                            drive, TeleopConfig.defaults(), () -> c[0], () -> c[1], () -> Rotation2d.ZERO);
            hold.initialize();
            loops(hold, 2);
            assertVelocities(c[2], c[3], 0.0, drive.last, "stick at " + c[0] + ", " + c[1]);
        }
    }

    /** Asks for a heading of a robot that never turns, so what comes out is the profile itself. */
    private double omegaAfter(int loops, TeleopConfig config, double from, double to) {
        drive.heading = new Rotation2d(from);
        Command hold =
                DriveCommands.joystickDriveAtAngle(drive, config, () -> 0.0, () -> 0.0, () -> new Rotation2d(to));
        hold.initialize();
        // The reset to the robot's heading comes first, in a loop of its own.
        for (int i = 0; i < 5 && drive.last == null; i++) {
            loops(hold, 1);
        }
        loops(hold, loops - 1);
        double omega = drive.last.omega;
        drive.last = null;
        return omega;
    }

    /** With P = 1 the turn rate is the distance the profile has gone, in radians. */
    @Test
    void theHeadingProfileKeepsToItsAccelerationAndItsSpeed() {
        TeleopConfig gentle = new TeleopConfig(0.1, 1.0, 0.0, 100.0, 5.0);
        assertEquals(0.5 * 5.0 * 0.4 * 0.4, omegaAfter(20, gentle, 0.0, 3.0), 0.01, "0.4 s at 5 rad/s^2");
        TeleopConfig slow = new TeleopConfig(0.1, 1.0, 0.0, 1.5, 1000.0);
        assertEquals(1.5 * 1.0, omegaAfter(50, slow, 0.0, 3.0), 0.01, "1 s at 1.5 rad/s");
    }

    /** With D = 1 alone it is the speed of the profile. */
    @Test
    void theHeadingControllerUsesItsDerivativeGain() {
        TeleopConfig onlyD = new TeleopConfig(0.1, 0.0, 1.0, 1.5, 1000.0);
        assertEquals(1.5, omegaAfter(20, onlyD, 0.0, 3.0), 0.01);
    }

    @Test
    void aHeadingAcrossTheHalfTurnIsReachedTheShortWay() {
        TeleopConfig instant = new TeleopConfig(0.1, 1.0, 0.0, 1e6, 1e6);
        double twentyDegrees = Math.toRadians(20.0);
        double from = Math.toRadians(170.0);
        assertEquals(twentyDegrees, omegaAfter(5, instant, from, -from), 0.001);
        assertEquals(-twentyDegrees, omegaAfter(5, instant, -from, from), 0.001);
    }

    /** Somebody may have turned the robot since the last time the button was held. */
    @Test
    void everyStartTakesTheHeadingTheRobotHasThen() {
        Rotation2d[] target = {new Rotation2d(1.0)};
        drive.heading = target[0];
        Command hold =
                DriveCommands.joystickDriveAtAngle(
                        drive, TeleopConfig.defaults(), () -> 0.0, () -> 0.0, () -> target[0]);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        for (double heading : new double[] {1.0, -2.0, 2.5}) {
            drive.heading = new Rotation2d(heading);
            target[0] = drive.heading;
            drive.last = null;
            scheduler.schedule(hold);
            for (int i = 0; i < 5; i++) {
                scheduler.run();
            }
            assertEquals(0.0, drive.last.omega, EPS, "already at " + heading);
            scheduler.cancel(hold);
        }
    }

    /** From (1, 1), the point (4, 5) is 3 m along x and 4 m along y. */
    @Test
    void facingAPointTurnsToTheDirectionFromTheRobotToIt() {
        drive.place = new Translation2d(1.0, 1.0);
        TeleopConfig instant = new TeleopConfig(0.1, 1.0, 0.0, 1e6, 1e6);
        Command face =
                DriveCommands.joystickDriveFacingPoint(
                        drive, instant, () -> 0.0, () -> 0.0, () -> new Translation2d(4.0, 5.0));
        face.initialize();
        loops(face, 5);
        assertEquals(Math.toRadians(53.130102), drive.last.omega, 0.001);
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
