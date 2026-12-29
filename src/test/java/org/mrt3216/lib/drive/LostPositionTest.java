// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.Arrays;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.auto.DriveToPose;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * {@link DriveToPose} on a whole {@link SwerveDrive} whose wheels stop reporting while the motors go
 * on turning at the last speed they were told.
 */
class LostPositionTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double DT = 0.02;

    /** A wheel that does what it is told at once, whether or not anybody hears from it. */
    private static final class FakeModuleIO implements ModuleIO {
        double speedRadPerSec = 0.0;
        double positionRad = 0.0;
        Rotation2d angle = Rotation2d.ZERO;
        boolean answers = true;
        /** The reading thread stopped, for every wheel: no samples, but the motors still answer. */
        boolean sampled = true;
        /** How old this loop's sample is. The wheel went on turning since. */
        double sampleAgeSecs = 0.0;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.driveVelocityRadPerSec = speedRadPerSec;
            inputs.turnPosition = angle;
            int count = sampled ? 1 : 0;
            inputs.odometryTimestamps = new double[count];
            inputs.odometryDrivePositionsRad = new double[count];
            inputs.odometryTurnPositions = new Rotation2d[count];
            inputs.odometryValid = new boolean[count];
            Arrays.fill(inputs.odometryTimestamps, Timer.getTimestamp() - sampleAgeSecs);
            Arrays.fill(
                    inputs.odometryDrivePositionsRad, positionRad - speedRadPerSec * sampleAgeSecs);
            Arrays.fill(inputs.odometryTurnPositions, angle);
            Arrays.fill(inputs.odometryValid, answers);
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            speedRadPerSec = velocityRadPerSec;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            speedRadPerSec = 0.0; // only ever told to stop here
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            angle = rotation;
        }
    }

    private final FakeModuleIO[] modules = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private SwerveDrive drive;

    @BeforeEach
    void start() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        drive = new SwerveDrive(config(), new GyroIO() {}, modules[0], modules[1], modules[2], modules[3]);
        loop();
        loop();
    }

    @AfterEach
    void putRight() {
        answerAll();
        drive.setPose(Pose2d.ZERO);
        loop(); // alerts are shared by every drive in this JVM, so none may stay on
        loop();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    private void answerAll() {
        for (FakeModuleIO module : modules) {
            module.answers = true;
            module.sampled = true;
        }
    }

    /** Lets the wheels turn for one loop, then reads them. */
    private void loop() {
        SimHooks.stepTiming(DT);
        for (FakeModuleIO module : modules) {
            module.positionRad += module.speedRadPerSec * DT;
        }
        drive.periodic();
    }

    private double trueX() {
        return modules[0].positionRad * WHEEL_RADIUS;
    }

    private DriveToPose underWay(double toX) {
        DriveToPose command =
                new DriveToPose(
                        drive,
                        () -> new Pose2d(toX, 0.0, Rotation2d.ZERO),
                        DriveToPose.Config.defaults(),
                        true);
        command.initialize();
        for (int i = 0; i < 40; i++) {
            command.execute();
            assertFalse(command.isFinished());
            loop();
        }
        assertTrue(drive.getChassisVelocities().vx > 2.0, "under way");
        return command;
    }

    /** Runs the command until it ends, as the scheduler does. */
    private int loopsUntilItEnds(DriveToPose command) {
        for (int i = 1; i <= 300; i++) {
            command.execute();
            if (command.isFinished()) {
                boolean arrived = command.atGoal();
                command.end(false);
                assertEquals(arrived, command.atGoal());
                return i;
            }
            loop();
        }
        throw new AssertionError("still driving after 6 s, at " + trueX() + " m");
    }

    private static boolean heldAlert() {
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.text.startsWith("Too few swerve modules"));
    }

    @Test
    void withTooFewWheelsHeardTheCommandStopsWithinTheLimitAndHasNotArrived() {
        for (int lost = 3; lost <= 4; lost++) {
            answerAll();
            loop();
            loop();
            drive.setPose(Pose2d.ZERO);
            DriveToPose command = underWay(8.0);
            for (int i = 0; i < lost; i++) {
                modules[i].answers = false;
            }
            double from = trueX();
            loop();
            int loops = loopsUntilItEnds(command);
            assertTrue(loops * DT >= 0.2 && loops * DT <= 0.3, lost + " lost: " + loops + " loops");
            assertFalse(command.atGoal());
            assertTrue(trueX() - from < 1.0, "drove on for " + (trueX() - from) + " m");
            double stopped = trueX();
            loop();
            loop();
            assertEquals(stopped, trueX(), 1e-9, "stands still");
            assertTrue(drive.isPositionLost());
        }
    }

    @Test
    void whenTheReadingThreadStopsTheCommandStopsAndTheAlertComesOn() {
        DriveToPose command = underWay(8.0);
        assertFalse(heldAlert());
        for (FakeModuleIO module : modules) {
            module.sampled = false;
        }
        loop();
        assertFalse(heldAlert(), "one loop without samples is normal");
        int loops = loopsUntilItEnds(command);
        assertTrue(loops * DT >= 0.2 && loops * DT <= 0.3, loops + " loops");
        assertFalse(command.atGoal());
        assertTrue(heldAlert());
    }

    /** One or two silent wheels, and a stall of three loops (60 ms), are not a lost position. */
    @Test
    void lostWheelsThatTheOthersCoverAndAShortStallChangeNothing() {
        DriveToPose command = underWay(4.0);
        for (FakeModuleIO module : modules) {
            module.sampled = false;
        }
        for (int i = 0; i < 3; i++) {
            loop();
            command.execute();
            assertFalse(command.isFinished());
        }
        answerAll();
        modules[0].answers = false;
        modules[3].answers = false;
        loop();
        loopsUntilItEnds(command);
        assertTrue(command.atGoal());
        assertEquals(drive.getPose().getX(), 4.0, 0.02);
        assertFalse(drive.isPositionLost());
    }

    /** On the target at speed, one missing sample made the speed zero and the command "arrived". */
    @Test
    void oneMissingSampleOnTheTargetAtSpeedIsNotArrived() {
        underWay(8.0);
        DriveToPose onTarget =
                new DriveToPose(drive, drive::getPose, DriveToPose.Config.defaults(), true);
        for (int i = 0; i < 3; i++) {
            modules[i].answers = false;
        }
        loop();
        assertTrue(modules[0].speedRadPerSec * WHEEL_RADIUS > 1.8);
        assertFalse(onTarget.atGoal());
        assertFalse(onTarget.isFinished());
    }

    @Test
    void aDriveThatNeverHeardItsWheelsHasNoPosition() {
        for (FakeModuleIO module : modules) {
            module.answers = false;
        }
        SwerveDrive silent =
                new SwerveDrive(config(), new GyroIO() {}, modules[0], modules[1], modules[2], modules[3]);
        assertTrue(silent.isPositionLost());
        silent.periodic();
        assertTrue(silent.isPositionLost());
    }

    /** Under way at speed, nothing heard for half a second while the wheels go on turning, then all back. */
    private void loseTheWheelsAndGetThemBack() {
        underWay(8.0);
        for (FakeModuleIO module : modules) {
            module.answers = false;
        }
        for (int i = 0; i < 25; i++) {
            loop();
        }
        drive.stop();
        answerAll();
        for (int i = 0; i < 5; i++) {
            loop();
        }
        assertTrue(trueX() - drive.getPose().getX() > 1.0, "drove on unseen");
    }

    private void camera(double x, double headingDegrees, double capturedSecs) {
        drive.addVisionMeasurement(
                new Pose2d(x, 0.0, Rotation2d.fromDegrees(headingDegrees)),
                capturedSecs,
                VecBuilder.fill(0.01, 0.01, 1e9));
    }

    /** The wheels are heard again, but not how far the robot went meanwhile. */
    @Test
    void aNewCommandDoesNotDriveByAPositionThatMissedMotion() {
        loseTheWheelsAndGetThemBack();
        double from = trueX();
        for (double offset : new double[] {0.0, 2.0}) { // "already there", and a drive
            double toX = drive.getPose().getX() + offset;
            DriveToPose next =
                    new DriveToPose(
                            drive,
                            () -> new Pose2d(toX, 0.0, Rotation2d.ZERO),
                            DriveToPose.Config.defaults(),
                            true);
            next.initialize();
            assertEquals(1, loopsUntilItEnds(next));
            assertFalse(next.atGoal());
        }
        loop();
        assertEquals(from, trueX(), 1e-9, "did not move");
        assertTrue(missedMotionAlert());
        assertFalse(heldAlert(), "the wheels answer again");
    }

    @Test
    void settingThePoseMakesThePositionGoodAgain() {
        loseTheWheelsAndGetThemBack();
        assertTrue(drive.isPositionLost());
        drive.setPose(new Pose2d(trueX(), 0.0, Rotation2d.ZERO));
        assertFalse(drive.isPositionLost());
        loop();
        assertFalse(missedMotionAlert());

        // Not while the wheels are still silent.
        for (FakeModuleIO module : modules) {
            module.answers = false;
        }
        for (int i = 0; i < 20; i++) {
            loop();
        }
        drive.setPose(Pose2d.ZERO);
        assertTrue(drive.isPositionLost());
    }

    /** Turning the heading, as vision does by itself, says nothing about where the robot is. */
    @Test
    void turningTheHeadingDoesNotMakeThePositionGood() {
        loseTheWheelsAndGetThemBack();
        drive.turnHeading(Rotation2d.fromDegrees(5.0));
        loop();
        assertTrue(drive.isPositionLost());
    }

    @Test
    void aCameraThatAgreesMakesThePositionGoodAgain() {
        loseTheWheelsAndGetThemBack();
        double now = Timer.getTimestamp();
        camera(drive.getPose().getX(), 0.0, now - 0.3);
        assertTrue(drive.isPositionLost(), "a picture from before the wheels were heard again");
        camera(drive.getPose().getX(), 30.0, now);
        assertTrue(drive.isPositionLost(), "the heading is off");
        camera(Double.NaN, 0.0, Double.NaN);
        assertTrue(drive.isPositionLost(), "not a number");
        drive.addVisionMeasurement(
                new Pose2d(trueX(), 0.0, Rotation2d.ZERO), now, VecBuilder.fill(50.0, 50.0, 1e9));
        assertTrue(trueX() - drive.getPose().getX() > 0.5);
        assertTrue(drive.isPositionLost(), "one weak picture leaves the position far off");
        int pictures = 0;
        while (drive.isPositionLost() && pictures < 50) {
            loop();
            camera(trueX(), 0.0, Timer.getTimestamp());
            pictures++;
        }
        assertFalse(drive.isPositionLost());
        assertEquals(trueX(), drive.getPose().getX(), 0.5);
    }

    /**
     * The main loop hung for half a second, the reader did not. Its queues hold 20 samples and drop
     * the newest when full, so the first loop afterwards gets only old ones. The next loop knows how
     * far the robot went, so this is no lost position.
     */
    @Test
    void aLongLoopStallIsNotMissedMotion() {
        DriveToPose command = underWay(8.0);
        SimHooks.stepTiming(0.5);
        for (FakeModuleIO module : modules) {
            module.positionRad += module.speedRadPerSec * 0.5;
            module.sampleAgeSecs = 0.42;
        }
        loop();
        for (FakeModuleIO module : modules) {
            module.sampleAgeSecs = 0.0;
        }
        command.execute();
        assertFalse(command.isFinished());
        loop();
        command.execute();
        assertFalse(command.isFinished());
        assertFalse(drive.isPositionLost());
        assertEquals(trueX(), drive.getPose().getX(), 0.05);
    }

    private static boolean missedMotionAlert() {
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.text.startsWith("The robot may have moved unseen"));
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
