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
import java.util.stream.IntStream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.auto.DriveToPose;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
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
        /** How long before now each sample of the next loop was taken, or null for one taken now. */
        double[] agesSecs = null;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.driveVelocityRadPerSec = speedRadPerSec;
            inputs.turnPosition = angle;
            double[] ages = agesSecs != null ? agesSecs : new double[sampled ? 1 : 0];
            agesSecs = null;
            int count = ages.length;
            inputs.odometryTimestamps = new double[count];
            inputs.odometryDrivePositionsRad = new double[count];
            inputs.odometryTurnPositions = new Rotation2d[count];
            inputs.odometryValid = new boolean[count];
            for (int i = 0; i < count; i++) {
                inputs.odometryTimestamps[i] = Timer.getTimestamp() - ages[i];
                inputs.odometryDrivePositionsRad[i] = positionRad - speedRadPerSec * ages[i];
            }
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

    /** A gyro that knows how the robot is turned, whether or not anybody hears from it. */
    private static final class FakeGyroIO implements GyroIO {
        Rotation2d yaw = Rotation2d.ZERO;
        boolean answers = true;
        boolean rebooted = false;

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = answers;
            inputs.resetOccurred = rebooted;
            rebooted = false;
            inputs.odometryYawPositions = answers ? new Rotation2d[] {yaw} : new Rotation2d[0];
            inputs.odometryYawTimestamps = answers ? new double[] {Timer.getTimestamp()} : new double[0];
        }
    }

    private final FakeGyroIO gyro = new FakeGyroIO();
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
        drive = new SwerveDrive(config(), gyro, modules[0], modules[1], modules[2], modules[3]);
        loop();
        loop();
    }

    @AfterEach
    void putRight() {
        answerAll();
        loop();
        loop();
        drive.setPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO));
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
        return alertStartsWith("Too few swerve modules");
    }

    private static boolean lostAlert() {
        return alertStartsWith("The robot lost track");
    }

    private static boolean alertStartsWith(String text) {
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.text.startsWith(text));
    }

    /** Four wheels go silent at speed until the command stops the robot, then answer again. */
    private void loseThePositionAndHearTheWheelsAgain() {
        DriveToPose command = underWay(8.0);
        for (FakeModuleIO module : modules) {
            module.answers = false;
        }
        loop();
        loopsUntilItEnds(command);
        loop();
        answerAll();
        for (int i = 0; i < 20; i++) {
            loop();
        }
        assertTrue(drive.isVelocityMeasured(), "the wheels answer again");
        assertTrue(trueX() - drive.getPose().getX() > 0.4, "the missing distance stays missing");
    }

    /** A camera frame of where the robot stands, taken now, {@code off} meters wrong. */
    private void cameraSees(double off) {
        cameraSees(off, 0.0, Timer.getTimestamp());
    }

    private void cameraSees(double off, double headingDegrees, double timestamp) {
        drive.addVisionMeasurement(
                new Pose2d(trueX() + off, 0.0, Rotation2d.fromDegrees(headingDegrees)),
                timestamp,
                VecBuilder.fill(0.1, 0.1, Double.POSITIVE_INFINITY));
    }

    /** As {@link #cameraSees(double)}, by a camera that measures the heading: only the wheels can be at fault. */
    private void cameraSeesTheHeadingToo(double off, double timestamp) {
        drive.addVisionMeasurement(
                new Pose2d(trueX() + off, 0.0, Rotation2d.ZERO), timestamp, VecBuilder.fill(0.1, 0.1, 0.1));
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

    /** Before, two good samples were enough, and the next command drove by a position 0.5 m off. */
    @Test
    void theNextCommandDoesNotDriveByThePositionFromBeforeTheLoss() {
        loseThePositionAndHearTheWheelsAgain();
        double stopped = trueX();
        assertTrue(drive.isPositionLost());
        assertTrue(lostAlert());
        assertFalse(heldAlert(), "that one is about the wheels, and they answer");
        DriveToPose there =
                new DriveToPose(drive, drive::getPose, DriveToPose.Config.defaults(), true);
        assertFalse(there.atGoal(), "at the wrong place");
        DriveToPose next =
                new DriveToPose(
                        drive,
                        () -> new Pose2d(8.0, 0.0, Rotation2d.ZERO),
                        DriveToPose.Config.defaults(),
                        false);
        next.initialize();
        next.execute();
        assertTrue(next.isFinished());
        next.end(false);
        loop();
        assertEquals(stopped, trueX(), 1e-9, "did not drive");
    }

    @Test
    void aCameraThatAgreesEndsTheLossAndTheNextCommandArrives() {
        loseThePositionAndHearTheWheelsAgain();
        cameraSees(0.0);
        assertTrue(drive.isPositionLost(), "one frame moves the estimate only part of the way");
        for (int i = 0; i < 100 && drive.isPositionLost(); i++) {
            loop();
            cameraSees(0.0);
        }
        assertFalse(drive.isPositionLost());
        assertEquals(trueX(), drive.getPose().getX(), 0.2);
        loop();
        assertFalse(lostAlert());
        DriveToPose next =
                new DriveToPose(
                        drive,
                        () -> new Pose2d(6.0, 0.0, Rotation2d.ZERO),
                        DriveToPose.Config.defaults(),
                        true);
        next.initialize();
        loopsUntilItEnds(next);
        assertTrue(next.atGoal());
        assertEquals(6.0, trueX(), 0.25, "the robot itself is there");
    }

    @Test
    void aCameraFrameFromBeforeTheWheelsCameBackOrWithAnotherHeadingEndsNothing() {
        loseThePositionAndHearTheWheelsAgain();
        double estimate = drive.getPose().getX();
        cameraSees(estimate - trueX(), 0.0, Timer.getTimestamp() - 21 * DT);
        assertTrue(drive.isPositionLost(), "the robot may have moved after that frame");
        cameraSees(estimate - trueX(), 15.0, Timer.getTimestamp());
        assertTrue(drive.isPositionLost(), "the heading is 15 degrees off");
        cameraSees(estimate - trueX(), 5.0, Timer.getTimestamp());
        assertFalse(drive.isPositionLost());
    }

    /**
     * A frame taken before a heading reset is ignored, so it corrects nothing. It looks as if it
     * agrees: the estimate has no history from before the reset, only where the robot is now.
     */
    @Test
    void aCameraFrameFromBeforeAHeadingResetEndsNothing() {
        DriverStationSim.setDsAttached(true); // so that setPose below is the driver's
        DriverStationSim.notifyNewData();
        try {
            for (boolean byDriver : new boolean[] {true, false}) {
                answerAll();
                drive.setPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO));
                drive.setPose(Pose2d.ZERO);
                loop();
                loop();
                loseThePositionAndHearTheWheelsAgain();
                double taken = Timer.getTimestamp();
                loop();
                if (byDriver) {
                    drive.setPose(new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO));
                } else {
                    drive.turnHeading(Rotation2d.ZERO); // as vision does by itself
                }
                double off = drive.getPose().getX() - trueX();
                cameraSees(off, 0.0, taken);
                assertTrue(drive.isPositionLost(), "in the loop of the reset");
                loop();
                cameraSees(off, 0.0, taken);
                assertTrue(drive.isPositionLost(), "a loop later");
                loop();
                assertTrue(lostAlert());
                cameraSees(off);
                assertFalse(drive.isPositionLost(), "a frame from after the reset is used");
            }
        } finally {
            DriverStationSim.setDsAttached(false);
            DriverStationSim.notifyNewData();
        }
    }

    @Test
    void aSetPositionEndsTheLossButTheDriversHeadingButtonDoesNot() {
        loseThePositionAndHearTheWheelsAgain();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
        drive.setPose(new Pose2d(drive.getPose().getTranslation(), Rotation2d.fromDegrees(30.0)));
        assertTrue(drive.isPositionLost());
        drive.setPose(new Pose2d(3.0, 1.0, Rotation2d.ZERO));
        assertFalse(drive.isPositionLost());

        // Set while the wheels are silent, it is lost again at the next loop: the robot may move.
        for (FakeModuleIO module : modules) {
            module.answers = false;
        }
        for (int i = 0; i < 15; i++) {
            loop();
        }
        drive.setPose(new Pose2d(5.0, 1.0, Rotation2d.ZERO));
        assertTrue(drive.isPositionLost());
        answerAll();
        loop();
        loop();
        assertTrue(drive.isPositionLost(), "no loop saw the wheels answer before the position was set");
    }

    private void silence() {
        for (FakeModuleIO module : modules) {
            module.answers = false;
        }
    }

    /** Heard again on the loop in which the time ran out: no loop ever saw the wheels silent too long. */
    @Test
    void aSilenceThatRunsOutBetweenTwoLoopsIsRemembered() {
        for (boolean stalled : new boolean[] {false, true}) {
            for (int missed = 9; missed <= 13; missed++) {
                answerAll();
                loop();
                loop();
                // Another place each time: the same one would only be a heading, which ends no loss.
                drive.setPose(new Pose2d(missed, stalled ? 2.0 : 1.0, Rotation2d.ZERO));
                loop();
                for (FakeModuleIO module : modules) {
                    module.answers = stalled;
                    module.sampled = !stalled;
                }
                for (int i = 0; i < missed; i++) {
                    loop();
                }
                answerAll();
                loop();
                loop(); // after wheels that did not answer, the first reading is only a baseline
                double silent = (missed + (stalled ? 1 : 2)) * DT;
                String what = (stalled ? "no samples" : "no answers") + " for " + silent + " s";
                if (Math.abs(silent - 0.25) > 0.005) {
                    assertEquals(silent > 0.25, drive.isPositionLost(), what);
                }
                for (int i = 0; i < 5; i++) {
                    loop();
                }
                assertEquals(silent > 0.25, drive.isPositionLost(), what + ", later");
            }
        }
    }

    /** The robot code hung, but the reading thread went on: the distance is all there. */
    @Test
    void aLoopThatComesLateIsNotALoss() {
        for (FakeModuleIO module : modules) {
            module.speedRadPerSec = 1.0 / WHEEL_RADIUS;
        }
        loop();
        double before = trueX() - drive.getPose().getX();
        SimHooks.stepTiming(0.4 - DT);
        for (FakeModuleIO module : modules) {
            module.positionRad += module.speedRadPerSec * (0.4 - DT);
        }
        loop();
        assertFalse(drive.isPositionLost());
        assertEquals(before, trueX() - drive.getPose().getX(), 1e-6);
    }

    /**
     * One loop that comes {@code secs} after the last one, with a sample for every 10 ms in between,
     * except from {@code silentFrom} to {@code silentTo} seconds after the last loop.
     */
    private void lateLoop(double secs, double silentFrom, double silentTo) {
        SimHooks.stepTiming(secs);
        double[] ages =
                IntStream.rangeClosed(1, (int) Math.round(secs * 100.0))
                        .mapToDouble(i -> i / 100.0)
                        .filter(at -> at < silentFrom + 1e-6 || at > silentTo - 1e-6)
                        .map(at -> secs - at)
                        .toArray();
        for (FakeModuleIO module : modules) {
            module.positionRad += module.speedRadPerSec * secs;
            module.agesSecs = ages;
        }
        drive.periodic();
    }

    /** The reading thread stopped just after a sample, and the robot code hung meanwhile. */
    @Test
    void aSampleThatWaitedInTheQueueIsAsOldAsItIs() {
        DriveToPose command = underWay(8.0);
        lateLoop(0.3, 0.02, 9.0);
        command.execute();
        assertTrue(command.isFinished(), "nothing was heard for 0.28 s");
        assertFalse(command.atGoal());
        assertTrue(drive.isPositionLost());
    }

    @Test
    void anEmptyLoopBeforeALateOneWithEverySampleIsNotALoss() {
        for (FakeModuleIO module : modules) {
            module.speedRadPerSec = 1.0 / WHEEL_RADIUS;
        }
        loop();
        double before = trueX() - drive.getPose().getX();
        SimHooks.stepTiming(DT);
        for (FakeModuleIO module : modules) {
            module.positionRad += module.speedRadPerSec * DT;
            module.agesSecs = new double[0];
        }
        drive.periodic();
        lateLoop(0.4, 9.0, 9.0);
        assertFalse(drive.isPositionLost());
        assertEquals(before, trueX() - drive.getPose().getX(), 1e-6);
    }

    /** The samples from both sides of the silence come in the same late loop. */
    @Test
    void aSilenceInsideALateLoopIsALoss() {
        lateLoop(0.4, 0.05, 0.25);
        assertFalse(drive.isPositionLost(), "0.2 s");
        lateLoop(0.4, 0.05, 0.35);
        assertTrue(drive.isPositionLost(), "0.3 s");
    }

    /** Lost, heard again, and then silent once more for less than the limit. */
    @Test
    void whileTheWheelsAreSilentAgainNothingEndsTheLoss() {
        for (boolean sampled : new boolean[] {true, false}) {
            answerAll();
            loop();
            loop();
            drive.setPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO));
            drive.setPose(Pose2d.ZERO);
            assertFalse(drive.isPositionLost());
            loseThePositionAndHearTheWheelsAgain();
            double off = drive.getPose().getX() - trueX();
            double heard = Timer.getTimestamp();
            for (FakeModuleIO module : modules) {
                module.answers = false;
                module.sampled = sampled;
            }
            for (int i = 0; i < 5; i++) {
                loop();
            }
            drive.setPose(new Pose2d(5.0, 1.0, Rotation2d.ZERO));
            assertTrue(drive.isPositionLost(), "set 100 ms into the silence");
            drive.setPose(new Pose2d(trueX() + off, 0.0, Rotation2d.ZERO));
            loop();
            cameraSeesTheHeadingToo(off, Timer.getTimestamp());
            assertTrue(drive.isPositionLost(), "seen while the wheels are silent");
            answerAll();
            loop();
            loop();
            cameraSeesTheHeadingToo(off, heard);
            assertTrue(drive.isPositionLost(), "seen before that silence");
            loop();
            cameraSeesTheHeadingToo(off, Timer.getTimestamp());
            assertFalse(drive.isPositionLost(), "seen after it");
        }
    }

    /** With the gyro gone, a heading that was set is only known while the wheels measure every turn. */
    @Test
    void aHeadingSetInALossIsUnknownAgainAfterATurnNobodySaw() {
        for (boolean gyroReturns : new boolean[] {false, true}) {
            loseTheGyroToo(40.0, true);
            gyro.answers = false;
            for (int i = 0; i < 5; i++) {
                loop();
            }
            drive.turnHeading(Rotation2d.fromDegrees(40.0));
            silence();
            for (int i = 0; i < 5; i++) {
                loop();
            }
            gyro.yaw = gyro.yaw.plus(Rotation2d.fromDegrees(30.0));
            gyro.answers = gyroReturns;
            answerAll();
            for (int i = 0; i < 60; i++) {
                loop();
                cameraBelievesTheHeading(Double.POSITIVE_INFINITY);
                assertTrue(drive.isPositionLost(), "loop " + i + ", gyro back: " + gyroReturns);
            }
            drive.turnHeading(Rotation2d.fromDegrees(30.0));
            loop();
            loop();
            cameraBelievesTheHeading(Double.POSITIVE_INFINITY);
            assertFalse(drive.isPositionLost(), "set again");
            loop();
        }
    }

    /** The gyro was heard all along, so it knows how far the robot turned while the wheels were silent. */
    @Test
    void aHeadingSetInALossStaysKnownWhileTheGyroMeasures() {
        loseTheGyroToo(40.0, true);
        for (int i = 0; i < 40; i++) {
            loop();
        }
        drive.turnHeading(Rotation2d.fromDegrees(40.0));
        loop();
        silence();
        for (int i = 0; i < 5; i++) {
            loop();
        }
        gyro.yaw = gyro.yaw.plus(Rotation2d.fromDegrees(5.0));
        answerAll();
        for (int i = 0; i < 4; i++) {
            loop();
        }
        cameraBelievesTheHeading(Double.POSITIVE_INFINITY);
        assertFalse(drive.isPositionLost());
        assertEquals(45.0, drive.getPose().getRotation().getDegrees(), 0.5);
    }

    /** The robot can roll on after the position was set and before the wheels are heard again. */
    @Test
    void aPositionSetWhileTheWheelsAreSilentDoesNotEndTheLoss() {
        silence();
        for (int i = 0; i < 15; i++) {
            loop();
        }
        assertTrue(drive.isPositionLost());
        for (FakeModuleIO module : modules) {
            module.answers = true; // from now on, but no loop has heard them yet
            module.speedRadPerSec = 60.0;
        }
        drive.setPose(new Pose2d(5.0, 1.0, Rotation2d.ZERO));
        assertTrue(drive.isPositionLost());
        for (int i = 0; i < 5; i++) {
            loop();
            assertTrue(drive.isPositionLost(), "loop " + i);
        }
        drive.setPose(new Pose2d(5.0, 1.0, Rotation2d.ZERO));
        assertFalse(drive.isPositionLost(), "set again with the wheels heard");
        loop();
        assertFalse(drive.isPositionLost());
    }

    /** Loses the position; the gyro is gone for the same time, and the robot turns meanwhile. */
    private void loseTheGyroToo(double turnDegrees, boolean reboots) {
        silence();
        gyro.answers = false;
        for (int i = 0; i < 20; i++) {
            loop();
        }
        gyro.yaw = reboots ? Rotation2d.ZERO : gyro.yaw.plus(Rotation2d.fromDegrees(turnDegrees));
        answerAll();
        gyro.answers = true;
        gyro.rebooted = reboots;
    }

    /** A frame that takes its heading from the robot, as one with a single tag can. */
    private void cameraBelievesTheHeading(double headingDeviation) {
        drive.addVisionMeasurement(
                drive.getPose(),
                Timer.getTimestamp(),
                VecBuilder.fill(0.1, 0.1, headingDeviation));
    }

    /** A gyro that only dropped out still knows the turn, but is lined up with the wheels at first. */
    @Test
    void afterAGyroDropoutACameraWaitsUntilTheGyrosOwnHeadingIsBack() {
        loseTheGyroToo(40.0, false);
        int loops = 0;
        while (drive.isPositionLost() && loops < 100) {
            loop();
            loops++;
            cameraBelievesTheHeading(Double.POSITIVE_INFINITY);
            if (!drive.isPositionLost()) {
                assertEquals(40.0, drive.getPose().getRotation().getDegrees(), 0.5);
            }
        }
        assertTrue(loops > 20 && loops < 40, loops + " loops");
    }

    /** After a reboot the gyro does not know the turn, so nobody does until the heading is set. */
    @Test
    void afterAGyroRebootAFrameWithoutItsOwnHeadingEndsNothing() {
        for (int how = 0; how < 3; how++) {
            loseTheGyroToo(40.0, true);
            for (int i = 0; i < 60; i++) {
                loop();
                cameraBelievesTheHeading(Double.POSITIVE_INFINITY);
                assertTrue(drive.isPositionLost(), "loop " + i);
            }
            if (how == 0) {
                cameraBelievesTheHeading(0.1); // it measured the heading
                assertFalse(drive.isPositionLost());
            } else {
                if (how == 1) {
                    drive.turnHeading(Rotation2d.fromDegrees(40.0)); // as vision does by itself
                } else {
                    DriverStationSim.setDsAttached(true);
                    DriverStationSim.notifyNewData();
                    drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.fromDegrees(40.0)));
                }
                assertTrue(drive.isPositionLost(), "that was only the heading");
                loop();
                loop();
                cameraBelievesTheHeading(Double.POSITIVE_INFINITY);
                assertFalse(drive.isPositionLost());
            }
            loop();
        }
        DriverStationSim.setDsAttached(false);
        DriverStationSim.notifyNewData();
    }

    /** A heading set while nothing is heard is old by the time the wheels come back. */
    @Test
    void aHeadingSetDuringTheLossIsNotEnough() {
        silence();
        gyro.answers = false;
        for (int i = 0; i < 20; i++) {
            loop();
        }
        drive.turnHeading(Rotation2d.fromDegrees(10.0));
        answerAll(); // the wheels, but not the gyro
        for (int i = 0; i < 40; i++) {
            loop();
            cameraBelievesTheHeading(Double.POSITIVE_INFINITY);
            assertTrue(drive.isPositionLost(), "loop " + i);
        }
    }

    /** An auto sets its start, often where the robot already believes it is. */
    @Test
    void anAutosStartingPoseEndsTheLossAlsoAtTheSamePlace() {
        loseThePositionAndHearTheWheelsAgain();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        try {
            drive.setPose(drive.getPose());
            assertFalse(drive.isPositionLost());
        } finally {
            DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
            DriverStationSim.notifyNewData();
        }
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

    /** The reading thread never started: not one sample since the robot code began. */
    @Test
    void whenTheReadingThreadNeverStartsTheAlertComesOn() {
        for (FakeModuleIO module : modules) {
            module.sampled = false;
        }
        SimHooks.stepTiming(1.0); // the rest of the robot code takes a while to start
        drive = new SwerveDrive(config(), new GyroIO() {}, modules[0], modules[1], modules[2], modules[3]);
        SimHooks.stepTiming(1.0);
        for (int i = 0; i <= 11; i++) {
            loop();
            assertFalse(heldAlert(), "the thread may still be starting, loop " + i);
        }
        loop();
        loop();
        loop();
        assertTrue(heldAlert());
        assertTrue(drive.isPositionLost());
        assertFalse(lostAlert(), "nothing was driven, so no distance is missing");

        answerAll(); // it started late after all
        loop();
        loop();
        assertFalse(heldAlert());
        assertFalse(drive.isPositionLost());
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
