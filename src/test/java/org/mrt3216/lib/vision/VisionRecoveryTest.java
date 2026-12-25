// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * The real {@link Vision} feeding the real pose estimator in {@link SwerveDrive}: dropouts, late
 * frames, frames out of order and solves facing the wrong way. Scripted wheels, gyro and cameras on
 * a paused clock, so nothing is random. See docs/plans/vision-recovery-test.md.
 */
class VisionRecoveryTest {
    private static final double TICK = 0.02;
    private static final double WHEEL_RADIUS = 0.05;
    private static final Pose2d START = new Pose2d(3.0, 4.0, Rotation2d.ZERO);
    private static final Rotation3d FACING_BACK = new Rotation3d(0.0, 0.0, Math.PI);
    private static final List<FieldTag> TAGS =
            List.of(
                    new FieldTag(1, new Pose3d(7.0, 3.5, 0.5, FACING_BACK)),
                    new FieldTag(2, new Pose3d(7.0, 4.5, 0.5, FACING_BACK)));
    private static final Field FIELD =
            new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", TAGS);
    private static final Transform3d ROBOT_TO_CAMERA =
            new Transform3d(new Translation3d(0.3, 0.1, 0.4), Rotation3d.ZERO);

    private static final class WheelIO implements ModuleIO {
        double meters = 0.0;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.drivePositionRad = meters / WHEEL_RADIUS;
            inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryDrivePositionsRad = new double[] {meters / WHEEL_RADIUS};
            inputs.odometryTurnPositions = new Rotation2d[] {Rotation2d.ZERO};
        }
    }

    private static final class FixedGyroIO implements GyroIO {
        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = true;
            inputs.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryYawPositions = new Rotation2d[] {Rotation2d.ZERO};
        }
    }

    /** Two tags seen from where the robot really was {@code ageSecs} ago, once per tick. */
    private final class CameraIO implements VisionIO {
        final VisionFaultInjector faults = new VisionFaultInjector();
        double ageSecs = 0.04;
        /** Turns the solve in place by this much, as a wrong solution of the tags does. */
        Rotation3d wrongTurn = Rotation3d.ZERO;
        /** Puts the solve this far above the floor. */
        double wrongHeight = 0.0;
        /** No frames at all. */
        boolean dark = false;
        /** Off: only the first tag, solved by itself. */
        boolean multiTag = true;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            double captured = Timer.getTimestamp() - ageSecs;
            Optional<Pose2d> truth = truthAt(captured);
            if (dark || truth.isEmpty()) {
                return;
            }
            Pose3d camera = new Pose3d(truth.get()).transformBy(ROBOT_TO_CAMERA);
            Pose3d middle = new Pose3d(7.0, 4.0, 0.5, Rotation3d.ZERO);
            Pose3d solved =
                    wrongTurn.equals(Rotation3d.ZERO)
                            ? camera
                            // The whole view swung around the tags: right distance, wrong side.
                            : new Pose3d(
                                    middle.getTranslation()
                                            .plus(
                                                    camera
                                                            .getTranslation()
                                                            .minus(middle.getTranslation())
                                                            .rotateBy(wrongTurn)),
                                    camera.getRotation().rotateBy(wrongTurn));
            Translation3d raised = solved.getTranslation().plus(new Translation3d(0.0, 0.0, wrongHeight));
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                captured,
                                multiTag,
                                new Transform3d(raised, solved.getRotation()),
                                0.3)
                    };
            inputs.tags =
                    TAGS.stream()
                            .limit(multiTag ? TAGS.size() : 1)
                            .map(
                                    tag -> {
                                        var seen =
                                                new Transform3d(multiTag ? camera : solved, tag.getPose());
                                        return new TagObservation(
                                                0, tag.getID(), seen, seen, 0.1, multiTag);
                                    })
                            .toArray(TagObservation[]::new);
            faults.apply(inputs);
        }
    }

    /** Forwards to the real drive and notes what was fused. */
    private final class Watcher implements VisionConsumer, VisionConsumer.HeadingControl {
        @Override
        public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
            fused.add(timestamp);
            drive.addVisionMeasurement(pose, timestamp, stdDevs);
        }

        @Override
        public Rotation2d getRotation() {
            return drive.getRotation();
        }

        @Override
        public Optional<HeadingControl> headingControl() {
            return Optional.of(this);
        }

        @Override
        public boolean turnHeading(Rotation2d by) {
            headingTurns++;
            return drive.turnHeading(by);
        }

        @Override
        public void confirmHeading() {
            drive.confirmHeading();
        }

        @Override
        public HeadingSource headingSource() {
            return drive.headingSource();
        }

        @Override
        public boolean mayTurnHeading() {
            return mayTurn && drive.mayTurnHeading();
        }

        @Override
        public int headingSetCount() {
            return drive.headingSetCount();
        }

        @Override
        public int headingSetByDriverCount() {
            return drive.headingSetByDriverCount();
        }

        @Override
        public Optional<Rotation2d> headingAt(double timestampSeconds) {
            return drive.headingAt(timestampSeconds);
        }

        @Override
        public double yawRateRadPerSec() {
            return drive.yawRateRadPerSec();
        }

        @Override
        public double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
            return drive.maxAbsYawRateBetween(startSeconds, endSeconds);
        }
    }

    private record Truth(double timestamp, Pose2d pose) {}

    private final WheelIO[] wheels = {new WheelIO(), new WheelIO(), new WheelIO(), new WheelIO()};
    private final List<Double> fused = new ArrayList<>();
    private final List<Truth> truths = new ArrayList<>();
    private final List<CameraIO> cameras = new ArrayList<>();
    private SwerveDrive drive;
    private Vision vision;
    private int headingTurns = 0;
    private boolean gateBlocked = false;
    private boolean mayTurn = true;
    private VisionConsumer consumer = new Watcher();

    @BeforeEach
    void start() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        SimHooks.stepTiming(1.0);
        drive =
                new SwerveDrive(config(), new FixedGyroIO(), wheels[0], wheels[1], wheels[2], wheels[3]);
    }

    @AfterEach
    void stop() {
        SimHooks.resumeTiming();
        driverStation(false, false, false);
        CommandScheduler.getInstance().unregisterSubsystem(drive);
        CommandScheduler.getInstance().unregisterSubsystem(vision);
    }

    /** Cameras by name (names are alerts too, so each test uses its own), then a settled start. */
    private void withCameras(String... names) {
        addCameras(names);
        ticks(25, 0.0);
        assertFalse(fused.isEmpty(), "no camera frame reached the drive");
        assertTrue(error() < 0.01, "off by " + error() + " m before any fault");
    }

    private void addCameras(String... names) {
        for (int i = 0; i < names.length; i++) {
            cameras.add(new CameraIO());
        }
        vision =
                new Vision(
                        consumer,
                        FIELD,
                        Set.of(),
                        VisionParams.defaults(),
                        Arrays.stream(names).map(name -> new CameraConfig(name, ROBOT_TO_CAMERA)).toList(),
                        cameras.toArray(new VisionIO[0]));
        drive.periodic();
        drive.setSimTruePose(START);
        drive.setPose(START);
    }

    private Optional<Pose2d> truthAt(double timestamp) {
        Truth found = null;
        for (Truth truth : truths) {
            if (truth.timestamp() <= timestamp + 1e-6) {
                found = truth;
            }
        }
        return Optional.ofNullable(found).map(Truth::pose);
    }

    private void ticks(int count, double metersPerTick) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(TICK);
            for (WheelIO wheel : wheels) {
                wheel.meters += metersPerTick;
            }
            drive.periodic();
            truths.add(new Truth(Timer.getTimestamp(), drive.getSimTruePose()));
            vision.periodic();
        }
    }

    private double error() {
        return drive.getPose().getTranslation().getDistance(drive.getSimTruePose().getTranslation());
    }

    /** 1.2 m of wheel travel of which a quarter is slip, with no camera frames. */
    private void slipBlind() {
        cameras.forEach(camera -> camera.faults.setDropRate(1.0));
        ticks(15, 0.0); // frames already in flight
        fused.clear();
        drive.setSimSlipFraction(0.25);
        ticks(30, 0.04);
        drive.setSimSlipFraction(0.0);
        assertEquals(0, fused.size(), "frames fused during the dropout");
        assertEquals(0.30, error(), 0.02);
    }

    @Test
    void aStaleFrameIsRefusedAndFreshOnesRecoverTheSlip() {
        withCameras("recovery");
        slipBlind();
        CameraIO camera = cameras.get(0);
        ticks(40, 0.0);
        double before = error();

        camera.faults.clear();
        camera.ageSecs = 0.45;
        ticks(1, 0.0);
        assertTrue(drive.getPoseAt(Timer.getTimestamp() - 0.45).isPresent());
        assertEquals(0, fused.size(), "a frame 0.45 s old was fused");
        assertEquals(before, error(), 1e-6);

        camera.ageSecs = 0.04;
        Pose2d truth = drive.getSimTruePose();
        ticks(25, 0.0);
        assertFalse(fused.isEmpty(), "no fresh frame reached the drive");
        assertTrue(error() < before / 2.0, "error went from " + before + " to only " + error());
        assertEquals(truth, drive.getSimTruePose());
        assertEquals(0.0, drive.getRotation().getRadians(), 1e-9);
    }

    /**
     * A slow camera's frame from before the slip arrives after a fast camera already corrected it.
     * It is true, and old: it must not take the fast camera's corrections away.
     */
    @Test
    void anOlderFrameFromASlowerCameraKeepsTheNewerCorrections() {
        withCameras("order-fast", "order-slow");
        slipBlind();
        cameras.get(0).faults.clear();
        ticks(10, 0.0);
        double corrected = error();
        assertTrue(corrected < 0.1, "the fast camera only got the error to " + corrected);

        cameras.get(0).faults.setDropRate(1.0);
        cameras.get(1).faults.clear();
        cameras.get(1).ageSecs = 0.28; // before every one of the fast camera's frames
        double oldestFast = fused.stream().mapToDouble(Double::doubleValue).min().orElseThrow();
        fused.clear();
        ticks(1, 0.0);
        assertEquals(1, fused.size(), "the older frame must reach the drive");
        assertTrue(fused.get(0) < oldestFast, "it must be older than the fast camera's frames");
        assertTrue(
                error() <= corrected + 0.01,
                "an older frame took the error from " + corrected + " back to " + error());
    }

    /** One frame solved 90 degrees around the tags, the way an ambiguous set of tags can be. */
    @Test
    void aMultiTagSolveFacingTheWrongWayIsNotFused() {
        withCameras("wrong-way");
        fused.clear();
        cameras.get(0).wrongTurn = new Rotation3d(0.0, 0.0, Math.PI / 2);
        ticks(1, 0.0);
        assertEquals(0, fused.size(), "fused a pose turned 90 degrees");
        assertTrue(error() < 0.01, "moved the pose by " + error() + " m");

        cameras.get(0).wrongTurn = Rotation3d.ZERO;
        ticks(1, 0.0);
        assertEquals(1, fused.size(), "the next good frame must be fused");
    }

    /** A robot heading that goes wrong is reported at once, and positions count again by themselves. */
    /**
     * The cameras agree with the heading, then see nothing, and the driver resets the heading wrongly
     * meanwhile. Ten seconds after the last frame that agreed, positions count again.
     */
    @Test
    void trustInTheHeadingRunsFromTheLastFrameThatAgreed() {
        withCameras("dark-reset");
        double lastFrame = Timer.getTimestamp() - cameras.get(0).ageSecs;
        cameras.get(0).dark = true;
        ticks(5, 0.0);
        drive.setPose(new Pose2d(START.getTranslation(), Rotation2d.fromDegrees(90.0)));
        ticks(60, 0.0);
        cameras.get(0).dark = false;
        fused.clear();
        while (Timer.getTimestamp() + TICK < lastFrame + 9.99) {
            ticks(1, 0.0);
        }
        assertTrue(vision.isHeadingMismatched());
        assertEquals(0, fused.size(), "believed the cameras over the heading too soon");
        ticks(3, 0.0);
        assertFalse(fused.isEmpty(), "old frames kept the trust going");
    }

    @Test
    void aWrongRobotHeadingRaisesTheCheckAndPositionsCountAgainLater() {
        withCameras("wrong-heading");
        assertFalse(vision.isHeadingMismatched());
        fused.clear();
        cameras.get(0).wrongTurn = new Rotation3d(0.0, 0.0, Math.PI / 2);
        ticks(60, 0.0);
        assertTrue(vision.isHeadingMismatched());
        ticks((int) (7.0 / TICK), 0.0);
        assertEquals(0, fused.size(), "believed the cameras over the heading after 8 seconds");
        ticks((int) (3.0 / TICK), 0.0);
        assertFalse(fused.isEmpty(), "still refusing every position after 11 seconds");
    }

    /** A solve that is wrong in another way too says nothing about the robot's heading. */
    @Test
    void aSolveOffTheFloorIsNoEvidenceAboutTheHeading() {
        addCameras("off-the-floor");
        cameras.get(0).wrongTurn = new Rotation3d(0.0, 0.0, Math.PI / 2);
        cameras.get(0).wrongHeight = 3.0;
        ticks(60, 0.0);
        assertEquals(0, fused.size());
        assertFalse(vision.isHeadingMismatched());

        // The same solve on the floor is evidence, so it was the height that kept it out.
        cameras.get(0).wrongHeight = 0.0;
        ticks(60, 0.0);
        assertTrue(vision.isHeadingMismatched());
    }

    /** One tag cannot check the heading: the robot's heading is what chooses between its solves. */
    @Test
    void goodSingleTagsDoNotConfirmTheHeading() {
        addCameras("single-tag-good");
        CameraIO camera = cameras.get(0);
        camera.multiTag = false;
        ticks(75, 0.02); // into single-tag range
        assertFalse(fused.isEmpty(), "good single tags are used");

        // Had those confirmed the heading, these positions would be refused.
        fused.clear();
        camera.multiTag = true;
        camera.wrongTurn = new Rotation3d(0.0, 0.0, Math.PI / 2);
        ticks(10, 0.0);
        assertFalse(fused.isEmpty(), "single tags counted as proof of the heading");
    }

    @Test
    void refusedSingleTagsDoNotCountAgainstTheHeading() {
        addCameras("single-tag-refused");
        CameraIO camera = cameras.get(0);
        camera.multiTag = false;
        ticks(75, 0.02);
        assertFalse(fused.isEmpty(), "single tags are in range");
        fused.clear();
        camera.wrongTurn = new Rotation3d(0.0, 0.0, Math.PI / 2);
        ticks(60, 0.0);
        assertEquals(0, fused.size());
        assertFalse(vision.isHeadingMismatched());
    }

    /** Booted facing the wrong way: nothing has confirmed the heading, so positions still count. */
    @Test
    void aHeadingThatWasNeverConfirmedDoesNotCostThePosition() {
        addCameras("never-confirmed");
        cameras.get(0).wrongTurn = new Rotation3d(0.0, 0.0, Math.PI / 2);
        ticks(10, 0.0);
        assertFalse(fused.isEmpty());
        assertTrue(vision.isHeadingMismatched());
    }

    /** A heading reset by eye is often some degrees off: the position must survive that. */
    @Test
    void aHeadingAFewDegreesOffKeepsTheCameras() {
        withCameras("few-degrees");
        fused.clear();
        cameras.get(0).wrongTurn = new Rotation3d(0.0, 0.0, Math.toRadians(15.0));
        ticks(5, 0.0);
        assertEquals(5, fused.size());
    }

    private static void driverStation(boolean field, boolean enabled, boolean autonomous) {
        DriverStationSim.setDsAttached(field);
        DriverStationSim.setFmsAttached(field);
        DriverStationSim.setRobotMode(autonomous ? RobotMode.AUTONOMOUS : RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    /** Any packet marks the station as attached, so this is without one. */
    private static void noStation() {
        driverStation(false, false, false);
        DriverStationSim.setDsAttached(false);
        DriverStationBackend.refreshData();
        assertFalse(RobotState.isDSAttached());
    }

    /** The code restarted with the robot turned from where it thinks it faces. */
    private void restarted(String camera, double turnedDeg) {
        addCameras(camera);
        facing(turnedDeg);
        truths.clear(); // no pictures from before the restart
    }

    /** Turns the simulated robot where it stands; the robot is not told. */
    private void facing(double degrees) {
        drive.setSimTruePose(new Pose2d(START.getTranslation(), Rotation2d.fromDegrees(degrees)));
    }

    @Test
    void aRestartDuringAMatchGetsItsHeadingBackFromTheCamerasOnce() {
        for (double turned : new double[] {90.0, -30.0}) {
            headingTurns = 0;
            cameras.clear();
            driverStation(true, true, false);
            restarted("restart" + turned, turned);
            vision.correctHeadingAfterRestart();
            Pose2d truth = drive.getSimTruePose();
            int headingsSet = drive.headingSetCount();
            ticks(20, 0.0);
            assertEquals(0.0, drive.getRotation().getDegrees(), 1e-9, "not after 0.4 s");
            Pose2d place = drive.getPose();
            ticks(15, 0.0);
            assertEquals(1, headingTurns);
            assertEquals(headingsSet, drive.headingSetCount(), "the driver did not set it");
            assertEquals(turned, drive.getRotation().getDegrees(), 1e-6);
            assertFalse(vision.isHeadingMismatched());
            assertEquals(truth, drive.getSimTruePose(), "the simulated robot itself does not turn");
            assertEquals(
                    0.0,
                    drive.getPose().getTranslation().getDistance(place.getTranslation()),
                    0.01,
                    "and it keeps its place");
            ticks(10, 0.0);
            assertFalse(vision.isHeadingMismatched());

            // Once: the next time it is off, only the alert says so.
            facing(turned + 20.0);
            ticks(100, 0.0);
            assertEquals(1, headingTurns);
            assertEquals(turned, drive.getRotation().getDegrees(), 1e-6);
            assertTrue(vision.isHeadingMismatched());
            CommandScheduler.getInstance().unregisterSubsystem(vision);
        }
    }

    @Test
    void theHeadingIsLeftAloneUnlessTheRobotAsksForIt() {
        noStation();
        restarted("restart-off", 90.0);
        driverStation(true, true, false);
        ticks(100, 0.0);
        assertEquals(0, headingTurns);
        assertTrue(vision.isHeadingMismatched());
    }

    @Test
    void aNormalStartLeavesTheHeadingToTheDriver() {
        driverStation(true, false, false);
        restarted("restart-normal", 90.0);
        vision.correctHeadingAfterRestart();
        ticks(20, 0.0);
        driverStation(true, true, false);
        ticks(100, 0.0);
        assertEquals(0, headingTurns);
    }

    /** Asked for in the middle of a match, the robot already enabled: that is no restart. */
    @Test
    void askingLateDoesNotLookLikeARestart() {
        driverStation(true, false, false);
        restarted("restart-asked-late", 90.0);
        ticks(5, 0.0);
        driverStation(true, true, false);
        ticks(5, 0.0);
        vision.correctHeadingAfterRestart();
        ticks(100, 0.0);
        assertEquals(0, headingTurns);
    }

    @Test
    void enabledAwayFromAFieldLeavesTheHeadingAlone() {
        driverStation(true, true, false);
        DriverStationSim.setFmsAttached(false);
        DriverStationSim.notifyNewData();
        restarted("restart-shop", 90.0);
        vision.correctHeadingAfterRestart();
        ticks(1, 0.0);
        driverStation(true, true, false); // on a field only later: not a restart either
        ticks(100, 0.0);
        assertEquals(0, headingTurns);
    }

    @Test
    void theDriverSettingTheHeadingAfterARestartEndsIt() {
        driverStation(true, true, false);
        restarted("restart-driver", 90.0);
        vision.correctHeadingAfterRestart();
        ticks(20, 0.0);
        drive.setPose(START);
        ticks(100, 0.0);
        assertEquals(0, headingTurns);
    }

    @Test
    void anAutoThatStartsOverAfterARestartIsStillCorrected() {
        driverStation(true, true, true);
        restarted("restart-auto", 40.0);
        vision.correctHeadingAfterRestart();
        ticks(20, 0.0);
        drive.setPose(new Pose2d(START.getTranslation(), Rotation2d.fromDegrees(25.0)));
        ticks(20, 0.0);
        assertEquals(0, headingTurns, "only 0.4 s since");
        ticks(15, 0.0);
        assertEquals(1, headingTurns);
        assertEquals(40.0, drive.getRotation().getDegrees(), 1e-6);
    }

    /** As a robot with a practice tag map is wired. While blocked the map is wrong, and so is this. */
    @Test
    void theTagMapGatePassesTheCorrectionOnUnlessItIsBlocked() {
        consumer = TagMap.gate(new Watcher(), () -> gateBlocked);
        gateBlocked = true;
        driverStation(true, true, false);
        restarted("restart-gate", 90.0);
        vision.correctHeadingAfterRestart();
        ticks(60, 0.0);
        assertEquals(0, headingTurns);
        assertEquals(0.0, drive.getRotation().getDegrees(), 1e-9);
        VisionConsumer.HeadingControl control = consumer.headingControl().orElseThrow();
        assertFalse(control.turnHeading(Rotation2d.fromDegrees(10.0)), "nor when it is just asked");
        HeadingSource source = drive.headingSource();
        control.confirmHeading();
        assertEquals(source, control.headingSource(), "nor may it confirm the heading");
        assertEquals(0.0, drive.getRotation().getDegrees(), 1e-9);
        gateBlocked = false;
        mayTurn = false;
        assertFalse(control.mayTurnHeading(), "what the drive says counts too");
        mayTurn = true;
        ticks(20, 0.0);
        assertEquals(0, headingTurns, "what was seen with the wrong map does not count");
        ticks(15, 0.0);
        assertEquals(1, headingTurns);
        assertEquals(90.0, drive.getRotation().getDegrees(), 1e-6);
        ticks(60, 0.0);
        assertEquals(1, headingTurns);
    }

    /** The correction while disabled is another one: it does not allow the one after a restart. */
    @Test
    void aRobotThatOnlyWantsItWhileDisabledIsNotTurnedAfterARestart() {
        noStation();
        restarted("disabled-only", 90.0);
        vision.correctHeadingWhileDisabled();
        driverStation(true, true, false);
        ticks(60, 0.0);
        assertEquals(0, headingTurns);
        driverStation(true, false, false);
        ticks(60, 0.0);
        assertEquals(1, headingTurns);
        assertEquals(90.0, drive.getRotation().getDegrees(), 1e-6);
    }

    /** Restarted in a match, then disabled for a moment: corrected then, and not once more when enabled. */
    @Test
    void aHeadingCorrectedWhileDisabledNeedsNoneAfterTheRestart() {
        driverStation(true, true, false);
        restarted("disabled-restart", 90.0);
        drive.doubtHeading();
        vision.correctHeadingAfterRestart();
        vision.correctHeadingWhileDisabled();
        ticks(5, 0.0);
        driverStation(true, false, false);
        ticks(60, 0.0);
        assertEquals(1, headingTurns);
        driverStation(true, true, false);
        facing(120.0); // turned while the gyro did not notice
        ticks(100, 0.0);
        assertEquals(1, headingTurns);
        assertEquals(90.0, drive.getRotation().getDegrees(), 1e-6);
    }

    /** With only the correction after a restart, a long disable in which the cameras come up is no loss. */
    @Test
    void aloneTheRestartIsMadeUpForWhileDisabledToo() {
        driverStation(true, true, false);
        restarted("alone-disabled", 90.0);
        vision.correctHeadingAfterRestart();
        cameras.get(0).dark = true;
        ticks(5, 0.0);
        driverStation(true, false, false);
        ticks(20, 0.0);
        cameras.get(0).dark = false;
        ticks(60, 0.0);
        assertEquals(1, headingTurns);
        assertEquals(90.0, drive.getRotation().getDegrees(), 1e-6);
    }

    /** The cameras' views together would not do after the restart, but one of them does while disabled. */
    @Test
    void theCamerasSetTheHeadingOnlyOnceAroundARestart() {
        for (boolean right : new boolean[] {false, true}) { // turned, or only confirmed
            headingTurns = 0;
            cameras.clear();
            driverStation(true, true, true);
            addCameras("once-a-" + right, "once-b-" + right);
            facing(right ? 0.0 : 90.0);
            truths.clear();
            vision.correctHeadingAfterRestart();
            vision.correctHeadingWhileDisabled();
            drive.doubtHeading();
            cameras.get(1).wrongTurn = new Rotation3d(0.0, 0.0, Math.toRadians(3.0));
            ticks(60, 0.0);
            assertEquals(0, headingTurns, "3 degrees apart: not while enabled");
            driverStation(true, false, true);
            ticks(60, 0.0);
            assertEquals(right ? 0 : 1, headingTurns);
            assertEquals(HeadingSource.CAMERAS, drive.headingSource());
            cameras.get(1).dark = true;
            facing(120.0); // or the camera was knocked
            driverStation(true, true, false);
            ticks(100, 0.0);
            assertEquals(right ? 0 : 1, headingTurns, "not once more");
            driverStation(true, true, true);
            drive.setPose(START);
            ticks(100, 0.0);
            assertEquals(right ? 0 : 1, headingTurns, "nor after an auto");
            CommandScheduler.getInstance().unregisterSubsystem(vision);
        }
    }

    /** Then they are not turned at the contact, unless an auto that starts over sets a wrong heading. */
    @Test
    void aHeadingFoundBeforeTheFirstContactStays() {
        noStation();
        restarted("before-contact", 90.0);
        vision.correctHeadingAfterRestart();
        vision.correctHeadingWhileDisabled();
        ticks(60, 0.0);
        assertEquals(1, headingTurns);
        facing(120.0);
        driverStation(true, true, true);
        ticks(60, 0.0);
        assertEquals(1, headingTurns);
        drive.setPose(START);
        ticks(60, 0.0);
        assertEquals(2, headingTurns);
        assertEquals(120.0, drive.getRotation().getDegrees(), 1e-6);
    }

    /** Five moments from each of two cameras: together ten, but neither says it by itself. */
    @Test
    void whileDisabledTheRestartDoesNotAddTheCamerasUp() {
        driverStation(true, true, false);
        cameras.clear();
        addCameras("add-a", "add-b");
        facing(90.0);
        truths.clear();
        vision.correctHeadingAfterRestart();
        vision.correctHeadingWhileDisabled();
        drive.doubtHeading();
        cameras.forEach(camera -> camera.dark = true);
        ticks(5, 0.0);
        for (boolean enabled : new boolean[] {false, true}) {
            driverStation(true, enabled, false);
            for (int i = 0; i < 60; i++) {
                cameras.get(0).dark = i % 10 != 0;
                cameras.get(1).dark = i % 10 != 5;
                ticks(1, 0.0);
            }
            assertEquals(enabled ? 1 : 0, headingTurns, enabled ? "enabled" : "disabled");
        }
    }

    /** A wrapper from before the correction, or one that forgets it: say so at boot, not in a match. */
    @Test
    void aWrapperThatDoesNotPassTheCorrectionOnFailsAtBoot() {
        VisionConsumer forgets =
                new VisionConsumer() {
                    @Override
                    public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
                        drive.addVisionMeasurement(pose, timestamp, stdDevs);
                    }

                    @Override
                    public Rotation2d getRotation() {
                        return drive.getRotation();
                    }
                };
        for (boolean gated : new boolean[] {false, true}) {
            consumer = gated ? TagMap.gate(forgets, () -> false) : forgets;
            cameras.clear();
            restarted("restart-forgets-" + gated, 90.0);
            ticks(5, 0.0); // without asking for the correction it works as ever
            assertThrows(IllegalStateException.class, vision::correctHeadingAfterRestart);
        }
    }

    @Test
    void theTagMapGateLetsTheDriversResetWin() {
        consumer = TagMap.gate(new Watcher(), () -> false);
        driverStation(true, true, false);
        restarted("restart-gate-driver", 90.0);
        vision.correctHeadingAfterRestart();
        ticks(20, 0.0);
        drive.setPose(START);
        ticks(100, 0.0);
        assertEquals(0, headingTurns);
    }

    /**
     * Restarts with everything around them at random, several things in the same loop, against the rule
     * that {@link RestartOrdersTest} plays in every order.
     */
    @Test
    void aWholeRobotFollowsTheRuleForTheHeadingAfterARestart() {
        Random random = new Random(3216);
        consumer = TagMap.gate(new Watcher(), () -> gateBlocked);
        int corrected = 0;
        for (int start = 0; start < 150; start++) {
            if (vision != null) {
                CommandScheduler.getInstance().unregisterSubsystem(vision);
            }
            noStation();
            cameras.clear();
            truths.clear();
            gateBlocked = false;
            addCameras("restart-any-" + start);
            vision.correctHeadingAfterRestart();
            double truth = random.nextInt(360) - 179.5;
            facing(truth);
            RestartOrdersTest.Rule rule = new RestartOrdersTest.Rule(false);
            double expected = 0.0;
            boolean station = false;
            boolean field = random.nextInt(8) > 0;
            boolean enabled = random.nextInt(8) > 0;
            boolean auto = random.nextBoolean();
            RestartOrdersTest.SetBy setBy = RestartOrdersTest.SetBy.NOBODY;
            for (int loop = 0; loop < 100; loop++) {
                station |= random.nextInt(4) == 0;
                if (loop > 10 && random.nextInt(40) == 0) {
                    enabled = !enabled;
                }
                if (random.nextInt(40) == 0) {
                    auto = !auto;
                }
                gateBlocked = random.nextInt(gateBlocked ? 4 : 60) == 0 != gateBlocked;
                driverStation(station, station && enabled, auto);
                DriverStationSim.setFmsAttached(station && field);
                DriverStationSim.notifyNewData();
                if (!station) {
                    noStation();
                }
                CameraIO camera = cameras.get(0);
                camera.dark = random.nextInt(8) == 0;
                camera.ageSecs = random.nextInt(8) == 0 ? 0.003 + 0.4 * random.nextInt(4) : 0.043;
                // Some of it happens before vision in this loop, some after it in the loop before.
                if (random.nextInt(90) == 0) {
                    expected = random.nextInt(360) - 179.5;
                    drive.setPose(
                            new Pose2d(START.getTranslation(), Rotation2d.fromDegrees(expected)));
                    setBy =
                            station && !(enabled && auto) || setBy == RestartOrdersTest.SetBy.DRIVER
                                    ? RestartOrdersTest.SetBy.DRIVER
                                    : RestartOrdersTest.SetBy.CODE;
                }
                SimHooks.stepTiming(0.0203);
                double now = Timer.getTimestamp();
                drive.periodic();
                truths.add(new Truth(now, drive.getSimTruePose()));
                double taken = now - camera.ageSecs;
                boolean arrives =
                        !camera.dark
                                && truthAt(taken).isPresent()
                                && camera.ageSecs <= VisionParams.defaults().maxAgeSecs();
                vision.periodic();
                boolean due =
                        rule.next(
                                new RestartOrdersTest.Loop(
                                        now,
                                        station,
                                        station && field,
                                        station && enabled,
                                        setBy,
                                        gateBlocked,
                                        arrives ? new double[] {taken} : new double[0]));
                setBy = RestartOrdersTest.SetBy.NOBODY;
                if (due) {
                    expected = truth;
                    corrected++;
                }
                assertEquals(
                        0.0,
                        drive.getRotation().minus(Rotation2d.fromDegrees(expected)).getDegrees(),
                        1e-6,
                        "start " + start + ", loop " + loop + ", due " + due);
            }
        }
        assertTrue(corrected > 30 && corrected < 120, corrected + " corrected");
    }

    /** A picture that arrived: when it was taken, and which way the robot faced then. */
    private record Picture(double taken, double facingDeg) {}

    /**
     * With both corrections, the rule for the heading, written a second time as a look back: what counts are
     * the pictures since the last thing that spoiled them.
     */
    private static final class BothRule {
        final List<Picture> pictures = new ArrayList<>();
        HeadingSource source = HeadingSource.GUESS;
        double headingDeg = 0.0;
        double freshEnabled = Double.NEGATIVE_INFINITY;
        double freshDisabled = Double.NEGATIVE_INFINITY;
        double contact = Double.NaN;
        /** The restart in a match was not made up for yet. */
        boolean owed = false;
        boolean wasEnabled = false;
        final List<String> did = new ArrayList<>();

        void next(double now, boolean station, boolean field, boolean enabled, boolean set, boolean blocked) {
            wasEnabled |= enabled;
            if (station && Double.isNaN(contact)) {
                contact = now;
                owed = field && enabled;
                freshEnabled = now;
            }
            owed &= now - contact <= 30.0 && !(set && source == HeadingSource.DRIVER);
            if (set || blocked) {
                freshEnabled = now;
                freshDisabled = now;
            }
            if (enabled) {
                freshDisabled = now;
            } else {
                freshEnabled = now;
            }
            Double seen = seenFacing(now, enabled ? freshEnabled : freshDisabled);
            if (seen == null) {
                return;
            }
            boolean right = Math.abs(Math.IEEEremainder(seen - headingDeg, 360.0)) <= 2.0;
            boolean may =
                    enabled
                            ? owed && !source.isSeen()
                            : source == HeadingSource.GUESS
                                    || right
                                    || (source == HeadingSource.CAMERAS && !wasEnabled);
            if (may) {
                did.add(enabled ? "enabled" : right ? "confirmed" : "disabled");
                boolean turned = enabled || !right;
                headingDeg = turned ? seen : headingDeg;
                boolean drivers = source == HeadingSource.DRIVER || source == HeadingSource.DRIVER_CONFIRMED;
                source = drivers ? HeadingSource.DRIVER_CONFIRMED : HeadingSource.CAMERAS;
                owed = false;
                freshEnabled = turned ? now : freshEnabled;
                freshDisabled = turned ? now : freshDisabled;
            }
        }

        /** Which way steady pictures say the robot faces, or null. */
        private Double seenFacing(double now, double fresh) {
            List<Picture> count =
                    pictures.stream()
                            .filter(picture -> picture.taken() > fresh && now - picture.taken() <= 1.0)
                            .sorted(Comparator.comparingDouble(Picture::taken))
                            .toList();
            int moments = 0;
            double last = Double.NEGATIVE_INFINITY;
            for (Picture picture : count) {
                if (picture.facingDeg() != count.get(0).facingDeg()) {
                    return null;
                }
                if (picture.taken() - last >= 0.015) {
                    moments++;
                    last = picture.taken();
                }
            }
            return moments >= 10 && last - count.get(0).taken() >= 0.5 ? count.get(0).facingDeg() : null;
        }
    }

    /** Restart, disable, enable, auto, the driver's button, covered tags and a turned robot, in any order. */
    @Test
    void aWholeRobotWithBothCorrectionsFollowsTheRule() {
        Random random = new Random(3216);
        consumer = TagMap.gate(new Watcher(), () -> gateBlocked);
        List<String> did = new ArrayList<>();
        for (int start = 0; start < 200; start++) {
            if (vision != null) {
                CommandScheduler.getInstance().unregisterSubsystem(vision);
            }
            noStation();
            cameras.clear();
            truths.clear();
            gateBlocked = false;
            addCameras("both-any-" + start);
            drive.doubtHeading();
            vision.correctHeadingAfterRestart();
            vision.correctHeadingWhileDisabled();
            BothRule rule = new BothRule();
            double truth = 10.0 * random.nextInt(36);
            facing(truth);
            int contact = random.nextInt(3) == 0 ? 45 : random.nextInt(5);
            boolean field = random.nextInt(8) > 0;
            boolean enabled = random.nextInt(4) > 0;
            boolean auto = random.nextBoolean();
            CameraIO camera = cameras.get(0);
            for (int loop = 0; loop < 220; loop++) {
                boolean station = loop >= contact;
                if (loop > contact + 3 && random.nextInt(50) == 0) {
                    enabled = !enabled;
                }
                auto ^= random.nextInt(60) == 0;
                camera.dark ^= random.nextInt(camera.dark ? 10 : 80) == 0;
                gateBlocked = random.nextInt(gateBlocked ? 4 : 150) == 0 != gateBlocked;
                if (random.nextInt(120) == 0) {
                    truth = 10.0 * random.nextInt(36); // picked up, or the camera was knocked
                    facing(truth);
                }
                driverStation(station, station && enabled, auto);
                DriverStationSim.setFmsAttached(station && field);
                DriverStationSim.notifyNewData();
                if (!station) {
                    noStation();
                }
                boolean set = random.nextInt(150) == 0;
                if (set) {
                    rule.headingDeg = 10.0 * random.nextInt(36);
                    drive.setPose(
                            new Pose2d(START.getTranslation(), Rotation2d.fromDegrees(rule.headingDeg)));
                    rule.source =
                            !station
                                    ? HeadingSource.GUESS
                                    : enabled && auto ? HeadingSource.AUTO : HeadingSource.DRIVER;
                }
                SimHooks.stepTiming(0.0203);
                double now = Timer.getTimestamp();
                drive.periodic();
                truths.add(new Truth(now, drive.getSimTruePose()));
                double taken = now - camera.ageSecs;
                if (!camera.dark && truthAt(taken).isPresent()) {
                    double facing = truthAt(taken).get().getRotation().getDegrees();
                    rule.pictures.add(new Picture(taken, Math.rint(facing)));
                }
                vision.periodic();
                rule.next(now, station, station && field, station && enabled, set, gateBlocked);
                String when = "start " + start + ", loop " + loop + ", " + rule.did;
                assertEquals(rule.source, drive.headingSource(), when);
                double off = Math.IEEEremainder(rule.headingDeg - drive.getRotation().getDegrees(), 360.0);
                assertEquals(0.0, off, 1e-6, when);
            }
            did.addAll(rule.did);
        }
        for (String kind : new String[] {"enabled", "disabled", "confirmed"}) {
            assertTrue(did.stream().filter(kind::equals).count() > 30, kind + " in " + did);
        }
    }

    /** Frames that come later and later: 0.7 s of loops, but the pictures span only 0.46 s. */
    @Test
    void aSolveCountsFromWhenItsPictureWasTaken() {
        driverStation(true, true, false);
        restarted("restart-late", 90.0);
        vision.correctHeadingAfterRestart();
        for (int i = 0; i < 35; i++) {
            cameras.get(0).ageSecs += 0.007;
            ticks(1, 0.0);
        }
        assertEquals(0, headingTurns);
        ticks(15, 0.0);
        assertEquals(1, headingTurns);
    }

    /** One tag cannot measure the heading by itself. */
    @Test
    void singleTagsNeverCorrectTheHeadingAfterARestart() {
        driverStation(true, true, false);
        restarted("restart-single", 20.0);
        vision.correctHeadingAfterRestart();
        cameras.get(0).multiTag = false;
        ticks(75, 0.02);
        ticks(100, 0.0);
        assertEquals(0, headingTurns);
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
