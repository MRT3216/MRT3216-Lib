// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * Every trust value and limit given to {@link Vision} reaches the measurements it is for, and what
 * is fused carries the frame's own time and trust. On a paused clock.
 */
class VisionSettingsTest {
    private static final double EPS = 1e-9;
    private static final Pose3d TAG = new Pose3d(8.0, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.PI));
    private static final Field FIELD =
            new Field(
                    "Test",
                    "2027",
                    "Test",
                    null,
                    16.0,
                    8.0,
                    "FRC",
                    List.of(
                            new FieldTag(1, TAG),
                            new FieldTag(2, new Pose3d(8.0, 4.5, 0.0, new Rotation3d(0.0, 0.0, Math.PI)))));

    /** No two are equal and none is a default, so a value in the wrong place shows. */
    private static final VisionParams CUSTOM =
            new VisionParams(
                    0.11,
                    0.12,
                    0.13,
                    0.14,
                    Math.toRadians(20.0),
                    0.4,
                    0.7,
                    Math.toRadians(25.0),
                    0.5,
                    2.0,
                    0.35,
                    0.07,
                    4.5,
                    1.5);

    private record Fused(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {}

    private static final class Drive implements VisionConsumer {
        final List<Fused> fused = new ArrayList<>();
        Optional<Rotation2d> heading = Optional.of(Rotation2d.ZERO);
        double yawRate = 0.0;

        @Override
        public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
            fused.add(new Fused(pose, timestamp, stdDevs));
        }

        @Override
        public Rotation2d getRotation() {
            return heading.orElse(Rotation2d.ZERO);
        }

        @Override
        public Optional<Rotation2d> headingAt(double timestampSeconds) {
            return heading;
        }

        @Override
        public double yawRateRadPerSec() {
            return yawRate;
        }
    }

    private static final class CameraIO implements VisionIO {
        FrameObservation[] frames = new FrameObservation[0];
        TagObservation[] tags = new TagObservation[0];
        RobotPoseObservation[] poses = new RobotPoseObservation[0];
        final List<String> calls = new ArrayList<>();

        @Override
        public void setRobotOrientation(Rotation2d heading, double yawRateRadPerSec) {
            calls.add(
                    String.format(
                            Locale.ROOT, "orientation %.1f %.1f", heading.getDegrees(), yawRateRadPerSec));
        }

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            calls.add("read");
            inputs.connected = true;
            inputs.frames = frames;
            inputs.tags = tags;
            inputs.robotPoses = poses;
            inputs.robotPoseTagIds = new int[] {1};
        }
    }

    private static int visionNumber = 0;

    private final Drive drive = new Drive();
    private final CameraIO camera = new CameraIO();
    private final List<Vision> built = new ArrayList<>();
    private double captured;

    @BeforeEach
    void pauseTheClock() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        SimHooks.stepTiming(1.0);
        captured = Timer.getTimestamp() - 0.05;
    }

    @AfterEach
    void cleanUp() {
        SimHooks.resumeTiming();
        built.forEach(CommandScheduler.getInstance()::unregisterSubsystem);
    }

    private Vision vision(VisionParams params, Set<Integer> allowedTags, boolean constrained) {
        CameraConfig config =
                new CameraConfig("settings-" + visionNumber++, Transform3d.ZERO)
                        .withAllowConstrained(constrained);
        Vision vision = new Vision(drive, FIELD, allowedTags, params, List.of(config), camera);
        built.add(vision);
        return vision;
    }

    private Vision custom() {
        return vision(CUSTOM, Set.of(), true);
    }

    /** What reached the drive in one loop. */
    private List<Fused> fuse(Vision vision) {
        drive.fused.clear();
        vision.periodic();
        return List.copyOf(drive.fused);
    }

    private static Transform3d ahead(double meters, double yawDeg) {
        // The tag faces the camera, turned by the yaw the robot really has.
        return new Transform3d(
                new Pose3d(8.0 - meters, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(yawDeg))), TAG);
    }

    private void singleTag(double meters, double yawDeg, double ambiguity) {
        camera.frames =
                new FrameObservation[] {new FrameObservation(captured, false, Transform3d.ZERO, 0.0)};
        Transform3d seen = ahead(meters, yawDeg);
        camera.tags = new TagObservation[] {new TagObservation(0, 1, seen, seen, ambiguity, false)};
        camera.poses = new RobotPoseObservation[0];
    }

    /** Both tags at the same distance from the camera. */
    private void multiTag(double meters, double reprojectionError) {
        camera.frames =
                new FrameObservation[] {
                    new FrameObservation(
                            captured,
                            true,
                            new Transform3d(new Translation3d(8.0 - meters, 4.0, 0.0), Rotation3d.ZERO),
                            reprojectionError)
                };
        Transform3d seen = ahead(meters, 0.0);
        camera.tags =
                new TagObservation[] {
                    new TagObservation(0, 1, seen, seen, 0.1, true),
                    new TagObservation(0, 2, seen, seen, 0.1, true)
                };
        camera.poses = new RobotPoseObservation[0];
    }

    private void megatag2(double x, double z, double rollDeg, double ageSecs) {
        camera.frames = new FrameObservation[0];
        camera.tags = new TagObservation[0];
        camera.poses =
                new RobotPoseObservation[] {
                    new RobotPoseObservation(
                            Timer.getTimestamp() - ageSecs,
                            new Pose3d(x, 4.0, z, new Rotation3d(Math.toRadians(rollDeg), 0.0, 0.0)),
                            1,
                            2.0,
                            RobotPoseType.MEGATAG_2,
                            0)
                };
    }

    private double fusedStdDev(Vision vision) {
        List<Fused> fused = fuse(vision);
        assertEquals(1, fused.size());
        return fused.get(0).stdDevs().get(0, 0);
    }

    /** k * d^2 / n, each kind of solve with its own k. */
    @Test
    void eachKindOfSolveGetsItsOwnTrust() {
        Vision vision = custom();
        multiTag(3.0, 0.5);
        assertEquals(0.11 * 9.0 / 2.0, fusedStdDev(vision), EPS);
        singleTag(3.0, 0.0, 0.1);
        assertEquals(0.12 * 9.0, fusedStdDev(vision), EPS);
        vision.setPrecisionMode(true);
        assertEquals(0.13 * 9.0, fusedStdDev(vision), EPS);
        megatag2(4.0, 0.0, 0.0, 0.05);
        assertEquals(0.14 * 4.0, fusedStdDev(vision), EPS);
    }

    @Test
    void aCloseTagIsNeverTrustedMoreThanTheFloor() {
        singleTag(0.3, 0.0, 0.1);
        assertEquals(0.07, fusedStdDev(custom()), EPS);
    }

    @Test
    void whatIsFusedHasThePoseTimeAndTrustOfItsFrame() {
        multiTag(3.0, 0.5);
        Fused fused = fuse(custom()).get(0);
        assertEquals(5.0, fused.pose().getX(), EPS);
        assertEquals(4.0, fused.pose().getY(), EPS);
        assertEquals(captured, fused.timestamp(), EPS);
        assertEquals(fused.stdDevs().get(0, 0), fused.stdDevs().get(1, 0), EPS);
        assertEquals(Double.POSITIVE_INFINITY, fused.stdDevs().get(2, 0), "the gyro owns heading");
    }

    @Test
    void theHeadingLimitForOneTagIsTheOneGiven() {
        Vision vision = custom();
        singleTag(3.0, 18.0, 0.1);
        assertEquals(1, fuse(vision).size(), "18 of 20 degrees");
        singleTag(3.0, 22.0, 0.1);
        assertEquals(0, fuse(vision).size(), "22 of 20 degrees");
    }

    @Test
    void theAmbiguityLimitCountsWhenThereIsNoHeading() {
        Vision vision = custom();
        drive.heading = Optional.empty();
        singleTag(3.0, 0.0, 0.33);
        assertEquals(1, fuse(vision).size(), "0.33 of 0.35");
        singleTag(3.0, 0.0, 0.37);
        assertEquals(0, fuse(vision).size(), "0.37 of 0.35");
    }

    @Test
    void theMultiTagLimitsAreTheOnesGiven() {
        Vision vision = custom();
        multiTag(4.4, 1.4);
        assertEquals(1, fuse(vision).size());
        multiTag(4.6, 1.4);
        assertEquals(0, fuse(vision).size(), "4.6 of 4.5 meters");
        multiTag(4.4, 1.6);
        assertEquals(0, fuse(vision).size(), "1.6 of 1.5 pixels");
    }

    @Test
    void theLimitsForAnImpossiblePoseAreTheOnesGiven() {
        Vision vision = custom();
        megatag2(-0.3, 0.0, 0.0, 0.05);
        assertEquals(1, fuse(vision).size(), "0.3 of 0.4 m off the field");
        megatag2(-0.5, 0.0, 0.0, 0.05);
        assertEquals(0, fuse(vision).size(), "0.5 of 0.4 m off the field");
        megatag2(4.0, 0.6, 0.0, 0.05);
        assertEquals(1, fuse(vision).size(), "0.6 of 0.7 m above the floor");
        megatag2(4.0, 0.8, 0.0, 0.05);
        assertEquals(0, fuse(vision).size(), "0.8 of 0.7 m above the floor");
        megatag2(4.0, 0.0, 23.0, 0.05);
        assertEquals(1, fuse(vision).size(), "tilted 23 of 25 degrees");
        megatag2(4.0, 0.0, 27.0, 0.05);
        assertEquals(0, fuse(vision).size(), "tilted 27 of 25 degrees");
    }

    @Test
    void theAgeAndTurnRateLimitsAreTheOnesGiven() {
        Vision vision = custom();
        megatag2(4.0, 0.0, 0.0, 0.45);
        assertEquals(1, fuse(vision).size(), "0.45 of 0.5 s old");
        megatag2(4.0, 0.0, 0.0, 0.55);
        assertEquals(0, fuse(vision).size(), "0.55 of 0.5 s old");
        megatag2(4.0, 0.0, 0.0, 0.05);
        drive.yawRate = 1.9;
        assertEquals(1, fuse(vision).size(), "turning 1.9 of 2 rad/s");
        drive.yawRate = -2.1;
        assertEquals(0, fuse(vision).size(), "turning 2.1 of 2 rad/s");
    }

    @Test
    void aTagThatIsNotAllowedIsNotUsed() {
        singleTag(3.0, 0.0, 0.1); // tag 1
        assertEquals(1, fuse(vision(CUSTOM, Set.of(1), false)).size());
        assertEquals(0, fuse(vision(CUSTOM, Set.of(2), false)).size());
    }

    /** Precision mode trusts single-tag solves more, never less. */
    @Test
    void precisionModeTrustsASingleTagMoreByDefault() {
        VisionParams params = VisionParams.defaults();
        assertTrue(params.kPrecise() < params.kSingleTag());
    }

    /** A drive that keeps no heading history must not pass off its heading now as the one then. */
    @Test
    void aDriveWithoutAHeadingHistoryIsJudgedByAmbiguity() {
        List<Double> fused = new ArrayList<>();
        VisionConsumer simple =
                new VisionConsumer() {
                    @Override
                    public void addVisionMeasurement(
                            Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
                        fused.add(timestamp);
                    }

                    @Override
                    public Rotation2d getRotation() {
                        return Rotation2d.ZERO;
                    }
                };
        CameraConfig config = new CameraConfig("settings-" + visionNumber++, Transform3d.ZERO);
        Vision vision = new Vision(simple, FIELD, Set.of(), CUSTOM, List.of(config), camera);
        built.add(vision);
        singleTag(3.0, 0.0, 0.37);
        vision.periodic();
        assertEquals(List.of(), fused, "0.37 of 0.35");
        singleTag(3.0, 0.0, 0.33);
        vision.periodic();
        assertEquals(1, fused.size(), "0.33 of 0.35");
    }

    @Test
    void theMatchSummaryCountsUsedAndRefusedPosesPerCamera() {
        String name = "settings-counted";
        CameraConfig config = new CameraConfig(name, Transform3d.ZERO);
        Vision vision = new Vision(drive, FIELD, Set.of(), CUSTOM, List.of(config), camera);
        built.add(vision);
        megatag2(4.0, 0.0, 0.0, 0.05);
        vision.periodic();
        vision.periodic();
        megatag2(4.0, 3.0, 0.0, 0.05); // above the floor
        vision.periodic();
        String summary = MatchSummary.shared().toJson();
        assertTrue(summary.contains("\"" + name + "\":{\"accepted\":2,\"rejected\":1}"), summary);
    }

    /** The two multi-tag limits must be chosen from real logs, so nobody gets them unasked. */
    @Test
    void theMultiTagLimitsAreOffUntilChosen() {
        // The short form is the same values in the same order, with those two off.
        assertEquals(
                new VisionParams(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0, 0),
                new VisionParams(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12));
        multiTag(7.5, 50.0);
        assertEquals(1, fuse(vision(VisionParams.defaults(), Set.of(), false)).size());
    }

    @Test
    void precisionModeLastsAsLongAsItsCommand() {
        Vision vision = custom();
        singleTag(3.0, 0.0, 0.1);
        var command = vision.precisionModeCommand();
        command.initialize();
        assertEquals(0.13 * 9.0, fusedStdDev(vision), EPS);
        assertFalse(command.isFinished());
        command.end(true);
        assertEquals(0.12 * 9.0, fusedStdDev(vision), EPS);
    }

    /** MegaTag 2 solves with the heading it was last sent, so that has to be this loop's. */
    @Test
    void theCameraGetsHeadingAndTurnRateBeforeItIsRead() {
        Vision vision = custom();
        drive.heading = Optional.of(Rotation2d.fromDegrees(30.0));
        drive.yawRate = 1.5;
        vision.periodic();
        assertEquals(List.of("orientation 30.0 1.5", "read"), camera.calls);
    }

    @Test
    void whatTheRobotAsksAboutTagsIsAboutThatCameraAndThatTag() {
        CameraIO other = new CameraIO();
        List<CameraConfig> configs =
                List.of(
                        new CameraConfig("settings-" + visionNumber++, Transform3d.ZERO),
                        new CameraConfig("settings-" + visionNumber++, Transform3d.ZERO));
        Vision vision = new Vision(drive, FIELD, Set.of(), CUSTOM, configs, camera, other);
        built.add(vision);
        singleTag(3.0, 0.0, 0.1);
        other.frames = camera.frames;
        Transform3d seen = ahead(3.0, 0.0);
        other.tags = new TagObservation[] {new TagObservation(0, 2, seen, seen, 0.1, false)};
        vision.periodic();
        assertTrue(vision.cameraSeesTag(0, 1));
        assertFalse(vision.cameraSeesTag(0, 2));
        assertFalse(vision.cameraSeesTag(1, 1));
        assertTrue(vision.cameraSeesTag(1, 2));
        assertEquals(Optional.of(TAG), vision.getTagPose(1));
        assertEquals(Optional.empty(), vision.getTagPose(9));
    }

    @Test
    void everyCameraNeedsAConfig() {
        List<CameraConfig> two =
                List.of(
                        new CameraConfig("settings-extra-a", Transform3d.ZERO),
                        new CameraConfig("settings-extra-b", Transform3d.ZERO));
        try {
            assertThrows(
                    IllegalArgumentException.class,
                    () -> new Vision(drive, FIELD, Set.of(), CUSTOM, two, camera));
            assertThrows(
                    IllegalArgumentException.class,
                    () -> new Vision(drive, FIELD, Set.of(), CUSTOM, List.of(), camera));
        } finally {
            // A subsystem registers itself before its constructor runs, and these two never got further.
            CommandScheduler.getInstance().unregisterAllSubsystems();
        }
    }
}
