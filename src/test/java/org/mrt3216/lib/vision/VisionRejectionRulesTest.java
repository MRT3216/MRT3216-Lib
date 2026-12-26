// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleFunction;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.mrt3216.lib.vision.VisionProcessor.Measurement;
import org.mrt3216.lib.vision.VisionProcessor.RejectReason;
import org.mrt3216.lib.vision.VisionProcessor.Rejection;
import org.mrt3216.lib.vision.VisionProcessor.Result;
import org.mrt3216.lib.vision.VisionProcessor.RobotHistory;
import org.mrt3216.lib.vision.VisionProcessor.SourceType;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Where each {@link VisionProcessor} limit lies, which tags and which solve a pose comes from, and
 * what an accepted or rejected pose says about itself.
 */
class VisionRejectionRulesTest {
    private static final double NOW = 10.0;
    private static final double FRAME_TIME = NOW - 0.05;
    private static final double EPS = 1e-9;
    private static final int CAMERA_INDEX = 2;

    /** Tag 1 and tag 2 on one wall, 1.5 m apart, both facing back toward lower x. */
    private static final Pose3d TAG_1 = new Pose3d(8.0, 4.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI));

    private static final Pose3d TAG_2 = new Pose3d(8.0, 5.5, 0.5, new Rotation3d(0.0, 0.0, Math.PI));

    /** A tag the field does not have. */
    private static final int UNKNOWN = 99;

    private static final Field FIELD =
            new Field(
                    "Test",
                    "2027",
                    "Test",
                    null,
                    16.0,
                    8.0,
                    "FRC",
                    List.of(new FieldTag(1, TAG_1), new FieldTag(2, TAG_2)));

    /** Camera 0.3 m forward at the height of the tags, level, facing forward. */
    private static final Transform3d MOUNT =
            new Transform3d(new Translation3d(0.3, 0.0, 0.5), Rotation3d.ZERO);

    private static final CameraConfig CAMERA = new CameraConfig("Test", MOUNT);

    /** Facing the wall: the camera is 2 m from tag 1 and 2.5 m from tag 2. */
    private static final Pose3d ROBOT = robot(5.7, 0.0);

    private static final VisionParams DEFAULTS = VisionParams.defaults();

    private static Pose3d robot(double x, double yawDegrees) {
        return new Pose3d(x, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(yawDegrees)));
    }

    private static VisionParams params(
            double maxHeadingErrorRad,
            double maxZ,
            double maxTilt,
            double maxAge,
            double maxYawRate,
            double maxAmbiguity) {
        return new VisionParams(
                0.02,
                0.04,
                0.01,
                0.02,
                maxHeadingErrorRad,
                0.5,
                maxZ,
                maxTilt,
                maxAge,
                maxYawRate,
                maxAmbiguity,
                0.03);
    }

    private static VisionParams multiTagLimits(double maxDistance, double maxReprojectionError) {
        return new VisionParams(
                0.02, 0.04, 0.01, 0.02, 0.17, 0.5, 0.25, 0.17, 0.3, 3.0, 0.2, 0.03, maxDistance,
                maxReprojectionError);
    }

    // The robot.

    private static RobotHistory facing(DoubleFunction<Rotation2d> headingAt, double yawRate) {
        return new RobotHistory() {
            @Override
            public Optional<Rotation2d> headingAt(double timestampSeconds) {
                return Optional.ofNullable(headingAt.apply(timestampSeconds));
            }

            @Override
            public double yawRateRadPerSec() {
                return yawRate;
            }
        };
    }

    private static RobotHistory facing(double degrees) {
        return facing(t -> Rotation2d.fromDegrees(degrees), 0.0);
    }

    private static final RobotHistory STILL = facing(0.0);

    /** Heading 0 when the frame was taken, but 90 degrees by the time it is processed. */
    private static final RobotHistory TURNED_SINCE =
            facing(t -> t <= FRAME_TIME ? Rotation2d.ZERO : Rotation2d.fromDegrees(90.0), 0.0);

    // What the camera sends.

    private static final Transform3d OTHER_SOLVE =
            new Transform3d(new Translation3d(1.0, 1.0, 0.0), Rotation3d.ZERO);

    private static Transform3d see(Pose3d robot, Pose3d tag) {
        return new Transform3d(robot.transformBy(MOUNT), tag);
    }

    private static FrameObservation multiTag(Pose3d robot, double timestamp, double reprojection) {
        Pose3d camera = robot.transformBy(MOUNT);
        return new FrameObservation(
                timestamp,
                true,
                new Transform3d(camera.getTranslation(), camera.getRotation()),
                reprojection);
    }

    private static FrameObservation singleTag(double timestamp) {
        return new FrameObservation(timestamp, false, Transform3d.ZERO, 0.0);
    }

    /** The alternate solve is elsewhere: a multi-tag solve goes with the best one. */
    private static TagObservation used(int frame, int id, Transform3d seen) {
        return new TagObservation(frame, id, seen, OTHER_SOLVE, 0.1, true);
    }

    private static TagObservation unused(int frame, int id, Transform3d seen) {
        return new TagObservation(frame, id, seen, seen, 0.1, false);
    }

    private static TagObservation solved(int id, Transform3d best, Transform3d alt, double ambiguity) {
        return new TagObservation(0, id, best, alt, ambiguity, false);
    }

    private static VisionIOInputs inputs(FrameObservation frame, TagObservation... tags) {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames = new FrameObservation[] {frame};
        inputs.tags = tags;
        return inputs;
    }

    /** A good multi-tag frame of tag 1 from {@code robot}. */
    private static VisionIOInputs multiTagFrom(Pose3d robot) {
        return inputs(multiTag(robot, FRAME_TIME, 0.3), used(0, 1, see(robot, TAG_1)));
    }

    /** A single-tag frame of tag 1 whose two solves are the given robot poses. */
    private static VisionIOInputs singleTagFrom(Pose3d best, Pose3d alt) {
        return inputs(singleTag(FRAME_TIME), solved(1, see(best, TAG_1), see(alt, TAG_1), 0.1));
    }

    private static VisionIOInputs megatag(
            RobotPoseType type, Pose3d pose, double timestamp, int tagCount, int firstTag, int... ids) {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.robotPoses =
                new RobotPoseObservation[] {
                    new RobotPoseObservation(timestamp, pose, tagCount, 3.0, type, firstTag)
                };
        inputs.robotPoseTagIds = ids;
        return inputs;
    }

    private static VisionIOInputs megatag2(Pose3d pose, double timestamp) {
        return megatag(RobotPoseType.MEGATAG_2, pose, timestamp, 1, 0, 1);
    }

    private static Result run(
            CameraConfig camera, VisionIOInputs inputs, RobotHistory robot, VisionParams params) {
        return new VisionProcessor(FIELD, Set.of())
                .process(CAMERA_INDEX, camera, inputs, robot, NOW, params, false);
    }

    private static Result run(VisionIOInputs inputs, RobotHistory robot) {
        return run(CAMERA, inputs, robot, DEFAULTS);
    }

    private static Measurement accepted(Result result) {
        assertEquals(List.of(), result.rejected());
        assertEquals(1, result.accepted().size());
        return result.accepted().get(0);
    }

    private static Rejection rejected(RejectReason reason, Result result) {
        assertEquals(List.of(), result.accepted());
        assertEquals(1, result.rejected().size());
        assertEquals(reason, result.rejected().get(0).reason());
        return result.rejected().get(0);
    }

    private static void assertAt(Pose3d expected, Pose3d actual) {
        assertNotNull(actual, "no pose");
        assertEquals(expected.getX(), actual.getX(), EPS, "x");
        assertEquals(expected.getY(), actual.getY(), EPS, "y");
        assertEquals(expected.getZ(), actual.getZ(), EPS, "z");
        assertEquals(expected.getRotation().getZ(), actual.getRotation().getZ(), EPS, "yaw");
    }

    // The limits.

    /** From the 2027 vision review and the VisionParams docs. */
    @Test
    void theDefaultLimits() {
        assertEquals(
                new VisionParams(
                        0.02,
                        0.04,
                        0.01,
                        0.02,
                        Math.toRadians(10.0),
                        0.5,
                        0.25,
                        Math.toRadians(10.0),
                        0.3,
                        3.0,
                        0.2,
                        0.03,
                        0.0,
                        0.0),
                DEFAULTS);
        VisionParams withoutMultiTagLimits = params(0.17, 0.25, 0.17, 0.3, 3.0, 0.2);
        assertEquals(0.0, withoutMultiTagLimits.maxMultiTagDistanceMeters(), "off unless it is given");
        assertEquals(0.0, withoutMultiTagLimits.maxMultiTagReprojectionError(), "off unless it is given");
    }

    @Test
    void aFrameIsUsedUpToTheAgeLimit() {
        VisionParams quarterSecond = params(0.17, 0.25, 0.17, 0.25, 3.0, 0.2);
        accepted(run(CAMERA, megatag2(ROBOT, NOW - 0.25), STILL, quarterSecond));
        rejected(
                RejectReason.TOO_OLD, run(CAMERA, megatag2(ROBOT, NOW - 0.26), STILL, quarterSecond));
        rejected(
                RejectReason.TOO_OLD,
                run(inputs(singleTag(NOW - 0.31), solved(1, see(ROBOT, TAG_1), null, 0.1)), STILL));
    }

    /** 20 ms: the camera's clock and the robot's are never exactly together. */
    @Test
    void aFrameMayBeTwentyMillisecondsAhead() {
        VisionProcessor processor = new VisionProcessor(FIELD, Set.of());
        for (double ahead : new double[] {0.019, 0.02}) {
            accepted(processor.process(0, CAMERA, megatag2(ROBOT, ahead), STILL, 0.0, DEFAULTS, false));
        }
        rejected(
                RejectReason.FUTURE_TIMESTAMP,
                processor.process(0, CAMERA, megatag2(ROBOT, 0.021), STILL, 0.0, DEFAULTS, false));
    }

    @Test
    void turningEitherWayIsAllowedUpToTheRateLimit() {
        VisionParams twoRadPerSec = params(0.17, 0.25, 0.17, 0.3, 2.0, 0.2);
        for (VisionIOInputs inputs :
                List.of(multiTagFrom(ROBOT), singleTagFrom(ROBOT, ROBOT), megatag2(ROBOT, FRAME_TIME))) {
            for (double sign : new double[] {-1.0, 1.0}) {
                accepted(run(CAMERA, inputs, facing(t -> Rotation2d.ZERO, sign * 2.0), twoRadPerSec));
                rejected(
                        RejectReason.YAW_RATE,
                        run(CAMERA, inputs, facing(t -> Rotation2d.ZERO, sign * 2.01), twoRadPerSec));
            }
        }
    }

    @Test
    void aPoseMayBeAboveOrBelowTheFloorByTheLimit() {
        VisionParams tenCentimeters = params(0.17, 0.1, 0.17, 0.3, 3.0, 0.2);
        for (double sign : new double[] {-1.0, 1.0}) {
            Pose3d atLimit = new Pose3d(5.7, 4.0, sign * 0.1, Rotation3d.ZERO);
            accepted(run(CAMERA, megatag2(atLimit, FRAME_TIME), STILL, tenCentimeters));
            Pose3d beyond = new Pose3d(5.7, 4.0, sign * 0.11, Rotation3d.ZERO);
            rejected(
                    RejectReason.Z_ERROR,
                    run(CAMERA, megatag2(beyond, FRAME_TIME), STILL, tenCentimeters));
        }
    }

    @Test
    void aPoseMayRollOrPitchEitherWayByTheLimit() {
        for (double sign : new double[] {-1.0, 1.0}) {
            Rotation3d roll = new Rotation3d(sign * 0.1, 0.0, 0.0);
            Rotation3d pitch = new Rotation3d(0.0, sign * 0.1, 0.0);
            // What the rotation itself says, which may differ from 0.1 in the last digit.
            VisionParams rollLimit = params(0.17, 0.25, Math.abs(roll.getX()), 0.3, 3.0, 0.2);
            VisionParams pitchLimit = params(0.17, 0.25, Math.abs(pitch.getY()), 0.3, 3.0, 0.2);
            accepted(run(CAMERA, megatag2(new Pose3d(ROBOT.getTranslation(), roll), FRAME_TIME), STILL, rollLimit));
            accepted(run(CAMERA, megatag2(new Pose3d(ROBOT.getTranslation(), pitch), FRAME_TIME), STILL, pitchLimit));
            for (Rotation3d beyond :
                    List.of(new Rotation3d(sign * 0.11, 0.0, 0.0), new Rotation3d(0.0, sign * 0.11, 0.0))) {
                rejected(
                        RejectReason.ROLL_PITCH,
                        run(
                                CAMERA,
                                megatag2(new Pose3d(ROBOT.getTranslation(), beyond), FRAME_TIME),
                                STILL,
                                params(0.17, 0.25, 0.1, 0.3, 3.0, 0.2)));
            }
        }
    }

    /** 30 degrees, written out: wide enough for a heading reset by eye. */
    @Test
    void aMultiTagSolveMayFaceThirtyDegreesOffEitherWay() {
        for (double sign : new double[] {-1.0, 1.0}) {
            accepted(run(multiTagFrom(robot(5.7, sign * 29.0)), STILL));
            rejected(
                    RejectReason.HEADING_MISMATCH, run(multiTagFrom(robot(5.7, sign * 31.0)), STILL));
        }
    }

    @Test
    void aSingleTagSolveMayFaceTheLimitOffEitherWay() {
        VisionParams sixDegrees = params(Math.toRadians(6.0), 0.25, 0.17, 0.3, 3.0, 0.2);
        for (double sign : new double[] {-1.0, 1.0}) {
            Pose3d near = robot(5.7, sign * 5.9);
            Pose3d off = robot(5.7, sign * 6.1);
            accepted(run(CAMERA, singleTagFrom(near, near), STILL, sixDegrees));
            rejected(
                    RejectReason.HEADING_MISMATCH,
                    run(CAMERA, singleTagFrom(off, off), STILL, sixDegrees));
        }
    }

    /** With no rotation in the solve nothing is rounded, so this is the limit itself. */
    @Test
    void aSingleTagSolveExactlyAtTheHeadingLimitIsUsed() {
        for (double sign : new double[] {-1.0, 1.0}) {
            Field unturned =
                    new Field(
                            "Test",
                            "2027",
                            "Test",
                            null,
                            16.0,
                            8.0,
                            "FRC",
                            List.of(new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, Rotation3d.ZERO))));
            Transform3d ahead = new Transform3d(new Translation3d(2.0, 0.0, 0.0), Rotation3d.ZERO);
            RobotHistory eighth = facing(t -> new Rotation2d(sign * 0.125), 0.0);
            accepted(
                    new VisionProcessor(unturned, Set.of())
                            .process(
                                    CAMERA_INDEX,
                                    CAMERA,
                                    inputs(singleTag(FRAME_TIME), solved(1, ahead, ahead, 0.1)),
                                    eighth,
                                    NOW,
                                    params(0.125, 0.25, 0.17, 0.3, 3.0, 0.2),
                                    false));
        }
    }

    /** A robot facing the blue wall: 179 and -179 degrees are 2 degrees apart. */
    @Test
    void headingsAreComparedAcrossTheHalfTurn() {
        CameraConfig rear =
                new CameraConfig(
                        "Rear",
                        new Transform3d(new Translation3d(-0.3, 0.0, 0.5), new Rotation3d(0.0, 0.0, Math.PI)));
        Pose3d robot = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(179.0)));
        Pose3d camera = robot.transformBy(rear.robotToCamera());
        Transform3d seen = new Transform3d(camera, TAG_1);
        VisionIOInputs multi =
                inputs(
                        new FrameObservation(
                                FRAME_TIME,
                                true,
                                new Transform3d(camera.getTranslation(), camera.getRotation()),
                                0.3),
                        used(0, 1, seen));
        assertAt(robot, accepted(run(rear, multi, facing(-179.0), DEFAULTS)).pose());
        VisionIOInputs single = inputs(singleTag(FRAME_TIME), solved(1, seen, seen, 0.1));
        assertAt(robot, accepted(run(rear, single, facing(-179.0), DEFAULTS)).pose());
    }

    @Test
    void theHeadingIsTheOneAtTheFramesTime() {
        accepted(run(multiTagFrom(ROBOT), TURNED_SINCE));
        accepted(run(singleTagFrom(ROBOT, ROBOT), TURNED_SINCE));
        rejected(RejectReason.HEADING_MISMATCH, run(multiTagFrom(robot(5.7, 90.0)), TURNED_SINCE));
    }

    @Test
    void withoutAHeadingTheAmbiguityMayBeUpToTheLimit() {
        VisionParams quarter = params(0.17, 0.25, 0.17, 0.3, 3.0, 0.25);
        RobotHistory noHeading = facing(t -> null, 0.0);
        Transform3d seen = see(ROBOT, TAG_1);
        accepted(
                run(CAMERA, inputs(singleTag(FRAME_TIME), solved(1, seen, seen, 0.25)), noHeading, quarter));
        rejected(
                RejectReason.AMBIGUOUS,
                run(CAMERA, inputs(singleTag(FRAME_TIME), solved(1, seen, seen, 0.26)), noHeading, quarter));
    }

    @Test
    void theRangeLimitIsTheCamerasOwn() {
        Transform3d twoMeters = new Transform3d(new Translation3d(2.0, 0.0, 0.0), TAG_1.getRotation());
        VisionIOInputs near = inputs(singleTag(FRAME_TIME), solved(1, twoMeters, twoMeters, 0.1));
        accepted(run(CAMERA.withMaxSingleTagDistance(2.0), near, STILL, DEFAULTS));
        rejected(
                RejectReason.TOO_FAR, run(CAMERA.withMaxSingleTagDistance(1.99), near, STILL, DEFAULTS));

        // 5 m from tag 1, beyond the default range.
        VisionIOInputs far = singleTagFrom(robot(2.7, 0.0), robot(2.7, 0.0));
        assertEquals(
                5.0,
                accepted(run(CAMERA.withMaxSingleTagDistance(6.0), far, STILL, DEFAULTS)).averageTagDistance(),
                EPS);

        // Off to the side counts too: tag 2 is 2 m ahead but 2.5 m away.
        VisionIOInputs aside =
                inputs(
                        singleTag(FRAME_TIME),
                        solved(2, see(ROBOT, TAG_2), see(ROBOT, TAG_2), 0.1));
        rejected(
                RejectReason.TOO_FAR, run(CAMERA.withMaxSingleTagDistance(2.2), aside, STILL, DEFAULTS));
    }

    /** Too far is the reason even when the heading does not match either. */
    @Test
    void aFarTagIsRejectedBeforeItsHeadingIsJudged() {
        Rejection rejection =
                rejected(
                        RejectReason.TOO_FAR,
                        run(singleTagFrom(robot(2.0, 30.0), robot(2.0, 50.0)), STILL));
        assertAt(robot(2.0, 30.0), rejection.pose());
    }

    /** The alternate solve, chosen by the heading, is held to the same camera's range. */
    @Test
    void theRangeLimitForTheAlternateSolveIsTheCamerasOwn() {
        VisionIOInputs inputs = singleTagFrom(robot(5.7, 40.0), robot(3.7, 0.0)); // 4 m away
        accepted(run(CAMERA.withMaxSingleTagDistance(4.5), inputs, STILL, DEFAULTS));
        rejected(
                RejectReason.TOO_FAR, run(CAMERA.withMaxSingleTagDistance(3.0), inputs, STILL, DEFAULTS));
        // The limit itself is still in range.
        Transform3d turned = see(robot(5.7, 40.0), TAG_1);
        Transform3d threeMeters =
                new Transform3d(new Translation3d(3.0, 0.0, 0.0), TAG_1.getRotation());
        accepted(
                run(
                        CAMERA.withMaxSingleTagDistance(3.0),
                        inputs(singleTag(FRAME_TIME), solved(1, turned, threeMeters, 0.1)),
                        STILL,
                        DEFAULTS));
    }

    @Test
    void theMultiTagLimitsAllowTheLimitItselfAndANegativeOneIsOff() {
        Transform3d twoMeters = new Transform3d(new Translation3d(2.0, 0.0, 0.0), TAG_1.getRotation());
        VisionIOInputs inputs = inputs(multiTag(ROBOT, FRAME_TIME, 0.5), used(0, 1, twoMeters));
        accepted(run(CAMERA, inputs, STILL, multiTagLimits(2.0, 0.5)));
        accepted(run(CAMERA, inputs, STILL, multiTagLimits(-1.0, -1.0)));
        rejected(RejectReason.MULTITAG_TOO_FAR, run(CAMERA, inputs, STILL, multiTagLimits(1.99, 0.5)));
        rejected(
                RejectReason.MULTITAG_REPROJECTION,
                run(CAMERA, inputs, STILL, multiTagLimits(2.0, 0.49)));
    }

    /** Vision takes HEADING_MISMATCH as evidence about the heading, so it must mean nothing else. */
    @Test
    void theFirstProblemIsTheOneReported() {
        Pose3d turned = robot(5.7, 90.0);
        TagObservation tag = used(0, 1, see(turned, TAG_1));
        VisionParams strict = multiTagLimits(0.1, 0.1);
        rejected(
                RejectReason.TOO_OLD,
                run(CAMERA, inputs(multiTag(turned, NOW - 1.0, 0.3), tag), STILL, strict));
        rejected(
                RejectReason.TOO_OLD,
                run(CAMERA, inputs(multiTag(turned, NOW - 1.0, 0.3)), STILL, strict));
        rejected(
                RejectReason.MULTITAG_TOO_FAR,
                run(CAMERA, inputs(multiTag(turned, FRAME_TIME, 0.3), tag), STILL, strict));
        rejected(
                RejectReason.TOO_OLD,
                run(
                        CAMERA.withMaxSingleTagDistance(1.0),
                        inputs(singleTag(NOW - 1.0), solved(1, see(ROBOT, TAG_1), null, 0.1)),
                        STILL,
                        DEFAULTS));
    }

    // Turning before a single-tag frame.

    /** A robot that turned at {@code rate} for an instant at {@code turnTime} only. */
    private static RobotHistory turnedAt(double turnTime, double rate) {
        return new RobotHistory() {
            @Override
            public Optional<Rotation2d> headingAt(double timestampSeconds) {
                return Optional.of(Rotation2d.ZERO);
            }

            @Override
            public double yawRateRadPerSec() {
                return 0.0;
            }

            @Override
            public double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
                return startSeconds <= turnTime && turnTime <= endSeconds ? rate : 0.0;
            }
        };
    }

    /** 0.3 s, written out, up to when the frame was taken and not after. */
    @Test
    void aFastTurnCountsForThreeTenthsOfASecondBeforeTheFrame() {
        VisionIOInputs frame = singleTagFrom(ROBOT, ROBOT);
        rejected(RejectReason.YAW_RATE, run(frame, turnedAt(FRAME_TIME - 0.29, 4.0)));
        rejected(RejectReason.YAW_RATE, run(frame, turnedAt(FRAME_TIME, 4.0)));
        accepted(run(frame, turnedAt(FRAME_TIME - 0.31, 4.0)));
        accepted(run(frame, turnedAt(FRAME_TIME + 0.02, 4.0)));
        accepted(run(frame, turnedAt(FRAME_TIME - 0.1, DEFAULTS.maxYawRateRadPerSec())));
    }

    @Test
    void withoutARateHistoryTheWindowIsTheSizeOfTheCurrentRate() {
        assertEquals(2.5, facing(t -> null, -2.5).maxAbsYawRateBetween(1.0, 2.0));
        assertEquals(2.5, facing(t -> null, 2.5).maxAbsYawRateBetween(1.0, 2.0));
    }

    // Which tags count.

    @Test
    void everyFrameIsJudgedByItsOwnTags() {
        Pose3d second = robot(5.2, 0.0);
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames =
                new FrameObservation[] {
                    multiTag(ROBOT, FRAME_TIME, 0.3),
                    singleTag(FRAME_TIME + 0.01),
                    multiTag(ROBOT, FRAME_TIME + 0.02, 0.3),
                    singleTag(FRAME_TIME + 0.03)
                };
        inputs.tags =
                new TagObservation[] {
                    used(0, 1, see(ROBOT, TAG_1)),
                    unused(1, 1, see(second, TAG_1)),
                    used(4, UNKNOWN, see(ROBOT, TAG_1)) // of no frame at all
                };
        Result result = run(inputs, STILL);

        assertEquals(2, result.accepted().size());
        Measurement first = result.accepted().get(0);
        assertEquals(1, first.tagCount(), "the second frame's tag is not the first's");
        assertEquals(2.0, first.averageTagDistance(), EPS);
        assertEquals(FRAME_TIME + 0.01, result.accepted().get(1).timestamp());
        assertAt(second, result.accepted().get(1).pose());

        assertEquals(2, result.rejected().size());
        for (Rejection empty : result.rejected()) {
            assertEquals(RejectReason.NO_TAGS, empty.reason());
        }
        assertEquals(FRAME_TIME + 0.02, result.rejected().get(0).timestamp());
        assertEquals(FRAME_TIME + 0.03, result.rejected().get(1).timestamp());
        assertNull(result.rejected().get(1).pose(), "a single-tag frame without a tag has no pose");
    }

    /** Trust and tag rules look at the tags the solve used, not at everything in view. */
    @Test
    void onlyTheTagsTheMultiTagSolveUsedCount() {
        Transform3d far = new Transform3d(new Translation3d(7.0, 0.0, 0.0), TAG_1.getRotation());
        Measurement measurement =
                accepted(
                        run(
                                inputs(
                                        multiTag(ROBOT, FRAME_TIME, 0.3),
                                        unused(0, UNKNOWN, far),
                                        used(0, 1, see(ROBOT, TAG_1)),
                                        used(0, 2, see(ROBOT, TAG_2))),
                                STILL));
        assertEquals(2, measurement.tagCount());
        assertEquals(2.25, measurement.averageTagDistance(), EPS, "mean of 2 and 2.5 m");
        assertEquals(0.02 * 2.25 * 2.25 / 2.0, measurement.stdDevXY(), EPS);
    }

    @Test
    void whenNoTagIsMarkedAsUsedEveryTagInViewCounts() {
        VisionIOInputs inputs =
                inputs(
                        multiTag(ROBOT, FRAME_TIME, 0.3),
                        unused(0, 1, see(ROBOT, TAG_1)),
                        unused(0, 2, see(ROBOT, TAG_2)));
        assertEquals(2, accepted(run(inputs, STILL)).tagCount());
    }

    @Test
    void oneBadTagSpoilsAMultiTagSolveWhereverItIsInTheList() {
        TagObservation good = used(0, 1, see(ROBOT, TAG_1));
        TagObservation bad = used(0, UNKNOWN, see(ROBOT, TAG_2));
        FrameObservation frame = multiTag(ROBOT, FRAME_TIME, 0.3);
        rejected(RejectReason.UNKNOWN_TAG, run(inputs(frame, good, bad), STILL));
        rejected(RejectReason.UNKNOWN_TAG, run(inputs(frame, bad, good), STILL));
    }

    @Test
    void aSingleTagPoseComesFromTheClearestUsableTag() {
        // Each tag's solve gives another robot position, so the pose says which tag was used.
        TagObservation clear = solved(1, see(robot(5.7, 0.0), TAG_1), null, 0.1);
        TagObservation unclear = solved(2, see(robot(5.5, 0.0), TAG_2), null, 0.3);
        TagObservation asClear = solved(2, see(robot(5.5, 0.0), TAG_2), null, 0.1);
        TagObservation unknown = solved(UNKNOWN, see(robot(5.3, 0.0), TAG_1), null, 0.0);
        FrameObservation frame = singleTag(FRAME_TIME);
        assertEquals(5.7, accepted(run(inputs(frame, unclear, clear), STILL)).pose().getX(), EPS);
        assertEquals(5.7, accepted(run(inputs(frame, clear, unclear), STILL)).pose().getX(), EPS);
        assertEquals(
                5.7,
                accepted(run(inputs(frame, unknown, unclear, clear, unknown), STILL)).pose().getX(),
                EPS,
                "a tag that is not on the field is passed over");
        assertEquals(
                5.7,
                accepted(run(inputs(frame, clear, asClear), STILL)).pose().getX(),
                EPS,
                "equally clear: the first one");
    }

    @Test
    void aSingleTagFrameWithNoUsableTagSaysWhy() {
        FrameObservation frame = singleTag(FRAME_TIME);
        Transform3d seen = see(ROBOT, TAG_1);
        Rejection unknown =
                rejected(
                        RejectReason.UNKNOWN_TAG,
                        run(inputs(frame, solved(UNKNOWN, seen, seen, 0.1)), STILL));
        assertNull(unknown.pose());
        assertEquals(FRAME_TIME, unknown.timestamp());
        Result notAllowed =
                new VisionProcessor(FIELD, Set.of(2))
                        .process(
                                CAMERA_INDEX,
                                CAMERA,
                                inputs(frame, solved(1, seen, seen, 0.1)),
                                STILL,
                                NOW,
                                DEFAULTS,
                                false);
        rejected(RejectReason.TAG_NOT_ALLOWED, notAllowed);
    }

    @Test
    void aTagInTheAllowedSetIsUsed() {
        Result result =
                new VisionProcessor(FIELD, Set.of(1))
                        .process(CAMERA_INDEX, CAMERA, multiTagFrom(ROBOT), STILL, NOW, DEFAULTS, false);
        accepted(result);
    }

    // Which of the two solves of a single tag counts.

    @Test
    void whenBothSolvesMatchTheHeadingEquallyTheBestOneIsKept() {
        assertAt(ROBOT, accepted(run(singleTagFrom(ROBOT, robot(5.5, 0.0)), STILL)).pose());
    }

    @Test
    void theAlternateSolveBringsItsOwnPositionAndDistance() {
        Pose3d alternate = robot(5.2, 2.0);
        Measurement measurement =
                accepted(run(singleTagFrom(robot(5.7, 40.0), alternate), STILL));
        assertAt(alternate, measurement.pose());
        double distance = see(alternate, TAG_1).getTranslation().getNorm();
        assertEquals(2.5, distance, 0.01);
        assertEquals(distance, measurement.averageTagDistance(), EPS);
        assertEquals(0.04 * distance * distance, measurement.stdDevXY(), EPS);
    }

    /** PhotonVision sends an empty transform when there is no second solution. */
    @Test
    void aMissingAlternateSolveIsNeverPicked() {
        // Facing 100 degrees: an empty solve, read as a pose, would face the tag's way (180) and win.
        for (Transform3d missing : new Transform3d[] {Transform3d.ZERO, null}) {
            Rejection rejection =
                    rejected(
                            RejectReason.HEADING_MISMATCH,
                            run(
                                    inputs(
                                            singleTag(FRAME_TIME),
                                            solved(1, see(ROBOT, TAG_1), missing, 0.1)),
                                    facing(100.0)));
            assertAt(ROBOT, rejection.pose());
        }
    }

    /** A tag right in front of the camera still has two real solutions. */
    @Test
    void anAlternateSolveCloseToTheCameraIsUsed() {
        Pose3d close = robot(7.4, 0.0); // the camera is 0.3 m from the tag
        assertAt(close, accepted(run(singleTagFrom(robot(7.4, 40.0), close), STILL)).pose());
    }

    @Test
    void whenNeitherSolveMatchesTheCloserOneIsReported() {
        Pose3d closer = robot(5.7, 30.0);
        Rejection rejection =
                rejected(
                        RejectReason.HEADING_MISMATCH,
                        run(singleTagFrom(robot(5.7, 50.0), closer), STILL));
        assertAt(closer, rejection.pose());
    }

    @Test
    void theChosenSolveMustBePossibleNotTheBestOne() {
        Pose3d flying = new Pose3d(5.7, 4.0, 1.0, Rotation3d.ZERO);
        Pose3d outside = new Pose3d(6.0, 8.6, 0.0, Rotation3d.ZERO);
        Pose3d tipped = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.2, 0.0));
        Pose3d turned = robot(5.7, 40.0);
        CameraConfig farSighted = CAMERA.withMaxSingleTagDistance(9.0);
        assertAt(
                flying,
                rejected(
                                RejectReason.Z_ERROR,
                                run(farSighted, singleTagFrom(turned, flying), STILL, DEFAULTS))
                        .pose());
        rejected(
                RejectReason.OUTSIDE_FIELD,
                run(farSighted, singleTagFrom(turned, outside), STILL, DEFAULTS));
        rejected(
                RejectReason.ROLL_PITCH,
                run(farSighted, singleTagFrom(turned, tipped), STILL, DEFAULTS));
        // The other way around: the best solve is impossible, and is not the one used.
        Pose3d flyingTurned = new Pose3d(5.7, 4.0, 1.0, turned.getRotation());
        assertAt(
                ROBOT,
                accepted(run(farSighted, singleTagFrom(flyingTurned, ROBOT), STILL, DEFAULTS)).pose());
    }

    // What a pose says about itself.

    @Test
    void aMultiTagMeasurementCarriesItsSource() {
        Measurement measurement = accepted(run(multiTagFrom(ROBOT), STILL));
        assertAt(ROBOT, measurement.pose());
        assertEquals(CAMERA_INDEX, measurement.cameraIndex());
        assertEquals(FRAME_TIME, measurement.timestamp());
        assertEquals(1, measurement.tagCount());
        assertEquals(2.0, measurement.averageTagDistance(), EPS);
        assertEquals(0.08, measurement.stdDevXY(), EPS, "0.02 * 2^2");
        assertEquals(0.08, measurement.stdDevs().get(0, 0), EPS);
        assertEquals(0.08, measurement.stdDevs().get(1, 0), EPS);
        assertEquals(Double.POSITIVE_INFINITY, measurement.stdDevs().get(2, 0));
    }

    @Test
    void aSingleTagMeasurementCarriesItsSourceAndCountsOneTag() {
        // Tag 2 is in view as well, but only the clearest tag is behind the pose.
        VisionIOInputs inputs =
                inputs(
                        singleTag(FRAME_TIME),
                        solved(1, see(ROBOT, TAG_1), null, 0.1),
                        solved(2, see(ROBOT, TAG_2), null, 0.2));
        Measurement measurement = accepted(run(inputs, STILL));
        assertEquals(CAMERA_INDEX, measurement.cameraIndex());
        assertEquals(FRAME_TIME, measurement.timestamp());
        assertEquals(1, measurement.tagCount());
        assertEquals(2.0, measurement.averageTagDistance(), EPS);
        assertEquals(0.16, measurement.stdDevXY(), EPS, "0.04 * 2^2");
        assertEquals(SourceType.SINGLE_TAG, measurement.type());
    }

    /** For every reason, with the time of the frame, which is not the time it is processed. */
    @Test
    void aRejectionCarriesItsSourceAndThePoseWhenThereIsOne() {
        FrameObservation single = singleTag(FRAME_TIME);
        Pose3d turned = robot(5.7, 40.0);
        Pose3d far = robot(2.0, 0.0);
        Pose3d flying = new Pose3d(5.7, 4.0, 1.0, Rotation3d.ZERO);
        Transform3d seen = see(ROBOT, TAG_1);
        assertSource(RejectReason.HEADING_MISMATCH, turned, multiTagFrom(turned), STILL);
        assertSource(RejectReason.NO_TAGS, null, inputs(single), STILL);
        assertSource(
                RejectReason.UNKNOWN_TAG, null, inputs(single, solved(UNKNOWN, seen, seen, 0.1)), STILL);
        assertSource(RejectReason.TOO_FAR, far, singleTagFrom(far, far), STILL);
        assertSource(RejectReason.HEADING_MISMATCH, turned, singleTagFrom(turned, turned), STILL);
        assertSource(
                RejectReason.AMBIGUOUS,
                ROBOT,
                inputs(single, solved(1, seen, seen, 0.5)),
                facing(t -> null, 0.0));
        assertSource(RejectReason.TOO_FAR, far, singleTagFrom(turned, far), STILL);
        assertSource(RejectReason.Z_ERROR, flying, singleTagFrom(flying, flying), STILL);
        assertSource(RejectReason.Z_ERROR, flying, megatag2(flying, FRAME_TIME), STILL);
    }

    private static void assertSource(
            RejectReason reason, Pose3d pose, VisionIOInputs inputs, RobotHistory robot) {
        Rejection rejection = rejected(reason, run(inputs, robot));
        assertEquals(CAMERA_INDEX, rejection.cameraIndex(), reason.name());
        assertEquals(FRAME_TIME, rejection.timestamp(), reason.name());
        if (pose == null) {
            assertNull(rejection.pose(), reason.name());
        } else {
            assertAt(pose, rejection.pose());
        }
    }

    /** A perfect solve has no reprojection error at all, and is still a multi-tag solve. */
    @Test
    void aMultiTagSolveIsOneEvenWithNoReprojectionError() {
        VisionIOInputs perfect =
                inputs(multiTag(ROBOT, NOW - 1.0, 0.0), used(0, 1, see(ROBOT, TAG_1)));
        assertTrue(rejected(RejectReason.TOO_OLD, run(perfect, STILL)).multiTag());
    }

    @Test
    void aCameraThatIsTrustedLessGivesALargerStdDev() {
        CameraConfig worse = CAMERA.withStdDevFactor(2.0);
        assertEquals(0.16, accepted(run(worse, multiTagFrom(ROBOT), STILL, DEFAULTS)).stdDevXY(), EPS);
        assertEquals(
                0.32,
                accepted(run(worse, singleTagFrom(ROBOT, ROBOT), STILL, DEFAULTS)).stdDevXY(),
                EPS);
        assertEquals(
                0.36,
                accepted(run(worse, megatag2(ROBOT, FRAME_TIME), STILL, DEFAULTS)).stdDevXY(),
                EPS);
    }

    @Test
    void theStdDevFloorIsTheOneInTheSettings() {
        VisionParams d = DEFAULTS;
        for (double floor : new double[] {0.01, 0.5}) {
            VisionParams params =
                    new VisionParams(
                            0.02, 0.04, 0.01, 0.02, 0.17, 0.5, 0.25, 0.17, 0.3, 3.0, 0.2, floor);
            assertEquals(floor, VisionProcessor.stdDevXY(0.02, 0.1, 1, CAMERA, params), EPS);
        }
        // No tag count: as one tag, not infinite and not zero.
        assertEquals(0.18, VisionProcessor.stdDevXY(0.02, 3.0, 0, CAMERA, d), EPS);
    }

    @Test
    void precisionModeNeedsBothTheCommandAndTheCamera() {
        for (boolean asked : new boolean[] {false, true}) {
            for (boolean allowed : new boolean[] {false, true}) {
                Measurement measurement =
                        accepted(
                                new VisionProcessor(FIELD, Set.of())
                                        .process(
                                                CAMERA_INDEX,
                                                CAMERA.withAllowConstrained(allowed),
                                                singleTagFrom(ROBOT, ROBOT),
                                                STILL,
                                                NOW,
                                                DEFAULTS,
                                                asked));
                boolean precise = asked && allowed;
                assertEquals(
                        precise ? SourceType.PRECISE_SINGLE_TAG : SourceType.SINGLE_TAG,
                        measurement.type());
                assertEquals(precise ? 0.04 : 0.16, measurement.stdDevXY(), EPS, "0.01 or 0.04, times 2^2");
            }
        }
    }

    @Test
    void aCameraForTagsAndObjectsIsUsedForPose() {
        accepted(run(CAMERA.withRole(CameraConfig.Role.BOTH), multiTagFrom(ROBOT), STILL, DEFAULTS));
    }

    // Poses the camera solved itself (Limelight).

    @Test
    void aMegatag2MeasurementCarriesItsSource() {
        VisionParams own =
                new VisionParams(1.0, 1.0, 1.0, 0.05, 0.17, 0.5, 0.25, 0.17, 0.3, 3.0, 0.2, 0.03);
        Measurement measurement =
                accepted(
                        run(
                                CAMERA,
                                megatag(RobotPoseType.MEGATAG_2, ROBOT, FRAME_TIME, 2, 0, 1, 2),
                                STILL,
                                own));
        assertAt(ROBOT, measurement.pose());
        assertEquals(CAMERA_INDEX, measurement.cameraIndex());
        assertEquals(FRAME_TIME, measurement.timestamp());
        assertEquals(2, measurement.tagCount());
        assertEquals(3.0, measurement.averageTagDistance(), EPS);
        assertEquals(0.05 * 9.0 / 2.0, measurement.stdDevXY(), EPS);
    }

    /** The tag IDs of every pose are in one list: each pose has its own stretch of it. */
    @Test
    void aMegatag2PoseIsJudgedByItsOwnTags() {
        // The pose's tags are the two in the middle.
        accepted(
                run(
                        megatag(
                                RobotPoseType.MEGATAG_2, ROBOT, FRAME_TIME, 2, 1, UNKNOWN, 1, 2, UNKNOWN),
                        STILL));
        Rejection second =
                rejected(
                        RejectReason.UNKNOWN_TAG,
                        run(
                                megatag(RobotPoseType.MEGATAG_2, ROBOT, FRAME_TIME, 2, 1, 1, 1, UNKNOWN),
                                STILL));
        assertAt(ROBOT, second.pose());
    }

    @Test
    void framesAndPosesInOneReadingAreBothUsed() {
        VisionIOInputs both = megatag2(ROBOT, FRAME_TIME);
        both.frames = multiTagFrom(ROBOT).frames;
        both.tags = multiTagFrom(ROBOT).tags;
        assertEquals(
                List.of(SourceType.MULTI_TAG, SourceType.MEGATAG_2),
                run(both, STILL).accepted().stream().map(Measurement::type).toList());
    }

    /** A pose with fewer tag IDs than it counts, as from a damaged log, must not stop the code. */
    @Test
    void aMegatag2PoseWithTooFewTagIdsDoesNotFail() {
        assertEquals(
                3,
                accepted(run(megatag(RobotPoseType.MEGATAG_2, ROBOT, FRAME_TIME, 3, 0, 1, 2), STILL))
                        .tagCount());
    }

    @Test
    void aMegatagPoseWithoutTagsHasNoPose() {
        Pose3d placeholder = Pose3d.ZERO; // what a Limelight sends when it sees nothing
        assertNull(
                rejected(
                                RejectReason.NO_TAGS,
                                run(
                                        megatag(RobotPoseType.MEGATAG_2, placeholder, FRAME_TIME, 0, 0),
                                        STILL))
                        .pose());
        assertNull(
                rejected(
                                RejectReason.MEGATAG1_LOG_ONLY,
                                run(
                                        megatag(RobotPoseType.MEGATAG_1, placeholder, FRAME_TIME, 0, 0),
                                        STILL))
                        .pose());
        assertAt(
                ROBOT,
                rejected(
                                RejectReason.MEGATAG1_LOG_ONLY,
                                run(
                                        megatag(RobotPoseType.MEGATAG_1, ROBOT, FRAME_TIME, 1, 0, 1),
                                        STILL))
                        .pose());
    }
}
