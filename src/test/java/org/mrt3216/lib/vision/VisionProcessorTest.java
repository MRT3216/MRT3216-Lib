// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.RateHistory;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.mrt3216.lib.vision.VisionProcessor.RejectReason;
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

class VisionProcessorTest {
    private static final double NOW = 10.0;
    private static final double EPS = 1e-6;

    /** Tag 1 at x = 8 m facing back toward lower x. */
    private static final Pose3d TAG_1 = new Pose3d(8.0, 4.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI));

    private static final Field FIELD =
            new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", List.of(new FieldTag(1, TAG_1)));

    /** Camera 0.3 m forward and 0.2 m up, level, facing forward. */
    private static final Transform3d ROBOT_TO_CAMERA =
            new Transform3d(new Translation3d(0.3, 0.0, 0.2), Rotation3d.ZERO);

    private static final CameraConfig CAMERA = new CameraConfig("Test", ROBOT_TO_CAMERA);

    /** The robot's true pose: 2.3 m from the tag's x, facing it. */
    private static final Pose3d ROBOT = new Pose3d(5.7, 4.0, 0.0, Rotation3d.ZERO);

    private static RobotHistory history(Rotation2d heading, double yawRate) {
        return new RobotHistory() {
            @Override
            public Optional<Rotation2d> headingAt(double timestampSeconds) {
                return Optional.ofNullable(heading);
            }

            @Override
            public double yawRateRadPerSec() {
                return yawRate;
            }
        };
    }

    private static final RobotHistory STILL_FACING_TAG = history(Rotation2d.ZERO, 0.0);

    /** What the camera would measure from a given robot pose. */
    private static Transform3d cameraToTag(Pose3d robot) {
        Pose3d camera = robot.transformBy(ROBOT_TO_CAMERA);
        return new Transform3d(camera, TAG_1);
    }

    private static Transform3d fieldToCamera(Pose3d robot) {
        Pose3d camera = robot.transformBy(ROBOT_TO_CAMERA);
        return new Transform3d(camera.getTranslation(), camera.getRotation());
    }

    private static VisionIOInputs multiTagFrame(Pose3d robot, double timestamp) {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames =
                new FrameObservation[] {new FrameObservation(timestamp, true, fieldToCamera(robot), 0.3)};
        inputs.tags =
                new TagObservation[] {
                    new TagObservation(0, 1, cameraToTag(robot), cameraToTag(robot), 0.1, true)
                };
        return inputs;
    }

    private static VisionIOInputs singleTagFrame(Transform3d best, Transform3d alt, double ambiguity) {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames =
                new FrameObservation[] {new FrameObservation(NOW - 0.05, false, Transform3d.ZERO, 0.0)};
        inputs.tags = new TagObservation[] {new TagObservation(0, 1, best, alt, ambiguity, false)};
        return inputs;
    }

    private static Result process(VisionIOInputs inputs, RobotHistory robot) {
        return new VisionProcessor(FIELD, Set.of())
                .process(0, CAMERA, inputs, robot, NOW, VisionParams.defaults(), false);
    }

    private static void assertRejected(Result result, RejectReason reason) {
        assertEquals(0, result.accepted().size(), "expected no accepted poses");
        assertEquals(1, result.rejected().size());
        assertEquals(reason, result.rejected().get(0).reason());
    }

    @Test
    void multiTagRecoversRobotPoseAndScalesTrustWithDistance() {
        Result result = process(multiTagFrame(ROBOT, NOW - 0.05), STILL_FACING_TAG);

        assertEquals(1, result.accepted().size());
        var measurement = result.accepted().get(0);
        assertEquals(ROBOT.getX(), measurement.pose().getX(), EPS);
        assertEquals(ROBOT.getY(), measurement.pose().getY(), EPS);
        assertEquals(SourceType.MULTI_TAG, measurement.type());

        double distance = cameraToTag(ROBOT).getTranslation().getNorm();
        assertEquals(0.02 * distance * distance, measurement.stdDevXY(), EPS);
        assertEquals(Double.POSITIVE_INFINITY, measurement.stdDevs().get(2, 0));
    }

    /** Defaults with the two multi-tag limits set (0 means off). */
    private static VisionParams limits(double maxDistanceMeters, double maxReprojectionError) {
        VisionParams d = VisionParams.defaults();
        return new VisionParams(
                d.kMultiTag(),
                d.kSingleTag(),
                d.kPrecise(),
                d.kMegatag2(),
                d.maxHeadingErrorRad(),
                d.fieldMarginMeters(),
                d.maxZMeters(),
                d.maxRollPitchRad(),
                d.maxAgeSecs(),
                d.maxYawRateRadPerSec(),
                d.maxAmbiguityWithoutHeading(),
                d.minStdDevMeters(),
                maxDistanceMeters,
                maxReprojectionError);
    }

    private static Result processMultiTag(VisionParams params) {
        return new VisionProcessor(FIELD, Set.of())
                .process(0, CAMERA, multiTagFrame(ROBOT, NOW - 0.05), STILL_FACING_TAG, NOW, params, false);
    }

    @Test
    void multiTagLimitsAreOffByDefault() {
        VisionParams d = VisionParams.defaults();
        assertEquals(0.0, d.maxMultiTagDistanceMeters());
        assertEquals(0.0, d.maxMultiTagReprojectionError());
        // The test frame is about 2.3 m from the tag with a 0.3 px error: accepted with no limits.
        assertEquals(1, processMultiTag(d).accepted().size());
    }

    @Test
    void multiTagBeyondTheDistanceLimitIsRejected() {
        double distance = cameraToTag(ROBOT).getTranslation().getNorm();
        assertRejected(processMultiTag(limits(distance - 0.1, 0.0)), RejectReason.MULTITAG_TOO_FAR);
        assertEquals(1, processMultiTag(limits(distance + 0.1, 0.0)).accepted().size());
    }

    @Test
    void multiTagAboveTheReprojectionLimitIsRejected() {
        assertRejected(processMultiTag(limits(0.0, 0.2)), RejectReason.MULTITAG_REPROJECTION);
        assertEquals(1, processMultiTag(limits(0.0, 0.5)).accepted().size());
    }

    @Test
    void multiTagLimitsDoNotAffectSingleTagFrames() {
        // Single-tag has its own distance limit on the camera; these limits are multi-tag only.
        Transform3d best = cameraToTag(ROBOT);
        Result result =
                new VisionProcessor(FIELD, Set.of())
                        .process(
                                0,
                                CAMERA,
                                singleTagFrame(best, best, 0.0),
                                STILL_FACING_TAG,
                                NOW,
                                limits(0.01, 0.01),
                                false);
        assertEquals(1, result.accepted().size());
    }

    @Test
    void reprojectionErrorIsCarriedOnAcceptedAndRejectedMultiTagFrames() {
        assertEquals(0.3, processMultiTag(VisionParams.defaults()).accepted().get(0).reprojectionError(), EPS);
        Result rejected = processMultiTag(limits(0.0, 0.2));
        assertEquals(0.3, rejected.rejected().get(0).reprojectionError(), EPS);
    }

    @Test
    void singleTagMeasurementsHaveNoReprojectionError() {
        Transform3d best = cameraToTag(ROBOT);
        Result result = process(singleTagFrame(best, best, 0.0), STILL_FACING_TAG);
        assertTrue(Double.isNaN(result.accepted().get(0).reprojectionError()));
    }

    @Test
    void singleTagPicksTheSolutionThatMatchesTheGyro() {
        // The "best" solve is the mirror image: it puts the robot turned 30 degrees.
        Pose3d wrong = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(30.0)));
        Result result = process(singleTagFrame(cameraToTag(wrong), cameraToTag(ROBOT), 0.4), STILL_FACING_TAG);

        assertEquals(1, result.accepted().size());
        var measurement = result.accepted().get(0);
        assertEquals(0.0, measurement.pose().getRotation().getZ(), EPS);
        assertEquals(SourceType.SINGLE_TAG, measurement.type());
        double distance = cameraToTag(ROBOT).getTranslation().getNorm();
        assertEquals(0.04 * distance * distance, measurement.stdDevXY(), EPS);
    }

    @Test
    void singleTagRejectedWhenNeitherSolutionMatchesTheGyro() {
        Pose3d turned = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(30.0)));
        Result result = process(singleTagFrame(cameraToTag(turned), cameraToTag(turned), 0.1), STILL_FACING_TAG);
        assertRejected(result, RejectReason.HEADING_MISMATCH);
    }

    /** Unless told otherwise, the robot's heading is trusted over a multi-tag solve. */
    @Test
    void multiTagFacingTheWrongWayIsRejectedByDefault() {
        Pose3d turned = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(40.0)));
        assertRejected(
                process(multiTagFrame(turned, NOW - 0.05), STILL_FACING_TAG),
                RejectReason.HEADING_MISMATCH);
    }

    @Test
    void singleTagWithoutHeadingHistoryNeedsLowAmbiguity() {
        RobotHistory noHistory = history(null, 0.0);
        assertRejected(
                process(singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.5), noHistory),
                RejectReason.AMBIGUOUS);
        assertEquals(
                1,
                process(singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.05), noHistory)
                        .accepted()
                        .size());
    }

    @Test
    void singleTagBeyondCameraRangeIsRejected() {
        Pose3d far = new Pose3d(2.0, 4.0, 0.0, Rotation3d.ZERO);
        Result result = process(singleTagFrame(cameraToTag(far), cameraToTag(far), 0.1), STILL_FACING_TAG);
        assertRejected(result, RejectReason.TOO_FAR);
    }

    @Test
    void precisionModeTightensSingleTagTrustOnAllowedCameras() {
        CameraConfig precise = CAMERA.withAllowConstrained(true);
        Result result =
                new VisionProcessor(FIELD, Set.of())
                        .process(
                                0,
                                precise,
                                singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.1),
                                STILL_FACING_TAG,
                                NOW,
                                VisionParams.defaults(),
                                true);
        assertEquals(SourceType.PRECISE_SINGLE_TAG, result.accepted().get(0).type());
    }

    @Test
    void staleAndFutureFramesAreRejected() {
        assertRejected(process(multiTagFrame(ROBOT, NOW - 1.0), STILL_FACING_TAG), RejectReason.TOO_OLD);
        assertRejected(
                process(multiTagFrame(ROBOT, NOW + 1.0), STILL_FACING_TAG), RejectReason.FUTURE_TIMESTAMP);
    }

    @Test
    void fastTurnsAreRejected() {
        assertRejected(
                process(multiTagFrame(ROBOT, NOW - 0.05), history(Rotation2d.ZERO, 5.0)),
                RejectReason.YAW_RATE);
    }

    /**
     * Facing the tag, still now, but turned at 4 rad/s (over the 3 rad/s limit) until {@code
     * turnEnd}. Samples every 20 ms, as SwerveDrive records them.
     */
    private static RobotHistory stoppedTurning(double turnEnd) {
        RateHistory rates = new RateHistory(1.0);
        for (int i = 0; i <= 50; i++) {
            double t = NOW - 1.0 + 0.02 * i;
            rates.add(t, t < turnEnd ? 4.0 : 0.0);
        }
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
            public double maxAbsYawRateBetween(double start, double end) {
                return rates.maxAbsBetween(start, end).orElse(0.0);
            }
        };
    }

    @Test
    void singleTagFrameJustAfterAFastTurnIsRejected() {
        // Frame at NOW - 0.05; the turn ended 0.1 s before it, inside the 0.3 s window.
        RobotHistory robot = stoppedTurning(NOW - 0.15);
        assertRejected(
                process(singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.1), robot),
                RejectReason.YAW_RATE);
    }

    @Test
    void singleTagFrameWellAfterAFastTurnIsAccepted() {
        // The turn ended 0.5 s before the frame.
        RobotHistory robot = stoppedTurning(NOW - 0.55);
        Result result = process(singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.1), robot);
        assertEquals(1, result.accepted().size());
    }

    @Test
    void multiTagFrameJustAfterAFastTurnKeepsTheInstantCheckOnly() {
        RobotHistory robot = stoppedTurning(NOW - 0.15);
        Result result = process(multiTagFrame(ROBOT, NOW - 0.05), robot);
        assertEquals(1, result.accepted().size());
    }

    @Test
    void withoutAHistoryTheWindowFallsBackToTheCurrentRate() {
        // The default window is the current rate, so a slow current turn passes and a fast one fails.
        assertEquals(
                1,
                process(singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.1), history(Rotation2d.ZERO, 1.0))
                        .accepted()
                        .size());
        assertRejected(
                process(singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.1), history(Rotation2d.ZERO, -5.0)),
                RejectReason.YAW_RATE);
    }

    @Test
    void impossiblePosesAreRejected() {
        Pose3d offField = new Pose3d(-2.0, 4.0, 0.0, Rotation3d.ZERO);
        assertRejected(process(multiTagFrame(offField, NOW - 0.05), STILL_FACING_TAG), RejectReason.OUTSIDE_FIELD);

        Pose3d flying = new Pose3d(5.7, 4.0, 1.0, Rotation3d.ZERO);
        assertRejected(process(multiTagFrame(flying, NOW - 0.05), STILL_FACING_TAG), RejectReason.Z_ERROR);

        Pose3d tipped = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, Math.toRadians(20.0), 0.0));
        assertRejected(process(multiTagFrame(tipped, NOW - 0.05), STILL_FACING_TAG), RejectReason.ROLL_PITCH);
    }

    /** Each edge of the 16 by 8 m test field, from both sides of the margin. */
    @Test
    void aPoseMayBeOutsideTheFieldByTheMarginOnly() {
        double margin = VisionParams.defaults().fieldMarginMeters();
        assertTrue(margin > 0.05);
        for (double past : new double[] {margin - 0.01, margin + 0.01}) {
            double[][] spots = {{-past, 4.0}, {16.0 + past, 4.0}, {8.0, -past}, {8.0, 8.0 + past}};
            for (double[] spot : spots) {
                Pose3d pose = new Pose3d(spot[0], spot[1], 0.0, Rotation3d.ZERO);
                Result result = process(multiTagFrame(pose, NOW - 0.05), STILL_FACING_TAG);
                assertEquals(
                        past > margin,
                        result.rejected().stream()
                                .anyMatch(rejection -> rejection.reason() == RejectReason.OUTSIDE_FIELD),
                        spot[0] + ", " + spot[1]);
                // Inside the margin it is used, not refused for some other reason.
                assertEquals(past > margin ? 0 : 1, result.accepted().size(), spot[0] + ", " + spot[1]);
            }
        }
    }

    @Test
    void tagsOutsideTheAllowedSetAreRejected() {
        Result result =
                new VisionProcessor(FIELD, Set.of(2))
                        .process(
                                0,
                                CAMERA,
                                multiTagFrame(ROBOT, NOW - 0.05),
                                STILL_FACING_TAG,
                                NOW,
                                VisionParams.defaults(),
                                false);
        assertRejected(result, RejectReason.TAG_NOT_ALLOWED);
    }

    @Test
    void megatag1IsLogOnlyAndMegatag2IsFused() {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.robotPoses =
                new RobotPoseObservation[] {
                    new RobotPoseObservation(NOW - 0.05, ROBOT, 1, 2.0, RobotPoseType.MEGATAG_1, 0),
                    new RobotPoseObservation(NOW - 0.05, ROBOT, 1, 2.0, RobotPoseType.MEGATAG_2, 1)
                };
        inputs.robotPoseTagIds = new int[] {1, 1};

        Result result = process(inputs, STILL_FACING_TAG);
        assertEquals(1, result.accepted().size());
        assertEquals(SourceType.MEGATAG_2, result.accepted().get(0).type());
        assertEquals(0.02 * 4.0, result.accepted().get(0).stdDevXY(), EPS);
        assertEquals(RejectReason.MEGATAG1_LOG_ONLY, result.rejected().get(0).reason());
    }

    @Test
    void closeTagsNeverClaimBetterThanTheStdDevFloor() {
        // 0.5 m from the tag: k * d^2 would be about 5 mm.
        Pose3d close = new Pose3d(7.2, 4.0, 0.0, Rotation3d.ZERO);
        Result result = process(multiTagFrame(close, NOW - 0.05), STILL_FACING_TAG);

        assertEquals(1, result.accepted().size());
        assertEquals(VisionParams.defaults().minStdDevMeters(), result.accepted().get(0).stdDevXY(), EPS);
    }

    @Test
    void stdDevFloorAlsoCoversAMissingDistance() {
        assertEquals(
                VisionParams.defaults().minStdDevMeters(),
                VisionProcessor.stdDevXY(0.02, 0.0, 1, CAMERA, VisionParams.defaults()),
                EPS);
        assertEquals(
                0.02 * 9.0 / 2.0,
                VisionProcessor.stdDevXY(0.02, 3.0, 2, CAMERA, VisionParams.defaults()),
                EPS);
    }

    @Test
    void objectCamerasAreIgnored() {
        Result result =
                new VisionProcessor(FIELD, Set.of())
                        .process(
                                0,
                                CAMERA.withRole(CameraConfig.Role.OBJECT),
                                multiTagFrame(ROBOT, NOW - 0.05),
                                STILL_FACING_TAG,
                                NOW,
                                VisionParams.defaults(),
                                false);
        assertTrue(result.accepted().isEmpty() && result.rejected().isEmpty());
    }

    /** Values that are neither above nor below any limit, or beyond every one. */
    private static final double[] NOT_FINITE = {
        Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
    };

    private static VisionIOInputs megatag2(double timestamp, Pose3d pose, double averageDistance) {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.robotPoses =
                new RobotPoseObservation[] {
                    new RobotPoseObservation(
                            timestamp, pose, 1, averageDistance, RobotPoseType.MEGATAG_2, 0)
                };
        inputs.robotPoseTagIds = new int[] {1};
        return inputs;
    }

    @Test
    void aTimestampThatIsNotARealNumberIsRejected() {
        for (double bad : NOT_FINITE) {
            assertRejected(process(multiTagFrame(ROBOT, bad), STILL_FACING_TAG), RejectReason.NOT_FINITE);
            assertRejected(
                    process(megatag2(bad, ROBOT, 2.0), STILL_FACING_TAG), RejectReason.NOT_FINITE);
            VisionIOInputs single = singleTagFrame(cameraToTag(ROBOT), cameraToTag(ROBOT), 0.1);
            single.frames =
                    new FrameObservation[] {new FrameObservation(bad, false, Transform3d.ZERO, 0.0)};
            assertRejected(process(single, STILL_FACING_TAG), RejectReason.NOT_FINITE);
        }
    }

    @Test
    void aPoseWithANumberThatIsNotRealIsRejected() {
        for (double bad : NOT_FINITE) {
            List<Pose3d> poses =
                    List.of(
                            new Pose3d(bad, 4.0, 0.0, Rotation3d.ZERO),
                            new Pose3d(5.7, bad, 0.0, Rotation3d.ZERO),
                            new Pose3d(5.7, 4.0, bad, Rotation3d.ZERO),
                            new Pose3d(5.7, 4.0, 0.0, new Rotation3d(bad, 0.0, 0.0)),
                            new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, bad, 0.0)),
                            new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, bad)));
            for (Pose3d pose : poses) {
                assertRejected(
                        process(megatag2(NOW - 0.05, pose, 2.0), STILL_FACING_TAG),
                        RejectReason.NOT_FINITE);
                VisionIOInputs multi = multiTagFrame(ROBOT, NOW - 0.05);
                multi.frames =
                        new FrameObservation[] {
                            new FrameObservation(
                                    NOW - 0.05,
                                    true,
                                    new Transform3d(pose.getTranslation(), pose.getRotation()),
                                    0.3)
                        };
                assertRejected(process(multi, STILL_FACING_TAG), RejectReason.NOT_FINITE);
            }
        }
    }

    @Test
    void aTagDistanceThatIsNotARealNumberIsRejected() {
        for (double bad : NOT_FINITE) {
            assertRejected(
                    process(megatag2(NOW - 0.05, ROBOT, bad), STILL_FACING_TAG),
                    RejectReason.NOT_FINITE);

            Transform3d badTag = new Transform3d(new Translation3d(bad, 0.0, 0.0), Rotation3d.ZERO);
            assertRejected(
                    process(singleTagFrame(badTag, badTag, 0.1), STILL_FACING_TAG),
                    RejectReason.NOT_FINITE);

            VisionIOInputs multi = multiTagFrame(ROBOT, NOW - 0.05);
            multi.tags = new TagObservation[] {new TagObservation(0, 1, badTag, badTag, 0.1, true)};
            assertRejected(process(multi, STILL_FACING_TAG), RejectReason.NOT_FINITE);
        }
    }

    @Test
    void anAlternateSolveThatIsNotARealNumberIsRejected() {
        // The best solve is good but faces the wrong way, so the gyro picks the alternate.
        Pose3d turned = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(30.0)));
        Transform3d good = cameraToTag(ROBOT);
        assertEquals(
                1,
                process(singleTagFrame(cameraToTag(turned), good, 0.4), STILL_FACING_TAG).accepted().size(),
                "with real numbers the alternate is used");
        for (double bad : NOT_FINITE) {
            for (Translation3d translation :
                    List.of(
                            new Translation3d(bad, good.getY(), good.getZ()),
                            new Translation3d(good.getX(), bad, good.getZ()),
                            new Translation3d(good.getX(), good.getY(), bad))) {
                Transform3d alternate = new Transform3d(translation, good.getRotation());
                assertRejected(
                        process(singleTagFrame(cameraToTag(turned), alternate, 0.4), STILL_FACING_TAG),
                        RejectReason.NOT_FINITE);
            }
        }
    }

    /** Every number is real, but the distance squared is beyond the largest one a double can hold. */
    @Test
    void anAlternateSolveWhoseDistanceOverflowsIsRejected() {
        Pose3d turned = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(30.0)));
        Transform3d alternate =
                new Transform3d(new Translation3d(1e200, 0.0, 0.0), cameraToTag(ROBOT).getRotation());
        assertTrue(Double.isInfinite(alternate.getTranslation().getNorm()));

        Result result =
                process(singleTagFrame(cameraToTag(turned), alternate, 0.4), STILL_FACING_TAG);

        assertRejected(result, RejectReason.NOT_FINITE);
        Pose3d chosen = result.rejected().get(0).pose();
        assertTrue(
                Double.isFinite(chosen.getX())
                        && Double.isFinite(chosen.getY())
                        && Double.isFinite(chosen.getZ()),
                "only the distance is bad, not the position");
    }

    @Test
    void aSingleTagRotationThatIsNotARealNumberIsRejected() {
        Transform3d good = cameraToTag(ROBOT);
        for (double bad : NOT_FINITE) {
            for (Rotation3d rotation :
                    List.of(
                            new Rotation3d(bad, 0.0, 0.0),
                            new Rotation3d(0.0, bad, 0.0),
                            new Rotation3d(0.0, 0.0, bad))) {
                Transform3d turned = new Transform3d(good.getTranslation(), rotation);
                assertTrue(turned.getTranslation().getNorm() < CAMERA.maxSingleTagDistanceMeters());
                assertRejected(
                        process(singleTagFrame(turned, turned, 0.1), STILL_FACING_TAG),
                        RejectReason.NOT_FINITE);
            }
        }
    }

    /** The other solve may look fine, but a camera that sends half a reading is not believed. */
    @Test
    void aBestSolveThatIsNotARealNumberIsRejectedEvenWithAGoodAlternate() {
        Transform3d good = cameraToTag(ROBOT);
        Pose3d turned = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(30.0)));
        for (double bad : NOT_FINITE) {
            Transform3d best =
                    new Transform3d(
                            new Translation3d(bad, 0.0, 0.0), cameraToTag(turned).getRotation());
            assertRejected(
                    process(singleTagFrame(best, good, 0.1), STILL_FACING_TAG), RejectReason.NOT_FINITE);
        }
    }

    @Test
    void theRangeLimitAlsoAppliesToTheAlternateSolve() {
        // The best solve is in range but faces the wrong way; the alternate matches the gyro from
        // beyond the camera's range.
        Pose3d nearTurned = new Pose3d(5.7, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(30.0)));
        Pose3d far = new Pose3d(2.0, 4.0, 0.0, Rotation3d.ZERO);
        double limit = CAMERA.maxSingleTagDistanceMeters();
        assertTrue(cameraToTag(nearTurned).getTranslation().getNorm() < limit);
        assertTrue(cameraToTag(far).getTranslation().getNorm() > limit);
        assertRejected(
                process(singleTagFrame(cameraToTag(nearTurned), cameraToTag(far), 0.4), STILL_FACING_TAG),
                RejectReason.TOO_FAR);
    }
}
