// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.mrt3216.lib.vision.VisionProcessor.RejectReason;
import org.mrt3216.lib.vision.VisionProcessor.Rejection;
import org.mrt3216.lib.vision.VisionProcessor.Result;
import org.mrt3216.lib.vision.VisionProcessor.RobotHistory;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/** An ambiguity or a trust value that is not a usable number never reaches the pose estimator. */
class VisionBadNumbersTest {
    private static final double NOW = 10.0;
    private static final double FRAME_TIME = NOW - 0.05;
    private static final double NAN = Double.NaN;
    private static final double INFINITE = Double.POSITIVE_INFINITY;

    private static final Pose3d TAG_1 = new Pose3d(8.0, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.PI));
    private static final Pose3d TAG_2 = new Pose3d(8.0, 5.5, 0.0, new Rotation3d(0.0, 0.0, Math.PI));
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

    /** At the robot's center, so a camera pose is a robot pose. */
    private static final CameraConfig CAMERA = new CameraConfig("Test", Transform3d.ZERO);

    private static final VisionParams DEFAULTS = VisionParams.defaults();

    /** 2 m from tag 1. */
    private static final Pose3d ROBOT = at(6.0, 0.0);

    /** Where tag 2 alone says the robot is: elsewhere, to see which tag was used. */
    private static final Pose3d ELSEWHERE = at(5.0, 0.0);

    private static Pose3d at(double x, double yawDegrees) {
        return new Pose3d(x, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(yawDegrees)));
    }

    private static RobotHistory heading(Rotation2d heading) {
        return new RobotHistory() {
            @Override
            public Optional<Rotation2d> headingAt(double timestampSeconds) {
                return Optional.ofNullable(heading);
            }

            @Override
            public double yawRateRadPerSec() {
                return 0.0;
            }
        };
    }

    private static final RobotHistory NO_HEADING = heading(null);
    private static final RobotHistory STRAIGHT = heading(Rotation2d.ZERO);

    private static VisionParams trust(
            double kMultiTag, double kSingleTag, double kPrecise, double kMegatag2, double minStdDev) {
        return new VisionParams(
                kMultiTag,
                kSingleTag,
                kPrecise,
                kMegatag2,
                DEFAULTS.maxHeadingErrorRad(),
                DEFAULTS.fieldMarginMeters(),
                DEFAULTS.maxZMeters(),
                DEFAULTS.maxRollPitchRad(),
                DEFAULTS.maxAgeSecs(),
                DEFAULTS.maxYawRateRadPerSec(),
                DEFAULTS.maxAmbiguityWithoutHeading(),
                minStdDev);
    }

    private static TagObservation tag1(double ambiguity) {
        Transform3d seen = new Transform3d(ROBOT, TAG_1);
        return new TagObservation(0, 1, seen, seen, ambiguity, false);
    }

    private static TagObservation tag2(double ambiguity) {
        Transform3d seen = new Transform3d(ELSEWHERE, TAG_2);
        return new TagObservation(0, 2, seen, seen, ambiguity, false);
    }

    private static VisionIOInputs singleTag(TagObservation... tags) {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames =
                new FrameObservation[] {new FrameObservation(FRAME_TIME, false, Transform3d.ZERO, 0.0)};
        inputs.tags = tags;
        return inputs;
    }

    private static VisionIOInputs multiTagAt(double distanceMeters) {
        VisionIOInputs inputs = multiTag(ROBOT);
        Transform3d seen = new Transform3d(new Translation3d(distanceMeters, 0.0, 0.0), Rotation3d.ZERO);
        inputs.tags = new TagObservation[] {new TagObservation(0, 1, seen, seen, 0.1, true)};
        return inputs;
    }

    private static VisionIOInputs multiTag(Pose3d robot) {
        VisionIOInputs inputs = new VisionIOInputs();
        Transform3d solved = new Transform3d(robot.getTranslation(), robot.getRotation());
        inputs.frames = new FrameObservation[] {new FrameObservation(FRAME_TIME, true, solved, 0.3)};
        Transform3d seen = new Transform3d(new Translation3d(2.0, 0.0, 0.0), Rotation3d.ZERO);
        inputs.tags = new TagObservation[] {new TagObservation(0, 1, seen, seen, 0.1, true)};
        return inputs;
    }

    private static VisionIOInputs megatag2() {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.robotPoses =
                new RobotPoseObservation[] {
                    new RobotPoseObservation(FRAME_TIME, ROBOT, 1, 2.0, RobotPoseType.MEGATAG_2, 0)
                };
        inputs.robotPoseTagIds = new int[] {1};
        return inputs;
    }

    private static Result run(
            CameraConfig camera, VisionIOInputs inputs, RobotHistory robot, VisionParams params, boolean precise) {
        return new VisionProcessor(FIELD, Set.of()).process(0, camera, inputs, robot, NOW, params, precise);
    }

    private static Result run(VisionIOInputs inputs, RobotHistory robot) {
        return run(CAMERA, inputs, robot, DEFAULTS, false);
    }

    private static void assertRefused(RejectReason reason, Result result, String what) {
        assertEquals(List.of(), result.accepted(), what);
        assertEquals(List.of(reason), result.rejected().stream().map(Rejection::reason).toList(), what);
    }

    private static void assertUsed(Pose3d robot, Result result, String what) {
        assertEquals(List.of(), result.rejected(), what);
        assertEquals(1, result.accepted().size(), what);
        assertEquals(robot.getX(), result.accepted().get(0).pose().getX(), 1e-9, what);
    }

    /** PhotonVision's -1 is lower than any real ambiguity, so it would also beat every clear tag. */
    @Test
    void aTagWithoutASolveIsRefusedAndNeverReplacesAClearOne() {
        // As PhotonVision sends it with 3D mode off: both transforms are zero.
        TagObservation unsolved =
                new TagObservation(0, 1, Transform3d.ZERO, Transform3d.ZERO, -1.0, false);
        for (RobotHistory robot : List.of(NO_HEADING, STRAIGHT)) {
            for (TagObservation bad : List.of(unsolved, tag1(-1.0), tag1(NAN), tag1(INFINITE))) {
                assertRefused(RejectReason.NO_SOLVE, run(singleTag(bad), robot), "alone " + bad);
                assertUsed(ELSEWHERE, run(singleTag(bad, tag2(0.05)), robot), "first " + bad);
                assertUsed(ELSEWHERE, run(singleTag(tag2(0.05), bad), robot), "last " + bad);
            }
            assertUsed(ROBOT, run(singleTag(tag1(0.0)), robot), "0 is the clearest there is");
        }
    }

    /** The tags of a multi-tag solve have no solve of their own, so PhotonVision gives them -1 as well. */
    @Test
    void theTagsOfAMultiTagSolveNeedNoAmbiguity() {
        VisionIOInputs inputs = multiTag(ROBOT);
        Transform3d seen = new Transform3d(new Translation3d(2.0, 0.0, 0.0), Rotation3d.ZERO);
        inputs.tags = new TagObservation[] {new TagObservation(0, 1, seen, seen, -1.0, true)};
        assertUsed(ROBOT, run(inputs, STRAIGHT), "multi-tag");
    }

    /** A measurement with a NaN std dev makes the pose NaN, and only a pose reset ends that. */
    @Test
    void aStdDevThatIsNotANumberAboveZeroRefusesTheMeasurement() {
        CameraConfig precise = CAMERA.withAllowConstrained(true);
        for (double bad : new double[] {NAN, 0.0, -0.02, INFINITE}) {
            for (double min : new double[] {0.0, DEFAULTS.minStdDevMeters()}) {
                VisionParams params = trust(bad, bad, bad, bad, min);
                for (VisionIOInputs inputs : List.of(multiTag(ROBOT), singleTag(tag1(0.05)), megatag2())) {
                    for (boolean precision : new boolean[] {false, true}) {
                        Result result = run(precise, inputs, STRAIGHT, params, precision);
                        assertRefused(RejectReason.BAD_STD_DEV, result, "trust " + bad + ", floor " + min);
                    }
                }
            }
        }
        for (double min : new double[] {NAN, 0.0, INFINITE}) {
            // On top of the tag: 0 m away gives a std dev of 0, which only the floor makes usable.
            Result floor = run(CAMERA, multiTagAt(0.0), STRAIGHT, trust(0.02, 0.04, 0.01, 0.02, min), false);
            assertRefused(RejectReason.BAD_STD_DEV, floor, "floor " + min);
            assertEquals(0.3, floor.rejected().get(0).reprojectionError(), 1e-9, "still a multi-tag solve");
        }
        assertUsed(ROBOT, run(multiTagAt(0.0), STRAIGHT), "0 m away with the usual floor");
        assertRefused(
                RejectReason.BAD_STD_DEV,
                run(CAMERA, multiTag(ROBOT), STRAIGHT, trust(0.02, 0.04, 0.01, 0.02, NAN), false),
                "a NaN floor further away");
    }

    /** A camera whose own factor is 0 would otherwise get the floor, the most trust there is. */
    @Test
    void aCameraFactorThatIsNotAboveZeroRefusesTheMeasurement() {
        for (double bad : new double[] {NAN, 0.0, -1.0, INFINITE}) {
            CameraConfig camera = CAMERA.withAllowConstrained(true).withStdDevFactor(bad);
            for (VisionIOInputs inputs : List.of(multiTag(ROBOT), singleTag(tag1(0.05)), megatag2())) {
                for (boolean precision : new boolean[] {false, true}) {
                    Result result = run(camera, inputs, STRAIGHT, DEFAULTS, precision);
                    assertRefused(RejectReason.BAD_STD_DEV, result, "factor " + bad);
                }
            }
        }
        assertUsed(ROBOT, run(CAMERA.withStdDevFactor(0.5), multiTag(ROBOT), STRAIGHT, DEFAULTS, false), "0.5");
    }

    @Test
    void onlyTheMeasurementWithTheBadTrustValueIsRefused() {
        VisionIOInputs both = singleTag(tag1(0.05));
        VisionIOInputs limelight = megatag2();
        both.robotPoses = limelight.robotPoses;
        both.robotPoseTagIds = limelight.robotPoseTagIds;
        Result result = run(CAMERA, both, STRAIGHT, trust(0.02, NAN, 0.01, 0.02, 0.03), false);
        assertEquals(1, result.accepted().size());
        assertEquals(VisionProcessor.SourceType.MEGATAG_2, result.accepted().get(0).type());
        assertEquals(List.of(RejectReason.BAD_STD_DEV), result.rejected().stream().map(Rejection::reason).toList());
    }
}
