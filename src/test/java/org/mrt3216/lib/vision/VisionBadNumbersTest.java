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

    @Test
    void anAmbiguityThatIsNoNumberIsRefused() {
        for (RobotHistory robot : List.of(NO_HEADING, STRAIGHT)) {
            assertUsed(ROBOT, run(singleTag(tag1(0.05)), robot), "a good one");
            for (double bad : new double[] {NAN, INFINITE, -INFINITE}) {
                assertRefused(RejectReason.NOT_FINITE, run(singleTag(tag1(bad)), robot), "ambiguity " + bad);
            }
        }
    }

    @Test
    void aTagWithoutAnAmbiguityNeverReplacesAClearOne() {
        for (RobotHistory robot : List.of(NO_HEADING, STRAIGHT)) {
            for (double bad : new double[] {NAN, INFINITE, -INFINITE}) {
                assertUsed(ELSEWHERE, run(singleTag(tag1(bad), tag2(0.05)), robot), bad + " first");
                assertUsed(ELSEWHERE, run(singleTag(tag2(0.05), tag1(bad)), robot), bad + " last");
            }
        }
    }

    /** PhotonVision's -1 is lower than any real ambiguity, so it used to beat every clear tag. */
    @Test
    void aTagPhotonVisionCouldNotSolveIsRefusedAndNeverReplacesAClearOne() {
        // As PhotonVision sends it with 3D mode off: no solve, so both transforms are zero.
        TagObservation unsolved =
                new TagObservation(0, 1, Transform3d.ZERO, Transform3d.ZERO, -1.0, false);
        for (RobotHistory robot : List.of(NO_HEADING, STRAIGHT)) {
            for (TagObservation bad : List.of(unsolved, tag1(-1.0))) {
                assertRefused(RejectReason.NO_SOLVE, run(singleTag(bad), robot), "alone");
                assertUsed(ELSEWHERE, run(singleTag(bad, tag2(0.05)), robot), "first");
                assertUsed(ELSEWHERE, run(singleTag(tag2(0.05), bad), robot), "last");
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

    @Test
    void anUnknownTagIsCalledUnknownWhateverItsAmbiguity() {
        Transform3d seen = new Transform3d(ROBOT, TAG_1);
        TagObservation unknown = new TagObservation(0, 9, seen, seen, NAN, false);
        assertRefused(RejectReason.UNKNOWN_TAG, run(singleTag(unknown), STRAIGHT), "tag 9");
    }

    /** A measurement with a NaN std dev makes the pose NaN, and only a pose reset ends that. */
    @Test
    void aTrustValueThatIsNoNumberRefusesTheMeasurement() {
        CameraConfig precise = CAMERA.withAllowConstrained(true);
        for (double bad : new double[] {NAN, INFINITE}) {
            String what = "trust " + bad;
            VisionParams multi = trust(bad, 0.04, 0.01, 0.02, 0.03);
            VisionParams single = trust(0.02, bad, 0.01, 0.02, 0.03);
            VisionParams precision = trust(0.02, 0.04, bad, 0.02, 0.03);
            VisionParams megatag = trust(0.02, 0.04, 0.01, bad, 0.03);
            RejectReason reason = RejectReason.BAD_STD_DEV;
            assertRefused(reason, run(CAMERA, multiTag(ROBOT), STRAIGHT, multi, false), what);
            assertRefused(reason, run(CAMERA, singleTag(tag1(0.05)), STRAIGHT, single, false), what);
            assertRefused(reason, run(precise, singleTag(tag1(0.05)), STRAIGHT, precision, true), what);
            assertRefused(reason, run(CAMERA, megatag2(), STRAIGHT, megatag, false), what);
            // The other three do not use it.
            assertUsed(ROBOT, run(CAMERA, multiTag(ROBOT), STRAIGHT, single, false), what);
            assertUsed(ROBOT, run(CAMERA, singleTag(tag1(0.05)), STRAIGHT, multi, false), what);
            assertUsed(ROBOT, run(CAMERA, megatag2(), STRAIGHT, precision, false), what);
        }
    }

    /** The floor is a tunable number too. Zero and below would claim a perfect measurement. */
    @Test
    void aStdDevThatIsNotAboveZeroRefusesTheMeasurement() {
        for (double floor : new double[] {NAN, INFINITE}) {
            VisionParams params = trust(0.02, 0.04, 0.01, 0.02, floor);
            Result result = run(CAMERA, multiTag(ROBOT), STRAIGHT, params, false);
            assertRefused(RejectReason.BAD_STD_DEV, result, "floor " + floor);
        }
        for (double k : new double[] {0.0, -0.02}) {
            VisionParams noFloor = trust(k, k, k, k, -1.0);
            for (VisionIOInputs inputs : List.of(multiTag(ROBOT), singleTag(tag1(0.05)), megatag2())) {
                Result result = run(CAMERA, inputs, STRAIGHT, noFloor, false);
                assertRefused(RejectReason.BAD_STD_DEV, result, "trust " + k);
            }
            // With the floor in place these are as good as the floor.
            Result floored = run(CAMERA, multiTag(ROBOT), STRAIGHT, trust(k, k, k, k, 0.03), false);
            assertUsed(ROBOT, floored, "trust " + k);
            assertEquals(0.03, floored.accepted().get(0).stdDevXY(), 1e-9, "trust " + k);
        }
    }

    /**
     * {@link HeadingCheck} counts solves refused for their heading, but none refused for something else.
     * A bad trust value must not leave it with only the solves that disagree.
     */
    @Test
    void aSolveWithABadTrustValueIsNoEvidenceAboutTheHeading() {
        Pose3d turned = at(6.0, 90.0);
        assertRefused(RejectReason.HEADING_MISMATCH, run(multiTag(turned), STRAIGHT), "good trust");
        VisionParams bad = trust(NAN, 0.04, 0.01, 0.02, 0.03);
        assertRefused(
                RejectReason.BAD_STD_DEV, run(CAMERA, multiTag(turned), STRAIGHT, bad, false), "bad trust");
    }
}
