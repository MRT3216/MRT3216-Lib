// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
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

/** An ambiguity that is not a usable number never reaches the pose estimator. */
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
}
