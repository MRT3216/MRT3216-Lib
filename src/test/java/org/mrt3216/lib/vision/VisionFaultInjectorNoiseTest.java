// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.ToDoubleFunction;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * {@link VisionFaultInjector} one fault at a time: each does what it says, by the amount it says,
 * leaves the rest of the frame alone, and is gone after {@code clear}.
 */
class VisionFaultInjectorNoiseTest {
    private static final Transform3d CAMERA =
            new Transform3d(new Translation3d(5.0, 4.0, 0.4), Rotation3d.ZERO);
    private static final Transform3d BEST =
            new Transform3d(new Translation3d(3.0, 0.5, 0.2), Rotation3d.ZERO);
    private static final Transform3d ALT =
            new Transform3d(new Translation3d(3.1, 0.4, 0.3), Rotation3d.ZERO);

    /** One frame with a target 5 degrees to the side, two tags, and a solve when {@code multitag}. */
    private static VisionIOInputs inputs(double timestamp, boolean multitag) {
        VisionIOInputs in = new VisionIOInputs();
        in.connected = true;
        in.hasTarget = true;
        in.latestTargetObservation =
                new VisionIO.TargetObservation(Rotation2d.fromDegrees(5.0), Rotation2d.ZERO);
        in.frames =
                new FrameObservation[] {
                    new FrameObservation(
                            timestamp, multitag, multitag ? CAMERA : Transform3d.ZERO, multitag ? 0.7 : 0.0)
                };
        in.tags =
                new TagObservation[] {
                    new TagObservation(0, 3, BEST, ALT, 0.15, multitag),
                    new TagObservation(0, 4, BEST, ALT, 0.25, false)
                };
        return in;
    }

    @Test
    void eachFaultAloneIsActiveAndClearEndsIt() {
        List<Consumer<VisionFaultInjector>> each =
                List.of(
                        faults -> faults.setDisconnected(true),
                        faults -> faults.setDropRate(1.0),
                        faults -> faults.setDropWindow(0.0, 100.0),
                        faults -> faults.setExtraLatencySecs(0.1),
                        faults -> faults.setNoise(0.1, 0.0),
                        faults -> faults.setNoise(0.0, 0.1));
        for (int i = 0; i < each.size(); i++) {
            VisionFaultInjector faults = new VisionFaultInjector();
            each.get(i).accept(faults);
            assertTrue(faults.isActive(), "fault " + i);
            faults.clear();
            assertFalse(faults.isActive(), "fault " + i);
            VisionIOInputs in = inputs(1.0, true);
            faults.apply(in);
            assertTrue(in.connected, "fault " + i);
            assertEquals(1, in.frames.length, "fault " + i);
            assertEquals(1.0, in.frames[0].timestamp(), "fault " + i);
            assertEquals(CAMERA, in.frames[0].fieldToCamera(), "fault " + i);
        }
    }

    @Test
    void settingsOutsideTheirRangeAreTheNearestOneInside() {
        VisionFaultInjector faults =
                new VisionFaultInjector().setDropRate(-0.5).setExtraLatencySecs(-1.0).setNoise(-0.1, -0.1);
        assertFalse(faults.isActive());
        VisionIOInputs in = inputs(1.0, true);
        // Another fault makes it work through the frame, with those three still set.
        faults.setDropWindow(50.0, 60.0).apply(in);
        assertEquals(1, in.frames.length);
        assertEquals(1.0, in.frames[0].timestamp());
        assertEquals(CAMERA, in.frames[0].fieldToCamera());
    }

    @Test
    void aLateFrameIsOtherwiseTheSame() {
        VisionIOInputs in = inputs(1.0, true);
        new VisionFaultInjector().setExtraLatencySecs(0.1).apply(in);
        assertEquals(new FrameObservation(0.9, true, CAMERA, 0.7), in.frames[0]);
        assertEquals(new TagObservation(0, 3, BEST, ALT, 0.15, true), in.tags[0]);
        assertEquals(new TagObservation(0, 4, BEST, ALT, 0.25, false), in.tags[1]);
    }

    @Test
    void aFrameThatGetsThroughLateKeepsItsTarget() {
        VisionIOInputs in = inputs(1.0, true);
        new VisionFaultInjector().setExtraLatencySecs(0.1).apply(in);
        assertTrue(in.hasTarget);
        assertEquals(5.0, in.latestTargetObservation.tx().getDegrees(), 1e-9);
    }

    /** The pitch is above the level plane, also for a target far to one side. */
    @Test
    void theAnglesOfATargetToTheSideAndAbove() {
        var target = VisionFaultInjector.targetAt(new Translation3d(3.0, -4.0, 5.0));
        assertEquals(53.130, target.tx().getDegrees(), 1e-3); // 4 to the right in 3 forward
        assertEquals(45.0, target.ty().getDegrees(), 1e-9); // 5 up, 5 away
    }

    private static double spread(
            Function<VisionIOInputs, Transform3d> pose, ToDoubleFunction<Transform3d> number, double center) {
        VisionFaultInjector faults = new VisionFaultInjector(11L).setNoise(0.05, 0.02);
        int count = 4000;
        double squares = 0.0;
        for (int i = 0; i < count; i++) {
            VisionIOInputs in = inputs(1.0, true);
            faults.apply(in);
            double off = number.applyAsDouble(pose.apply(in)) - center;
            squares += off * off;
        }
        return Math.sqrt(squares / count);
    }

    /** With 4000 samples the spread of the sample itself is about 1%. */
    @Test
    void everyPoseGetsTheNoiseAskedForInEveryDirection() {
        List<Function<VisionIOInputs, Transform3d>> poses =
                List.of(
                        in -> in.frames[0].fieldToCamera(),
                        in -> in.tags[0].bestCameraToTarget(),
                        in -> in.tags[1].altCameraToTarget());
        List<Transform3d> clean = List.of(CAMERA, BEST, ALT);
        for (int i = 0; i < poses.size(); i++) {
            var pose = poses.get(i);
            Transform3d at = clean.get(i);
            assertEquals(0.05, spread(pose, Transform3d::getX, at.getX()), 0.005, "x of pose " + i);
            assertEquals(0.05, spread(pose, Transform3d::getY, at.getY()), 0.005, "y of pose " + i);
            assertEquals(0.05, spread(pose, Transform3d::getZ, at.getZ()), 0.005, "z of pose " + i);
            assertEquals(0.02, spread(pose, t -> t.getRotation().getX(), 0.0), 0.002, "roll of pose " + i);
            assertEquals(0.02, spread(pose, t -> t.getRotation().getY(), 0.0), 0.002, "pitch of pose " + i);
            assertEquals(0.02, spread(pose, t -> t.getRotation().getZ(), 0.0), 0.002, "yaw of pose " + i);
        }
    }

    @Test
    void rotationNoiseAloneTurnsPosesInPlace() {
        VisionIOInputs in = inputs(1.0, true);
        new VisionFaultInjector().setNoise(0.0, 0.1).apply(in);
        assertEquals(BEST.getTranslation(), in.tags[0].bestCameraToTarget().getTranslation());
        assertNotEquals(0.0, in.tags[0].bestCameraToTarget().getRotation().getZ());
    }

    /** A frame without a multi-tag solve has a zero pose, which must still say "none". */
    @Test
    void noiseDoesNotMakeUpASolveThatIsNotThere() {
        VisionIOInputs in = inputs(1.0, false);
        new VisionFaultInjector().setNoise(0.1, 0.1).apply(in);
        assertFalse(in.frames[0].hasMultitag());
        assertEquals(Transform3d.ZERO, in.frames[0].fieldToCamera());
    }

    @Test
    void twoNewInjectorsMakeTheSameNoise() {
        VisionIOInputs a = inputs(1.0, true);
        VisionIOInputs b = inputs(1.0, true);
        new VisionFaultInjector().setNoise(0.1, 0.1).apply(a);
        new VisionFaultInjector().setNoise(0.1, 0.1).apply(b);
        assertEquals(a.tags[0].bestCameraToTarget(), b.tags[0].bestCameraToTarget());
    }

    @Test
    void theDropRateIsTheShareOfFramesLost() {
        VisionFaultInjector faults = new VisionFaultInjector(5L).setDropRate(0.2);
        int kept = 0;
        for (int i = 0; i < 2000; i++) {
            VisionIOInputs in = inputs(i, true);
            faults.apply(in);
            kept += in.frames.length;
        }
        assertEquals(1600, kept, 80);
    }

    @Test
    void theDropWindowIncludesBothOfItsEnds() {
        VisionFaultInjector faults = new VisionFaultInjector().setDropWindow(1.0, 2.0);
        for (double inside : new double[] {1.0, 2.0}) {
            VisionIOInputs in = inputs(inside, true);
            faults.apply(in);
            assertEquals(0, in.frames.length, "frame at " + inside);
        }
        for (double outside : new double[] {0.99, 2.01}) {
            VisionIOInputs in = inputs(outside, true);
            faults.apply(in);
            assertEquals(1, in.frames.length, "frame at " + outside);
        }
    }

    @Test
    void aTagThatPointsAtNoFrameIsLeftOut() {
        VisionIOInputs in = inputs(1.0, true);
        in.tags =
                new TagObservation[] {
                    new TagObservation(-1, 3, BEST, ALT, 0.1, false),
                    new TagObservation(1, 3, BEST, ALT, 0.1, false),
                    new TagObservation(0, 4, BEST, ALT, 0.1, false)
                };
        new VisionFaultInjector().setExtraLatencySecs(0.1).apply(in);
        assertEquals(1, in.tags.length);
        assertEquals(4, in.tags[0].id());
    }

    @Test
    void aDisconnectedCameraSendsNoRobotPosesEither() {
        VisionIOInputs in = inputs(1.0, true);
        in.robotPoses =
                new RobotPoseObservation[] {
                    new RobotPoseObservation(1.0, Pose3d.ZERO, 1, 2.0, RobotPoseType.MEGATAG_2, 0)
                };
        in.robotPoseTagIds = new int[] {3};
        new VisionFaultInjector().setDisconnected(true).apply(in);
        assertEquals(0, in.robotPoses.length);
        assertEquals(0, in.robotPoseTagIds.length);
    }

    /** What the camera saw before it was unplugged is not what it sees when it is back. */
    @Test
    void aTargetFromBeforeADisconnectDoesNotComeBack() {
        VisionFaultInjector faults = new VisionFaultInjector();
        faults.apply(inputs(1.0, true));
        faults.setDisconnected(true).apply(inputs(1.05, true));
        faults.setDisconnected(false).setDropRate(1.0);
        VisionIOInputs in = inputs(1.1, true);
        faults.apply(in);
        assertFalse(in.hasTarget);
    }

    /** A loop between two frames, as when the camera is slower than the robot. */
    @Test
    void aLoopWithoutAFrameLeavesTheTargetAsItWas() {
        VisionFaultInjector faults = new VisionFaultInjector();
        faults.apply(inputs(1.0, true));
        faults.setDropRate(1.0);
        VisionIOInputs between = inputs(1.02, true);
        between.frames = new FrameObservation[0];
        between.tags = new TagObservation[0];
        faults.apply(between);
        assertTrue(between.hasTarget);
        assertEquals(5.0, between.latestTargetObservation.tx().getDegrees(), 1e-9);

        VisionIOInputs dropped = inputs(1.04, true);
        faults.apply(dropped);
        assertTrue(dropped.hasTarget, "the frame at 1.0 is only 0.04 s old");
    }

    /** Two frames in one loop: the target is from the newer, so its age counts from that one. */
    @Test
    void theTargetIsAsOldAsTheNewestFrame() {
        VisionFaultInjector faults = new VisionFaultInjector();
        VisionIOInputs two = inputs(1.0, true);
        two.frames =
                new FrameObservation[] {two.frames[0], new FrameObservation(1.2, true, CAMERA, 0.7)};
        faults.apply(two);
        faults.setDropRate(1.0);
        VisionIOInputs in = inputs(1.4, true);
        faults.apply(in);
        assertTrue(in.hasTarget, "0.2 s after the newer frame, 0.4 s after the older");
    }
}
