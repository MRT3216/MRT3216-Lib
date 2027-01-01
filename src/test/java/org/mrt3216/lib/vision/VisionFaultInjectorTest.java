// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.mrt3216.lib.vision.VisionProcessor.RejectReason;
import org.mrt3216.lib.vision.VisionProcessor.Result;
import org.mrt3216.lib.vision.VisionProcessor.RobotHistory;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

class VisionFaultInjectorTest {
    private static final Transform3d TAG_FROM_CAMERA =
            new Transform3d(new Translation3d(3.0, 0.5, 0.2), new Rotation3d(0.0, 0.0, 0.1));

    /** Frames at the given times, each with one tag (id 1 + frame number). */
    private static VisionIOInputs inputs(double... timestamps) {
        VisionIOInputs in = new VisionIOInputs();
        in.connected = true;
        in.frames = new FrameObservation[timestamps.length];
        in.tags = new TagObservation[timestamps.length];
        for (int i = 0; i < timestamps.length; i++) {
            in.frames[i] = new FrameObservation(timestamps[i], false, Transform3d.ZERO, 0.0);
            in.tags[i] =
                    new TagObservation(i, 1 + i, TAG_FROM_CAMERA, TAG_FROM_CAMERA, 0.1, false);
        }
        return in;
    }

    @Test
    void offByDefaultAndChangesNothing() {
        VisionFaultInjector faults = new VisionFaultInjector();
        assertFalse(faults.isActive());
        VisionIOInputs in = inputs(1.0, 1.02);
        faults.apply(in);
        assertTrue(in.connected);
        assertEquals(2, in.frames.length);
        assertEquals(2, in.tags.length);
        assertEquals(1.02, in.frames[1].timestamp(), 0.0);
    }

    @Test
    void dropRateOneRemovesEveryFrameAndItsTags() {
        VisionFaultInjector faults = new VisionFaultInjector().setDropRate(1.0);
        VisionIOInputs in = inputs(1.0, 1.02);
        faults.apply(in);
        assertEquals(0, in.frames.length);
        assertEquals(0, in.tags.length);
        assertTrue(in.connected); // a stalled camera still looks connected
    }

    @Test
    void dropWindowRemovesOnlyFramesCapturedInsideIt() {
        VisionFaultInjector faults = new VisionFaultInjector().setDropWindow(1.0, 2.0);
        VisionIOInputs in = inputs(0.9, 1.5, 2.1);
        faults.apply(in);
        assertEquals(2, in.frames.length);
        assertEquals(0.9, in.frames[0].timestamp(), 0.0);
        assertEquals(2.1, in.frames[1].timestamp(), 0.0);
        // The kept tags still point at their own frames after the middle one went.
        assertEquals(2, in.tags.length);
        assertEquals(1, in.tags[0].id());
        assertEquals(0, in.tags[0].frameIndex());
        assertEquals(3, in.tags[1].id());
        assertEquals(1, in.tags[1].frameIndex());
        faults.clearDropWindow();
        VisionIOInputs again = inputs(1.5);
        faults.apply(again);
        assertEquals(1, again.frames.length);
    }

    @Test
    void partialDropRateIsRepeatableForASeed() {
        VisionIOInputs a = inputs(0, 1, 2, 3, 4, 5, 6, 7, 8, 9);
        VisionIOInputs b = inputs(0, 1, 2, 3, 4, 5, 6, 7, 8, 9);
        new VisionFaultInjector(42L).setDropRate(0.5).apply(a);
        new VisionFaultInjector(42L).setDropRate(0.5).apply(b);
        assertEquals(a.frames.length, b.frames.length);
        assertTrue(a.frames.length > 0 && a.frames.length < 10);
    }

    @Test
    void extraLatencyMovesCaptureTimeEarlier() {
        VisionFaultInjector faults = new VisionFaultInjector().setExtraLatencySecs(0.08);
        VisionIOInputs in = inputs(5.0);
        faults.apply(in);
        assertEquals(4.92, in.frames[0].timestamp(), 1e-12);
    }

    @Test
    void noiseMovesTagPosesButIsRepeatableAndZeroMean() {
        VisionIOInputs a = inputs(1.0);
        VisionIOInputs b = inputs(1.0);
        new VisionFaultInjector(7L).setNoise(0.05, 0.02).apply(a);
        new VisionFaultInjector(7L).setNoise(0.05, 0.02).apply(b);
        Transform3d noisyA = a.tags[0].bestCameraToTarget();
        assertNotEquals(TAG_FROM_CAMERA.getTranslation().getX(), noisyA.getTranslation().getX());
        assertEquals(
                noisyA.getTranslation().getX(),
                b.tags[0].bestCameraToTarget().getTranslation().getX(),
                0.0);

        double sum = 0.0;
        int n = 2000;
        VisionFaultInjector faults = new VisionFaultInjector(3L).setNoise(0.05, 0.0);
        for (int i = 0; i < n; i++) {
            VisionIOInputs in = inputs(1.0);
            faults.apply(in);
            sum += in.tags[0].bestCameraToTarget().getTranslation().getX() - 3.0;
        }
        assertEquals(0.0, sum / n, 0.01);
    }

    @Test
    void disconnectedCameraSendsNothingAndReportsNotConnected() {
        VisionFaultInjector faults = new VisionFaultInjector().setDisconnected(true);
        VisionIOInputs in = withTarget(inputs(1.0), 12.0);
        faults.apply(in);
        assertFalse(in.connected);
        assertFalse(in.hasTarget);
        assertEquals(0.0, in.latestTargetObservation.tx().getDegrees(), 0.0);
        assertEquals(0, in.frames.length);
        assertEquals(0, in.tags.length);
        faults.clear();
        assertFalse(faults.isActive());
    }

    private static VisionIOInputs withTarget(VisionIOInputs in, double yawDeg) {
        in.hasTarget = true;
        in.latestTargetObservation =
                new VisionIO.TargetObservation(Rotation2d.fromDegrees(yawDeg), Rotation2d.ZERO);
        return in;
    }

    /** As with a real camera that stalls: the last target seen, until it is too old to aim with. */
    @Test
    void aDropoutKeepsTheLastTargetBrieflyThenClearsIt() {
        VisionFaultInjector faults = new VisionFaultInjector();
        faults.apply(withTarget(inputs(1.0), 5.0));
        faults.setDropRate(1.0);

        VisionIOInputs in = withTarget(inputs(1.1), 9.0); // the 9 degrees are in the dropped frame
        faults.apply(in);
        assertTrue(in.hasTarget);
        assertEquals(5.0, in.latestTargetObservation.tx().getDegrees(), 1e-9);

        in = withTarget(inputs(1.3), 9.0);
        faults.apply(in);
        assertTrue(in.connected);
        assertFalse(in.hasTarget);
        assertEquals(0.0, in.latestTargetObservation.tx().getDegrees(), 0.0);

        faults.clear();
        in = withTarget(inputs(1.4), 7.0);
        faults.apply(in);
        assertTrue(in.hasTarget);
        assertEquals(7.0, in.latestTargetObservation.tx().getDegrees(), 1e-9);
    }

    /** Two frames in one loop, 1.10 gets through and 1.20 does not, after a target at 5 degrees. */
    private static VisionIOInputs onlyTheOlderFrameGetsThrough(VisionFaultInjector faults) {
        faults.apply(withTarget(inputs(1.0), 5.0));
        faults.setDropWindow(1.15, 9.0);
        return withTarget(inputs(1.10, 1.20), 9.0); // the 9 degrees are in the newer one
    }

    @Test
    void anOlderFrameThatShowsNoTargetClearsTheOneBeforeIt() {
        VisionFaultInjector faults = new VisionFaultInjector();
        VisionIOInputs in = onlyTheOlderFrameGetsThrough(faults);
        in.tags = new TagObservation[] {in.tags[1]}; // only the dropped frame has a tag
        faults.apply(in);
        assertEquals(1, in.frames.length);
        assertEquals(1.10, in.frames[0].timestamp());
        assertFalse(in.hasTarget, "the target from 1.0 is not in the frame from 1.1");
        assertEquals(0.0, in.latestTargetObservation.tx().getDegrees());
    }

    @Test
    void anOlderFrameThatGetsThroughGivesItsOwnTargetForItsOwnTime() {
        VisionFaultInjector faults = new VisionFaultInjector();
        VisionIOInputs in = onlyTheOlderFrameGetsThrough(faults);
        // Best tag first: 45 degrees to the right and level, then one 9.5 degrees to the left.
        Transform3d right = new Transform3d(new Translation3d(2.0, -2.0, 0.0), Rotation3d.ZERO);
        in.tags =
                new TagObservation[] {
                    new TagObservation(0, 1, right, right, 0.1, false),
                    new TagObservation(0, 2, TAG_FROM_CAMERA, TAG_FROM_CAMERA, 0.1, false),
                    in.tags[1]
                };
        faults.apply(in);
        assertTrue(in.hasTarget);
        assertEquals(45.0, in.latestTargetObservation.tx().getDegrees(), 1e-9);
        assertEquals(0.0, in.latestTargetObservation.ty().getDegrees(), 1e-9);

        // Its age counts from 1.10, not from the frame before it or the dropped one.
        in = withTarget(inputs(1.34), 9.0);
        faults.apply(in);
        assertTrue(in.hasTarget, "0.24 s old");
        assertEquals(45.0, in.latestTargetObservation.tx().getDegrees(), 1e-9);
        in = withTarget(inputs(1.36), 9.0);
        faults.apply(in);
        assertFalse(in.hasTarget, "0.26 s old");
    }

    /** Of several older frames that get through, the newest one's target is kept. */
    @Test
    void theNewestOfTheOlderFramesGivesTheTarget() {
        VisionFaultInjector faults = new VisionFaultInjector().setDropWindow(1.17, 9.0);
        VisionIOInputs in = withTarget(inputs(1.10, 1.15, 1.20), 9.0); // 1.20 is dropped
        Transform3d right = new Transform3d(new Translation3d(2.0, -2.0, 0.0), Rotation3d.ZERO);
        Transform3d left = new Transform3d(new Translation3d(2.0, 2.0, 0.0), Rotation3d.ZERO);
        in.tags =
                new TagObservation[] {
                    new TagObservation(0, 1, right, right, 0.1, false),
                    new TagObservation(1, 2, left, left, 0.1, false),
                    in.tags[2]
                };
        faults.apply(in);
        assertEquals(2, in.frames.length);
        assertTrue(in.hasTarget);
        assertEquals(-45.0, in.latestTargetObservation.tx().getDegrees(), 1e-9);
    }

    @Test
    void aCameraWhoseFramesNeverArrivedHasNoTarget() {
        VisionIOInputs in = withTarget(inputs(1.0), 9.0);
        new VisionFaultInjector().setDropRate(1.0).apply(in);
        assertFalse(in.hasTarget);
    }

    @Test
    void stalledAlertFiresOnADropoutAndClearsAfterIt() {
        // The alert's own rules, fed through the injector, as Vision does each loop.
        VisionFaultInjector faults = new VisionFaultInjector().setDropWindow(1.0, 10.0);
        double last = Double.NaN;
        // Frames at 0.5 and 0.6 get through, then the dropout starts.
        for (double t : new double[] {0.5, 0.6}) {
            VisionIOInputs in = inputs(t);
            faults.apply(in);
            last = Vision.newestFrameTimestamp(in, last, t);
        }
        assertEquals(0.6, last, 1e-12);

        double now = 1.0;
        while (now < 1.0 + Vision.FRAME_TIMEOUT_SECS + 0.5) {
            VisionIOInputs in = inputs(now);
            faults.apply(in);
            last = Vision.newestFrameTimestamp(in, last, now);
            now += 0.02;
        }
        assertTrue(Vision.isStalled(true, now - last));

        // The dropout ends: a frame arrives and the alert clears.
        faults.clearDropWindow();
        VisionIOInputs in = inputs(now);
        faults.apply(in);
        last = Vision.newestFrameTimestamp(in, last, now);
        assertFalse(Vision.isStalled(true, now - last));
    }

    // ---- Through the processor: what the injected faults do to fusion ----

    private static final double NOW = 10.0;
    private static final Pose3d TAG_1 = new Pose3d(8.0, 4.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI));
    private static final Field FIELD =
            new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", List.of(new FieldTag(1, TAG_1)));
    private static final Transform3d ROBOT_TO_CAMERA =
            new Transform3d(new Translation3d(0.3, 0.0, 0.2), Rotation3d.ZERO);
    private static final CameraConfig CAMERA = new CameraConfig("Test", ROBOT_TO_CAMERA);
    private static final Pose3d ROBOT = new Pose3d(5.7, 4.0, 0.0, Rotation3d.ZERO);
    private static final RobotHistory STILL_FACING_TAG =
            new RobotHistory() {
                @Override
                public Optional<Rotation2d> headingAt(double timestampSeconds) {
                    return Optional.of(Rotation2d.ZERO);
                }

                @Override
                public double yawRateRadPerSec() {
                    return 0.0;
                }
            };

    /** One clean single-tag frame captured 50 ms ago, as the camera would see it from ROBOT. */
    private static VisionIOInputs cleanSingleTagFrame() {
        Transform3d cameraToTag = new Transform3d(ROBOT.transformBy(ROBOT_TO_CAMERA), TAG_1);
        VisionIOInputs in = new VisionIOInputs();
        in.connected = true;
        in.frames =
                new FrameObservation[] {new FrameObservation(NOW - 0.05, false, Transform3d.ZERO, 0.0)};
        in.tags = new TagObservation[] {new TagObservation(0, 1, cameraToTag, cameraToTag, 0.1, false)};
        return in;
    }

    private static Result fuse(VisionIOInputs in) {
        return new VisionProcessor(FIELD, Set.of())
                .process(0, CAMERA, in, STILL_FACING_TAG, NOW, VisionParams.defaults(), false);
    }

    @Test
    void addedLatencyIsFusedAtTheCaptureTimeNotTheDeliveryTime() {
        VisionIOInputs in = cleanSingleTagFrame();
        new VisionFaultInjector().setExtraLatencySecs(0.08).apply(in);
        Result result = fuse(in);
        assertEquals(1, result.accepted().size());
        // The measurement keeps the (earlier) capture time, so the pose estimator can rewind to it.
        assertEquals(NOW - 0.13, result.accepted().get(0).timestamp(), 1e-9);
    }

    @Test
    void latencyPastTheAgeLimitIsRejectedAsTooOld() {
        VisionIOInputs in = cleanSingleTagFrame();
        new VisionFaultInjector().setExtraLatencySecs(0.3).apply(in); // 0.35 s old, limit 0.3 s
        Result result = fuse(in);
        assertEquals(0, result.accepted().size());
        assertEquals(1, result.rejected().size());
        assertEquals(RejectReason.TOO_OLD, result.rejected().get(0).reason());
    }

    @Test
    void heavyNoiseOnASingleTagFrameIsRejectedAndTinyNoiseIsNot() {
        VisionIOInputs noisy = cleanSingleTagFrame();
        new VisionFaultInjector(5L).setNoise(0.5, 1.0).apply(noisy);
        Result rejected = fuse(noisy);
        assertEquals(0, rejected.accepted().size());
        assertEquals(1, rejected.rejected().size());

        VisionIOInputs slightlyNoisy = cleanSingleTagFrame();
        new VisionFaultInjector(5L).setNoise(0.001, 0.001).apply(slightlyNoisy);
        Result accepted = fuse(slightlyNoisy);
        assertEquals(1, accepted.accepted().size());
        assertEquals(ROBOT.getX(), accepted.accepted().get(0).pose().getX(), 0.05);
    }
}
