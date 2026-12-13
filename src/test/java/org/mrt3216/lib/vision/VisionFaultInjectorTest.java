// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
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
        VisionIOInputs in = inputs(1.0);
        faults.apply(in);
        assertFalse(in.connected);
        assertEquals(0, in.frames.length);
        assertEquals(0, in.tags.length);
        faults.clear();
        assertFalse(faults.isActive());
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
}
