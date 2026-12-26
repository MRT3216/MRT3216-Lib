// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/**
 * How {@link VisionIOPhotonVision} copies PhotonVision's frames into the logged inputs: which tag
 * belongs to which frame, which numbers go where, and that nothing old stays after an error.
 */
class PhotonVisionFramesTest {
    private static final double EPS = 1e-9;
    private static final long NANOS = 1_000_000_000L;

    /** A real PhotonCamera whose clock and frames the test controls. */
    private static final class ScriptedCamera extends VisionIOPhotonVision {
        double now = 100.0;
        List<PhotonPipelineResult> frames = List.of();
        RuntimeException error = null;
        final List<String> reports = new ArrayList<>();

        ScriptedCamera(String name) {
            super(new CameraConfig(name, Transform3d.ZERO));
        }

        @Override
        List<PhotonPipelineResult> readFrames() {
            if (error != null) {
                throw error;
            }
            return frames;
        }

        @Override
        void reportError(String text, StackTraceElement[] stackTrace) {
            reports.add(text);
        }

        @Override
        double now() {
            return now;
        }
    }

    private static int cameraNumber = 0;

    private final String name = "mrt-photon-frames-" + cameraNumber++;
    private final VisionIOInputs inputs = new VisionIOInputs();
    private IntegerPublisher heartbeat;
    private long beats = 0;
    private ScriptedCamera io;

    @BeforeEach
    void createCamera() {
        assertTrue(HAL.initialize());
        heartbeat =
                NetworkTableInstance.getDefault()
                        .getTable("photonvision")
                        .getSubTable(name)
                        .getIntegerTopic("heartbeat")
                        .publish();
        io = new ScriptedCamera(name);
    }

    @AfterEach
    void close() {
        heartbeat.close();
        io.camera.close();
    }

    /** One loop. PhotonLib calls a camera connected while its heartbeat keeps changing. */
    private void update(VisionIOPhotonVision camera) {
        heartbeat.set(++beats);
        camera.updateInputs(inputs);
    }

    private static Transform3d at(double x) {
        return new Transform3d(new Translation3d(x, 0.1, 0.2), new Rotation3d(0.0, 0.0, 0.3));
    }

    /** A tag whose best solve is {@code id} meters away, and the other one half a meter further. */
    private static PhotonTrackedTarget tag(int id, double yawDeg, double pitchDeg, double ambiguity) {
        return target(id, -1, yawDeg, pitchDeg, ambiguity);
    }

    private static PhotonTrackedTarget target(
            int id, int objectId, double yawDeg, double pitchDeg, double ambiguity) {
        List<TargetCorner> corners = Collections.nCopies(4, new TargetCorner(0.0, 0.0));
        return new PhotonTrackedTarget(
                yawDeg,
                pitchDeg,
                1.0,
                0.0,
                id,
                objectId,
                -1.0f,
                at(id),
                at(id + 0.5),
                ambiguity,
                corners,
                corners);
    }

    private static PhotonPipelineResult frame(
            double captureSecs, Optional<MultiTargetPNPResult> multitag, PhotonTrackedTarget... targets) {
        long captured = Math.round(captureSecs * NANOS);
        return new PhotonPipelineResult(1, captured, captured + NANOS / 100, 0, List.of(targets), multitag);
    }

    private static Optional<MultiTargetPNPResult> multitag(double x, double error, Short... used) {
        return Optional.of(
                new MultiTargetPNPResult(new PnpResult(at(x), at(-x), 0.0, error, 9.0), List.of(used)));
    }

    private static int[] ids(VisionIOInputs inputs) {
        return Arrays.stream(inputs.tags).mapToInt(TagObservation::id).toArray();
    }

    @Test
    void everyFrameKeepsItsOwnTimeSolveAndTags() {
        io.frames =
                List.of(
                        frame(
                                2.0,
                                multitag(6.0, 0.7, (short) 3, (short) 5),
                                tag(3, 1, 1, 0.1),
                                tag(5, 1, 1, 0.2),
                                tag(9, 1, 1, 0.4)),
                        frame(2.02, Optional.empty()),
                        frame(2.04, Optional.empty(), tag(3, 1, 1, 0.3)));
        update(io);

        assertEquals(3, inputs.frames.length);
        // Capture time in seconds, not the time the frame arrived.
        assertEquals(2.0, inputs.frames[0].timestamp(), EPS);
        assertEquals(2.02, inputs.frames[1].timestamp(), EPS);
        assertEquals(2.04, inputs.frames[2].timestamp(), EPS);
        assertTrue(inputs.frames[0].hasMultitag());
        assertFalse(inputs.frames[1].hasMultitag());
        assertFalse(inputs.frames[2].hasMultitag(), "one tag, no multi-tag solve");
        assertEquals(at(6.0), inputs.frames[0].fieldToCamera());
        assertEquals(0.7, inputs.frames[0].multitagReprojectionError(), EPS);
        assertEquals(Transform3d.ZERO, inputs.frames[2].fieldToCamera());

        assertArrayEquals(new int[] {3, 5, 9, 3}, ids(inputs));
        assertArrayEquals(
                new int[] {0, 0, 0, 2},
                Arrays.stream(inputs.tags).mapToInt(TagObservation::frameIndex).toArray(),
                "which frame each tag was in");
        assertTrue(inputs.tags[0].usedInMultitag(), "tag 3");
        assertTrue(inputs.tags[1].usedInMultitag(), "tag 5");
        assertFalse(inputs.tags[2].usedInMultitag(), "tag 9 was in view but not used");
        assertFalse(inputs.tags[3].usedInMultitag(), "the solve was in another frame");
        assertEquals(at(5.0), inputs.tags[1].bestCameraToTarget());
        assertEquals(at(5.5), inputs.tags[1].altCameraToTarget());
        assertEquals(0.2, inputs.tags[1].ambiguity(), EPS);
    }

    /** The clock can be close to zero then, and no error has happened yet. */
    @Test
    void theFirstFramesAfterBootAreRead() {
        io.now = 1.0;
        io.frames = List.of(frame(0.9, Optional.empty(), tag(3, 1, 1, 0.1)));
        update(io);
        assertTrue(inputs.connected);
        assertEquals("", inputs.error);
        assertEquals(1, inputs.frames.length);
    }

    /** PhotonVision gives an object -1 as its tag ID; 0 is the lowest number a real tag has. */
    @Test
    void anObjectIsATargetToAimAtButNotATag() {
        io.frames =
                List.of(
                        frame(
                                2.0,
                                Optional.empty(),
                                target(-1, 4, 8.0, 0.0, -1.0),
                                tag(0, 1, 1, 0.1),
                                tag(1, 1, 1, 0.1)));
        update(io);
        assertArrayEquals(new int[] {0, 1}, ids(inputs));
        assertTrue(inputs.hasTarget);
        assertEquals(8.0, inputs.latestTargetObservation.tx().getDegrees(), EPS);
    }

    @Test
    void theTargetAnglesAreTheNewestFramesYawAndPitch() {
        io.frames =
                List.of(
                        frame(2.0, Optional.empty(), tag(3, 40.0, 20.0, 0.1)),
                        frame(2.02, Optional.empty(), tag(3, 12.0, -7.0, 0.1), tag(4, 30.0, 5.0, 0.1)));
        update(io);
        assertEquals(12.0, inputs.latestTargetObservation.tx().getDegrees(), EPS);
        assertEquals(-7.0, inputs.latestTargetObservation.ty().getDegrees(), EPS);
    }

    /** An error in the middle of a match must not leave the last good frame in the inputs. */
    @Test
    void aCameraThatStopsReadingLeavesNothingOldBehind() {
        io.frames = List.of(frame(2.0, multitag(6.0, 0.7, (short) 3), tag(3, 12.0, 5.0, 0.1)));
        update(io);
        assertTrue(inputs.connected);
        assertTrue(inputs.hasTarget);
        assertEquals(1, inputs.frames.length);
        assertEquals(1, inputs.tags.length);

        io.error = new IllegalStateException("cannot read");
        update(io);
        assertFalse(inputs.connected);
        assertEquals("cannot read", inputs.error);
        assertEquals(0, inputs.frames.length, "the old frame would be fused every loop");
        assertEquals(0, inputs.tags.length);
        assertFalse(inputs.hasTarget);
        assertEquals(0.0, inputs.latestTargetObservation.tx().getDegrees(), EPS);
        assertEquals(0.0, inputs.latestTargetObservation.ty().getDegrees(), EPS);
    }

    @Test
    void theSameVersionErrorIsReportedOnceWithTheCameraAndTheReason() {
        io.error = new UnsupportedOperationException("wrong version");
        for (int i = 0; i < 5; i++) {
            update(io);
        }
        assertEquals(1, io.reports.size(), io.reports.toString());
        assertTrue(io.reports.get(0).contains(name), io.reports.get(0));
        assertTrue(io.reports.get(0).contains("wrong version"), io.reports.get(0));
    }

    /**
     * AdvantageKit holds the robot's clock still during a loop and PhotonLib times its version check
     * with the other one, so the hold after an error has to use that one too.
     */
    @Test
    void theHoldAfterAnErrorRunsOnPhotonLibsClock() {
        var real = new VisionIOPhotonVision(new CameraConfig(name, Transform3d.ZERO));
        RobotController.setTimeSource(() -> 5000 * NANOS);
        try {
            double before = Timer.getMonotonicTimestamp();
            double now = real.now();
            double after = Timer.getMonotonicTimestamp();
            assertTrue(before <= now && now <= after, before + " <= " + now + " <= " + after);
        } finally {
            RobotController.setTimeSource(RobotController::getMonotonicTime);
            real.camera.close();
        }
    }

    /** Through PhotonLib and NetworkTables, not a scripted list: each frame once, oldest first. */
    @Test
    void framesSentBetweenTwoLoopsAreAllReadOnceAndInOrder() {
        var real = new VisionIOPhotonVision(new CameraConfig(name, Transform3d.ZERO));
        try (var coprocessor = new PhotonCameraSim(real.camera)) {
            update(real);
            coprocessor.submitProcessedFrame(frame(2.0, Optional.empty(), tag(3, 1, 1, 0.1)));
            coprocessor.submitProcessedFrame(
                    frame(
                            2.02,
                            multitag(6.0, 0.7, (short) 3, (short) 5),
                            tag(3, 1, 1, 0.1),
                            tag(4, 1, 1, 0.1)));
            update(real);
            assertEquals(2, inputs.frames.length);
            assertEquals(2.0, inputs.frames[0].timestamp(), EPS);
            assertEquals(2.02, inputs.frames[1].timestamp(), EPS);
            assertArrayEquals(new int[] {3, 3, 4}, ids(inputs));
            assertTrue(inputs.tags[1].usedInMultitag(), "tag 3 was in the solve");
            assertFalse(inputs.tags[2].usedInMultitag(), "tag 4 was not");

            update(real);
            assertEquals(0, inputs.frames.length, "a frame must not be fused twice");
        } finally {
            real.camera.close();
        }
    }
}
