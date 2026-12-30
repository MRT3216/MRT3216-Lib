// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.RawPublisher;

/**
 * {@link VisionIOPhotonVision}: a camera PhotonLib refuses to read turns itself off instead of
 * stopping the robot program, and the target angle clears when the camera goes quiet (issue #143).
 */
class VisionIOPhotonVisionTest {
    /** A real PhotonCamera whose clock and frames the test controls. */
    private static final class ScriptedCamera extends VisionIOPhotonVision {
        double now = 100.0;
        List<PhotonPipelineResult> frames = List.of();
        RuntimeException error = null;
        int reads = 0;
        final List<String> reports = new ArrayList<>();

        ScriptedCamera(String name) {
            super(new CameraConfig(name, Transform3d.ZERO));
        }

        @Override
        List<PhotonPipelineResult> readFrames() {
            reads++;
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

    private final String name = "mrt-photon-test-" + cameraNumber++;
    private final NetworkTable table =
            NetworkTableInstance.getDefault().getTable("photonvision").getSubTable(name);
    private final VisionIOInputs inputs = new VisionIOInputs();
    private IntegerPublisher heartbeat;
    private long beats = 0;

    @BeforeEach
    void publishHeartbeat() {
        assertTrue(HAL.initialize());
        heartbeat = table.getIntegerTopic("heartbeat").publish();
    }

    @AfterEach
    void close() {
        heartbeat.close();
    }

    private void update(VisionIOPhotonVision io) {
        heartbeat.set(++beats);
        io.updateInputs(inputs);
    }

    private static PhotonPipelineResult frame(PhotonTrackedTarget... targets) {
        return new PhotonPipelineResult(1, 1_000_000, 1_010_000, 0, List.of(targets));
    }

    private static PhotonTrackedTarget target(double yawDeg) {
        List<TargetCorner> corners = Collections.nCopies(4, new TargetCorner(0.0, 0.0));
        return new PhotonTrackedTarget(
                yawDeg, 3.0, 1.0, 0.0, 7, -1, -1.0f, Transform3d.ZERO, Transform3d.ZERO, 0.1, corners, corners);
    }

    /** What a coprocessor on another PhotonVision version looks like to PhotonLib. */
    @Test
    void aDifferentPhotonVisionVersionOnlyTurnsThatCameraOff() {
        String type = PhotonPipelineResult.photonStruct.getTypeString();
        try (RawPublisher results =
                table
                        .getRawTopic("rawBytes")
                        .publishEx(type, "{\"message_uuid\":\"another-version\"}", PubSubOption.SEND_ALL)) {
            results.set(new byte[] {1, 2, 3});
            var io = new VisionIOPhotonVision(new CameraConfig(name, Transform3d.ZERO));
            try {
                // Not a stand-in: PhotonLib itself throws on this camera.
                var direct = new VisionIOPhotonVision(new CameraConfig(name, Transform3d.ZERO));
                heartbeat.set(++beats);
                assertThrows(RuntimeException.class, direct.camera::getAllUnreadResults);
                direct.camera.close();

                assertDoesNotThrow(() -> update(io));
                assertFalse(inputs.connected);
                assertTrue(inputs.error.contains("does not match coprocessor version"), inputs.error);
                // The next loops, inside PhotonLib's 5 s: it decodes messages it cannot read.
                for (int length = 1; length < 6; length++) {
                    results.set(new byte[length]);
                    assertDoesNotThrow(() -> update(io));
                }
                assertFalse(inputs.connected);
                assertTrue(inputs.error.contains("does not match coprocessor version"), inputs.error);
                assertEquals(0, inputs.frames.length);
            } finally {
                io.camera.close();
            }
        }
    }

    @Test
    void framesStayIgnoredUntilTheVersionCheckHasRunAgain() {
        var io = new ScriptedCamera(name);
        io.error = new UnsupportedOperationException("wrong version");
        update(io);
        assertEquals("wrong version", inputs.error);

        // Between its checks PhotonLib hands out frames it may have decoded wrongly.
        io.error = null;
        io.frames = List.of(frame(target(5.0)));
        io.now += 4.9;
        update(io);
        assertEquals("wrong version", inputs.error);
        assertEquals(0, inputs.frames.length);
        assertEquals(0, inputs.tags.length);
        assertFalse(inputs.hasTarget);
        assertEquals(2, io.reads, "still reads, or PhotonLib never checks again");

        io.now += 1.2;
        update(io);
        assertEquals("", inputs.error);
        assertTrue(inputs.connected);
        assertEquals(1, inputs.frames.length);
        assertTrue(inputs.hasTarget);
        io.camera.close();
    }

    /** Between PhotonLib's version checks each message can fail to decode in its own way. */
    @Test
    void decodeErrorsNeitherHideTheVersionErrorNorFloodTheDriverStation() {
        var io = new ScriptedCamera(name);
        io.error = new UnsupportedOperationException("wrong version");
        update(io);
        for (int i = 0; i < 100; i++) {
            io.now += 0.02;
            io.error = new IndexOutOfBoundsException("index " + i);
            update(io);
            assertEquals("wrong version", inputs.error);
        }
        assertEquals(1, io.reports.size(), io.reports.toString());

        // After it read cleanly again, a new error counts as new.
        io.error = null;
        io.now += 6.1;
        update(io);
        assertEquals("", inputs.error);
        io.error = new IndexOutOfBoundsException("something else");
        update(io);
        assertEquals("something else", inputs.error);
        assertEquals(2, io.reports.size());
        io.camera.close();
    }

    /** A coprocessor that starts after the robot can send unreadable messages before the check. */
    @Test
    void theVersionErrorReplacesADecodeErrorThatCameFirst() {
        var io = new ScriptedCamera(name);
        for (int i = 0; i < 10; i++) {
            io.error = new IndexOutOfBoundsException("index " + i);
            update(io);
        }
        assertEquals("index 0", inputs.error);
        io.error = new UnsupportedOperationException("wrong version");
        update(io);
        assertEquals("wrong version", inputs.error);
        assertEquals(2, io.reports.size(), io.reports.toString());
        io.camera.close();
    }

    @Test
    void anErrorWithABlankMessageStillShows() {
        var io = new ScriptedCamera(name);
        io.error = new IllegalStateException(" ");
        update(io);
        assertTrue(inputs.error.contains("IllegalStateException"), inputs.error);
        assertEquals(1, io.reports.size());
        io.camera.close();
    }

    @Test
    void anotherErrorStartsTheWaitAgain() {
        var io = new ScriptedCamera(name);
        io.error = new IllegalStateException(); // no message: the class name must still show
        update(io);
        assertTrue(inputs.error.contains("IllegalStateException"), inputs.error);
        io.now += 5.0;
        update(io);
        io.error = null;
        io.now += 5.0;
        update(io);
        assertFalse(inputs.connected);
        io.camera.close();
    }

    @Test
    void aCenteredTargetAndNoTargetCanBeToldApart() {
        var io = new ScriptedCamera(name);
        io.frames = List.of(frame(target(0.0)));
        update(io);
        assertTrue(inputs.hasTarget);
        assertEquals(0.0, inputs.latestTargetObservation.tx().getDegrees(), 1e-9);

        io.frames = List.of(frame());
        update(io);
        assertFalse(inputs.hasTarget);
        io.camera.close();
    }

    @Test
    void theTargetClearsWhenAConnectedCameraStopsSendingFrames() {
        var io = new ScriptedCamera(name);
        io.frames = List.of(frame(target(12.0)));
        update(io);
        assertEquals(12.0, inputs.latestTargetObservation.tx().getDegrees(), 1e-9);

        io.frames = List.of();
        io.now += 0.1; // a loop or two between frames is normal
        update(io);
        assertTrue(inputs.hasTarget);

        io.now += 0.2;
        update(io);
        assertTrue(inputs.connected);
        assertFalse(inputs.hasTarget);
        assertEquals(0.0, inputs.latestTargetObservation.tx().getDegrees(), 1e-9);
        io.camera.close();
    }

    @Test
    void theTargetClearsWhenTheCameraIsUnplugged() throws InterruptedException {
        var io = new ScriptedCamera(name);
        io.frames = List.of(frame(target(12.0)));
        update(io);
        assertTrue(inputs.hasTarget);

        io.frames = List.of();
        Thread.sleep(700); // PhotonLib calls it disconnected 0.5 s after the last heartbeat
        io.updateInputs(inputs);
        assertFalse(inputs.connected);
        assertFalse(inputs.hasTarget);
        io.camera.close();
    }
}
