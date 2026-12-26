// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.math.geometry.Transform3d;

/** The stalled-camera alert's rules (Vision itself needs the logger, so only its pure parts). */
class VisionFrameWatchTest {
    private static VisionIOInputs frames(double... timestamps) {
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames = new FrameObservation[timestamps.length];
        for (int i = 0; i < timestamps.length; i++) {
            inputs.frames[i] = new FrameObservation(timestamps[i], false, Transform3d.ZERO, 0.0);
        }
        return inputs;
    }

    @Test
    void newestFrameTimestampKeepsTheNewestEverSeen() {
        double now = 6.0;
        assertTrue(Double.isNaN(Vision.newestFrameTimestamp(frames(), Double.NaN, now)));
        assertEquals(5.1, Vision.newestFrameTimestamp(frames(5.0, 5.1), Double.NaN, now), 1e-9);
        assertEquals(5.1, Vision.newestFrameTimestamp(frames(), 5.1, now), 1e-9);
        assertEquals(5.1, Vision.newestFrameTimestamp(frames(4.0), 5.1, now), 1e-9);
    }

    @Test
    void aFutureTimestampCannotHideAStall() {
        double now = 6.0;
        assertEquals(5.1, Vision.newestFrameTimestamp(frames(99.0), 5.1, now), 1e-9);
        assertEquals(5.1, Vision.newestFrameTimestamp(frames(6.05), 5.1, now), 1e-9);
        assertEquals(6.01, Vision.newestFrameTimestamp(frames(6.01), 5.1, now), 1e-9); // jitter
        assertTrue(Double.isNaN(Vision.newestFrameTimestamp(frames(99.0), Double.NaN, now)));
        // Nor hide the good frame that came with it.
        assertEquals(5.9, Vision.newestFrameTimestamp(frames(99.0, 5.9), 5.1, now), 1e-9);
    }

    @Test
    void stalledOnlyWhenConnectedAfterAFirstFrameAndPastTheTimeout() {
        assertFalse(Vision.isStalled(true, Double.NaN)); // never sent a frame (e.g. Limelight IO)
        assertFalse(Vision.isStalled(true, 1.0));
        assertFalse(Vision.isStalled(true, Vision.FRAME_TIMEOUT_SECS)); // longer than, not as long as
        assertTrue(Vision.isStalled(true, Vision.FRAME_TIMEOUT_SECS + 0.1));
        assertFalse(Vision.isStalled(false, 10.0)); // the disconnected alert covers this
    }
}
