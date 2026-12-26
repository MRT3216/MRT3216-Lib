// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayDeque;
import java.util.List;
import java.util.Queue;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO.GyroIOInputs;

/** The Pigeon's connected debounce and yaw sample rules, on a hand-set clock. */
class GyroStatusFilterTest {
    private final FakeMathClock clock = new FakeMathClock();
    private final GyroStatusFilter filter = new GyroStatusFilter();
    private final GyroIOInputs inputs = new GyroIOInputs();
    private final Queue<Double> timestamps = new ArrayDeque<>();
    private final Queue<Double> yawDegrees = new ArrayDeque<>();
    private final Queue<Double> frameTimes = new ArrayDeque<>();

    @AfterEach
    void restoreClock() {
        clock.close();
    }

    /** One loop at {@code secs} after the start, with two samples queued. */
    private void loop(double secs, boolean allOk, boolean yawOk) {
        loop(secs, allOk, yawOk, allOk);
    }

    private void loop(double secs, boolean allOk, boolean yawOk, boolean yawVelocityOk) {
        clock.nowSecs = 100.0 + secs;
        timestamps.addAll(List.of(1.0, 2.0));
        yawDegrees.addAll(List.of(10.0, 20.0));
        frameTimes.addAll(List.of(secs - 0.01, secs - 0.005));
        filter.update(
                inputs, allOk, yawOk, yawVelocityOk, timestamps, yawDegrees, frameTimes, secs - 0.005);
        assertTrue(frameTimes.isEmpty());
        assertTrue(timestamps.isEmpty());
        assertTrue(yawDegrees.isEmpty());
    }

    @Test
    void lateYawVelocityKeepsSamplesAndConnection() {
        loop(0.0, true, true);
        loop(0.02, false, true);
        assertTrue(inputs.connected);
        assertArrayEquals(new double[] {1.0, 2.0}, inputs.odometryYawTimestamps);
        assertEquals(2, inputs.odometryYawPositions.length);
        assertEquals(20.0, inputs.odometryYawPositions[1].getDegrees(), 1e-9);
    }

    @Test
    void lateYawVelocityIsInvalidAtOnceWhileStillConnected() {
        loop(0.0, true, true);
        assertTrue(inputs.yawVelocityValid);
        loop(0.02, false, true);
        assertTrue(inputs.connected);
        assertFalse(inputs.yawVelocityValid);
        loop(0.04, true, true);
        assertTrue(inputs.yawVelocityValid);
    }

    @Test
    void lateYawAloneKeepsTheYawVelocity() {
        loop(0.0, true, true);
        loop(0.02, false, false, true);
        assertTrue(inputs.yawVelocityValid);
    }

    @Test
    void badYawDropsSamplesAtOnceWhileStillConnected() {
        loop(0.0, true, true);
        loop(0.02, false, false);
        assertTrue(inputs.connected);
        assertEquals(0, inputs.odometryYawTimestamps.length);
        assertEquals(0, inputs.odometryYawPositions.length);
    }

    /** Told by the frame each sample came from, whichever loop it is read in. */
    @Test
    void samplesFromBeforeADropoutOrARebootAreNotNew() {
        loop(0.0, true, true);
        assertArrayEquals(new boolean[] {true, true}, inputs.odometryYawIsNew);

        loop(0.1, false, false); // the newest frame: 0.095
        assertEquals(0, inputs.odometryYawIsNew.length);
        frames(0.095, 0.095, 0.12);
        assertArrayEquals(new boolean[] {false, false, true}, inputs.odometryYawIsNew);
        frames(0.095, 0.12, 0.14);
        assertArrayEquals(new boolean[] {false, true, true}, inputs.odometryYawIsNew);

        inputs.resetOccurred = true;
        frames(0.14, 0.15, 0.16);
        assertArrayEquals(new boolean[] {false, false, false}, inputs.odometryYawIsNew);
        inputs.resetOccurred = false;
        frames(0.15, 0.16, 0.161);
        assertArrayEquals(new boolean[] {false, false, true}, inputs.odometryYawIsNew);
    }

    /** Phoenix gives the last frame's time for as long as the Pigeon is silent; this does not rely on it. */
    @Test
    void aFrameTimeThatGoesBackDoesNotMakeOldSamplesNew() {
        loop(0.1, true, true); // the newest frame: 0.095
        for (double failedRead : new double[] {0.095, 0.0}) {
            filter.update(
                    inputs, false, false, false, timestamps, yawDegrees, frameTimes, failedRead);
        }
        frames(0.09, 0.095, 0.3);
        assertArrayEquals(new boolean[] {false, false, true}, inputs.odometryYawIsNew);
    }

    /** A good loop with one sample of each frame. */
    private void frames(double... times) {
        for (double time : times) {
            timestamps.add(time);
            yawDegrees.add(1.0);
            frameTimes.add(time);
        }
        filter.update(
                inputs, true, true, true, timestamps, yawDegrees, frameTimes, times[times.length - 1]);
    }

    @Test
    void aGyroThatWasNeverReadIsNotConnected() {
        GyroIO.GyroIOInputs unread = new GyroIO.GyroIOInputs();
        assertFalse(unread.connected);
        assertFalse(unread.connectedRaw);
    }

    /** A wire that fails for one loop at a time never clears the debounced flag. */
    @Test
    void theRawLinkShowsEveryDropout() {
        int dropouts = 0;
        for (int i = 0; i < 20; i++) {
            boolean ok = i % 5 != 4;
            loop(i * 0.02, ok, ok);
            assertTrue(inputs.connected);
            assertEquals(ok, inputs.connectedRaw);
            dropouts += inputs.connectedRaw ? 0 : 1;
        }
        assertEquals(4, dropouts);
    }

    /** The overall check, not the yaw's or the turn rate's own: each differs from it once here. */
    @Test
    void theRawLinkFollowsTheOverallCheckOnly() {
        loop(0.0, true, true, true);
        loop(0.02, false, true, true);
        assertFalse(inputs.connectedRaw);
        assertTrue(inputs.connected);
        assertTrue(inputs.yawVelocityValid);
        assertEquals(2, inputs.odometryYawPositions.length);

        loop(0.04, true, false, false);
        assertTrue(inputs.connectedRaw);
        assertTrue(inputs.connected);
        assertFalse(inputs.yawVelocityValid);
        assertEquals(0, inputs.odometryYawPositions.length);
    }

    @Test
    void sustainedFailureDisconnectsAfterHalfASecond() {
        loop(0.0, true, true);
        loop(0.02, false, true);
        loop(0.49, false, true);
        assertTrue(inputs.connected);
        loop(0.51, false, true);
        assertFalse(inputs.connected);
        // Back at once when the signals return.
        loop(0.53, true, true);
        assertTrue(inputs.connected);
    }
}
