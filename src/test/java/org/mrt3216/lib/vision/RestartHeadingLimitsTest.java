// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * {@link RestartHeading} exactly at its limits, with errors around half a turn and with a fast
 * camera. The Driver Station is there at time 0, and the times are ones a computer holds exactly.
 */
class RestartHeadingLimitsTest {
    private static final double OFF_RAD = 0.5;

    private final RestartHeading restart = new RestartHeading();

    RestartHeadingLimitsTest() {
        loop(0.0);
    }

    private void loop(double now) {
        restart.update(now, true, true, true);
    }

    private void solvesAt(double... times) {
        for (double time : times) {
            loop(time);
            restart.addSample(time, OFF_RAD, 0.0);
        }
    }

    @Test
    void aSolveThatIsExactlyOneSecondOldStillCounts() {
        solvesAt(0.25, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2);
        loop(1.25);
        assertTrue(restart.correction().isPresent());
        loop(1.26);
        assertFalse(restart.correction().isPresent(), "older");
    }

    @Test
    void halfAMinuteAfterTheRestartIsStillInTime() {
        solvesAt(29.1, 29.2, 29.3, 29.4, 29.5, 29.6, 29.7, 29.8, 29.9, 30.0);
        assertTrue(restart.correction().isPresent());
        loop(30.01);
        assertFalse(restart.correction().isPresent(), "later");
    }

    @Test
    void solvesOverExactlyHalfASecondAreEnough() {
        solvesAt(0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.75);
        assertTrue(restart.correction().isPresent());
    }

    /** Only frames closer together than 15 ms are of the same moment. */
    @Test
    void framesExactlyFifteenMillisecondsApartAreTwoMoments() {
        assertEquals(0.015, 0.03 - 0.015, 0.0, "exactly");
        solvesAt(0.015, 0.03, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8);
        assertTrue(restart.correction().isPresent());
    }

    @Test
    void aCameraClockMayBeAheadByExactlyTwentyMilliseconds() {
        assertEquals(0.02, 0.04 - 0.02, 0.0, "exactly");
        loop(0.02);
        restart.addSample(0.04, OFF_RAD, 0.0);
        solvesAt(0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9);
        assertTrue(restart.correction().isPresent());
    }

    /** 179.5 degrees to the left and to the right are one degree apart. */
    @Test
    void solvesOnBothSidesOfHalfATurnAgree() {
        for (int i = 1; i <= 11; i++) {
            loop(0.06 * i);
            restart.addSample(0.06 * i, Math.toRadians(i <= 5 ? 179.5 : -179.5), 0.0);
        }
        double turn = Math.toDegrees(restart.correction().orElseThrow());
        assertEquals(-179.5, turn, 1e-6, "the middle one, the short way round");
    }

    /** Each frame of a 100 Hz camera is close to the one before it, and yet time goes on. */
    @Test
    void aFastCameraShowsManyMoments() {
        for (int i = 1; i <= 60; i++) {
            solvesAt(0.01 * i);
        }
        assertTrue(restart.correction().isPresent());
    }
}
