// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Both sides of each limit of {@link CollisionDetector}, and readings that are not real numbers. The
 * robot stands level, so gravity is 1 g up unless a test says otherwise.
 */
class CollisionDetectorLimitsTest {
    private CollisionDetector detector = new CollisionDetector();

    /** The sideways push the robot feels, g. */
    private boolean push(double seconds, double g) {
        return detector.update(seconds, 0.0, g, 1.0, 0.0, 0.0, 1.0);
    }

    /** From rest to {@code g} within {@code seconds}. */
    private boolean step(double seconds, double g) {
        detector = new CollisionDetector();
        push(0.0, 0.0);
        return push(seconds, g);
    }

    @Test
    void aHitIsTwentyGPerSecondAndHalfAG() {
        assertFalse(step(0.04, 0.75), "19 g/s");
        assertTrue(step(0.04, 0.85), "21 g/s");
        assertFalse(step(0.01, 0.45), "45 g/s, but small");
        assertTrue(step(0.01, 0.55));
        assertTrue(step(0.01, -0.55), "from the other side");
    }

    @Test
    void theNextHitCountsAQuarterOfASecondLater() {
        assertTrue(step(0.02, 1.0));
        assertFalse(push(0.22, 1.0));
        assertFalse(push(0.24, 0.0), "0.22 s after the first");
        assertFalse(push(0.26, 0.0));
        assertTrue(push(0.28, 1.0), "0.26 s after the first");
        assertEquals(2, detector.hitCount());
    }

    @Test
    void aBumpIsRememberedForOneSecond() {
        assertFalse(detector.bumpedRecently(0.0), "never hit");
        assertTrue(step(0.02, 1.0));
        assertTrue(detector.bumpedRecently(0.98));
        assertFalse(detector.bumpedRecently(1.06));
    }

    @Test
    void readingsUpToAQuarterOfASecondApartAreCompared() {
        assertTrue(step(0.24, 6.0), "25 g/s");
        assertFalse(step(0.26, 7.0), "27 g/s, but too far apart");
        assertEquals(0.0, detector.lastJerkGPerSec());
    }

    /** Numbers that a computer holds exactly, right on every limit: they count. */
    @Test
    void aReadingExactlyOnEveryLimitCounts() {
        detector = new CollisionDetector(new CollisionDetector.Config(8.0, 2.0, 0.25, 1.0, 0.25));
        push(0.0, 0.0);
        assertTrue(push(0.25, 2.0), "8 g/s, 2 g, 0.25 s apart");
        assertTrue(push(0.5, 0.0), "0.25 s after the last hit");
        assertTrue(detector.bumpedRecently(1.5));
        assertEquals(2, detector.hitCount());
    }

    /** The same reading twice, or an old one: no time has passed, so there is no jerk. */
    @Test
    void readingsWithNoTimeBetweenThemAreNotCompared() {
        assertFalse(step(0.0, 5.0));
        assertEquals(0.0, detector.lastJerkGPerSec());
        assertFalse(step(-0.02, 5.0));
        assertEquals(0.0, detector.lastJerkGPerSec());
    }

    /** A drop onto a bumper or off a ramp is felt straight up. */
    @Test
    void aHitFromBelowCounts() {
        detector.update(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0);
        assertTrue(detector.update(0.02, 0.0, 0.0, 2.5, 0.0, 0.0, 1.0));
        assertArrayEquals(new double[] {0.0, 0.0, 1.5}, detector.lastImpactVectorG(), 1e-12);
    }

    /** What the hit changed, not what the robot felt anyway from speeding up. */
    @Test
    void theImpactIsTheChangeOnEveryAxis() {
        detector.update(0.0, 0.3, -0.2, 1.1, 0.0, 0.0, 1.0);
        assertTrue(detector.update(0.02, -0.6, 0.5, 0.9, 0.0, 0.0, 1.0));
        assertArrayEquals(new double[] {-0.9, 0.7, -0.2}, detector.lastImpactVectorG(), 1e-12);
    }

    /** On the side, upside down, nose up: gravity alone is no hit, whichever axis it is on. */
    @Test
    void gravityOnAnyAxisIsTakenOut() {
        double[][] gravity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
        for (int i = 0; i < gravity.length; i++) {
            double[] g = gravity[i];
            assertFalse(detector.update(i * 0.02, g[0], g[1], g[2], g[0], g[1], g[2]));
            assertEquals(0.0, detector.lastJerkGPerSec(), 1e-12);
        }
    }

    /** Any one bad number spoils a reading, and the next good one has nothing to compare with. */
    @Test
    void aReadingWithAnyBadNumberIsLeftOut() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            for (int i = 0; i < 7; i++) {
                String what = bad + " at place " + i;
                detector = new CollisionDetector();
                push(0.0, 0.0);
                double[] v = {0.02, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0};
                v[i] = bad;
                assertFalse(detector.update(v[0], v[1], v[2], v[3], v[4], v[5], v[6]), what);
                assertEquals(0.0, detector.lastJerkGPerSec(), what);
                assertFalse(push(0.04, 3.0), what);
                assertEquals(0.0, detector.lastJerkGPerSec(), what);
                assertTrue(push(0.06, 0.0), what);
            }
        }
    }

    /** Right side down: the left side is the upper one, and an accelerometer reads "up". */
    @Test
    void rollPutsPartOfGravityOnTheSide() {
        double[] g = CollisionDetector.gravityFromAttitude(Math.toRadians(30.0), 0.0);
        assertArrayEquals(new double[] {0.0, 0.5, Math.sqrt(0.75)}, g, 1e-12);
        g = CollisionDetector.gravityFromAttitude(Math.PI, 0.0);
        assertArrayEquals(new double[] {0.0, 0.0, -1.0}, g, 1e-12, "upside down");
    }
}
