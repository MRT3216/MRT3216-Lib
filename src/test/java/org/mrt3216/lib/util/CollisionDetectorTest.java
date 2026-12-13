// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class CollisionDetectorTest {
    private static final double DT = 0.02;
    private static final double[] FLAT = {0.0, 0.0, 1.0};

    private static boolean feed(
            CollisionDetector d, double t, double x, double y, double z, double[] g) {
        return d.update(t, x + g[0], y + g[1], z + g[2], g[0], g[1], g[2]);
    }

    @Test
    void sideHitIsDetectedOnce() {
        CollisionDetector d = new CollisionDetector();
        for (int i = 0; i < 10; i++) {
            assertFalse(feed(d, i * DT, 0, 0, 0, FLAT));
        }
        // 0.9 g sideways inside one loop: 45 g/s.
        assertTrue(feed(d, 10 * DT, 0, 0.9, 0, FLAT));
        // The spike decays over the next loops; none of it counts again (cooldown).
        assertFalse(feed(d, 11 * DT, 0, 0.9, 0, FLAT));
        assertFalse(feed(d, 12 * DT, 0, 0.0, 0, FLAT));
        assertEquals(1, d.hitCount());
        assertEquals(0.9, d.lastImpactVectorG()[1], 1e-9);
        assertTrue(d.bumpedRecently(12 * DT));
        assertFalse(d.bumpedRecently(12 * DT + 2.0));
    }

    @Test
    void hardStraightAccelerationIsNotAHit() {
        CollisionDetector d = new CollisionDetector();
        // Ramp to 1.2 g forward over 0.3 s: 4 g/s.
        for (int i = 0; i <= 15; i++) {
            assertFalse(feed(d, i * DT, 1.2 * i / 15.0, 0, 0, FLAT));
        }
        assertEquals(0, d.hitCount());
        assertEquals(4.0, d.lastJerkGPerSec(), 0.5);
    }

    @Test
    void tiltedRobotReadsNoHitAndAHitStillCounts() {
        double[] g = CollisionDetector.gravityFromAttitude(Math.toRadians(20), Math.toRadians(15));
        CollisionDetector d = new CollisionDetector();
        for (int i = 0; i < 10; i++) {
            assertFalse(feed(d, i * DT, 0, 0, 0, g));
        }
        // The robot tips onto the tilt: gravity changes with it, the reading follows. No hit.
        double[] g2 = CollisionDetector.gravityFromAttitude(Math.toRadians(21), Math.toRadians(15));
        assertFalse(feed(d, 10 * DT, 0, 0, 0, g2));
        assertTrue(feed(d, 11 * DT, 0.8, 0, 0, g2));
    }

    @Test
    void gravityVectorOfAFlatRobotIsUp() {
        double[] g = CollisionDetector.gravityFromAttitude(0, 0);
        assertEquals(1.0, g[2], 1e-12);
        assertEquals(0.0, g[0], 1e-12);
        double[] noseUp = CollisionDetector.gravityFromAttitude(0, Math.toRadians(30));
        assertEquals(-0.5, noseUp[0], 1e-9);
    }

    @Test
    void nanReadingIsIgnoredAndBreaksTheChain() {
        CollisionDetector d = new CollisionDetector();
        feed(d, 0.00, 0, 0, 0, FLAT);
        assertFalse(d.update(0.02, Double.NaN, 0, 1, 0, 0, 1));
        // The next good reading has no previous sample, so even a big step is not a hit.
        assertFalse(feed(d, 0.04, 0, 3.0, 0, FLAT));
        assertEquals(0, d.hitCount());
        assertEquals(0.0, d.lastJerkGPerSec(), 0.0);
        assertTrue(feed(d, 0.06, 0, 0, 0, FLAT)); // a real step afterwards still counts
    }

    @Test
    void aFailedRefreshBreaksTheChainSoRecoveryIsNotAHit() {
        CollisionDetector d = new CollisionDetector();
        feed(d, 0.00, 0, 0, 0, FLAT);
        feed(d, 0.02, 0, 0, 0, FLAT);
        d.reportInvalid(); // gyro status failed this loop, well inside maxGapSecs
        assertEquals(0.0, d.lastJerkGPerSec(), 0.0);
        // Back within the gap limit, reading far from the pre-outage value: still no hit.
        assertFalse(feed(d, 0.06, 0, 0.9, 0, FLAT));
        assertEquals(0, d.hitCount());
        assertEquals(0.0, d.lastJerkGPerSec(), 0.0);
        // The chain restarts from that reading, so a real step afterwards counts.
        assertTrue(feed(d, 0.08, 0, 0, 0, FLAT));
        assertEquals(1, d.hitCount());
    }

    @Test
    void aLongGapDoesNotMakeAHit() {
        CollisionDetector d = new CollisionDetector();
        feed(d, 0.0, 0, 0, 0, FLAT);
        assertFalse(feed(d, 1.0, 0, 2.0, 0, FLAT));
    }

    @Test
    void smallTwitchBelowMinimumImpactIsNotAHit() {
        CollisionDetector d = new CollisionDetector();
        feed(d, 0.0, 0, 0, 0, FLAT);
        // 0.45 g in one loop is 22 g/s, over the jerk threshold but under the 0.5 g minimum.
        assertFalse(feed(d, DT, 0, 0.45, 0, FLAT));
    }

    @Test
    void secondHitAfterTheCooldownCounts() {
        CollisionDetector d = new CollisionDetector();
        feed(d, 0.0, 0, 0, 0, FLAT);
        assertTrue(feed(d, DT, 0.9, 0, 0, FLAT));
        feed(d, 2 * DT, 0, 0, 0, FLAT);
        feed(d, 1.02, 0, 0, 0, FLAT);
        assertTrue(feed(d, 1.04, 0, 0.9, 0, FLAT));
        assertEquals(2, d.hitCount());
    }
}
