// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** A wrong heading stays reported: at half a turn off, and while no tags are in view. */
class HeadingCheckStaysOnTest {
    private static final double LIMIT = Math.toRadians(5.0);
    private static final double TICK = 0.05;

    private final HeadingCheck check = HeadingCheck.defaults();
    private double now = 10.0;

    /** One loop per error, each with one solve that far from the robot's heading. */
    private void see(double... errorsDeg) {
        for (double error : errorsDeg) {
            now += TICK;
            check.addSample(now, Math.toRadians(error), 0.0);
            check.update(now);
        }
    }

    private void seeNothing(double seconds) {
        for (double end = now + seconds; now < end; ) {
            now += TICK;
            check.update(now);
        }
    }

    private double medianDeg() {
        return Math.toDegrees(check.medianErrorRad());
    }

    @Test
    void halfATurnOffIsReportedWithAnyNumberOfViews() {
        for (int i = 0; i < 10; i++) {
            see(179.0, -179.0);
            if (check.sampleCount() >= 5) {
                assertTrue(check.isMismatched(LIMIT), check.sampleCount() + " views");
                assertTrue(Math.abs(medianDeg()) >= 179.0 - 1e-6, "median " + medianDeg());
            }
        }
    }

    @Test
    void theMedianIsNeverMoreThanHalfATurn() {
        see(160.0, 170.0, -179.0, -179.0, -178.0);
        assertEquals(-179.0, medianDeg(), 1e-6);
    }

    /** A bad solve on the far side is as bad when it comes first as when it comes last. */
    @Test
    void fewBadSolvesDecideNothingInAnyOrder() {
        see(180.0, 2.0, -2.0, 1.0, -1.0, 0.0);
        assertEquals(0.0, medianDeg(), 1.01);
        check.clear();
        see(180.0, -178.0, 90.0, 1.0, 1.0, 1.0, 1.0);
        assertEquals(1.0, medianDeg(), 1e-6);
        check.clear();
        see(0.0, 2.0, 90.0, 179.0, -179.0, 179.0, -179.0);
        assertTrue(Math.abs(medianDeg()) >= 179.0 - 1e-6, "median " + medianDeg());
    }

    @Test
    void theMedianIsTheSameWhereverTheErrorsAre() {
        double[] around = {-3.0, 4.0, -1.0, 2.0, 1.0, -4.0};
        for (int turn = -180; turn < 180; turn += 7) {
            check.clear();
            for (double error : around) {
                see(turn + error);
            }
            double off = Math.IEEEremainder(medianDeg() - (turn + 0.0), 360.0);
            assertEquals(0.0, off, 1e-6, "around " + turn);
        }
    }

    @Test
    void aWrongHeadingStaysReportedWithNoTagsInView() {
        see(69.0, 69.0, 69.0, 69.0, 69.0, 69.0);
        assertTrue(check.isMismatched(LIMIT));
        seeNothing(30.0);
        assertEquals(0, check.sampleCount());
        assertTrue(check.isMismatched(LIMIT));
        assertEquals(69.0, medianDeg(), 1e-6, "the alert says how far off it is");
        // A glimpse is not enough to say that it is right now.
        see(0.0, 0.0, 0.0, 0.0);
        assertTrue(check.isMismatched(LIMIT));
        assertEquals(69.0, medianDeg(), 1e-6);
        see(0.0);
        assertFalse(check.isMismatched(LIMIT), "enough new views agree");
        seeNothing(30.0);
        assertFalse(check.isMismatched(LIMIT));
    }

    @Test
    void settingTheHeadingEndsIt() {
        see(69.0, 69.0, 69.0, 69.0, 69.0, 69.0);
        seeNothing(2.0);
        check.clear();
        assertFalse(check.isMismatched(LIMIT));
        assertTrue(Double.isNaN(check.medianErrorRad()));
        seeNothing(2.0);
        assertFalse(check.isMismatched(LIMIT));
    }

    /** Vision refuses solves by this: a time to trust the heading may only come from enough views. */
    @Test
    void anOldAgreementIsNotANewOne() {
        see(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertEquals(now, check.newestAgreementSecs(LIMIT), 1e-9);
        seeNothing(2.0);
        see(0.0);
        assertFalse(check.isMismatched(LIMIT));
        assertEquals(Double.NEGATIVE_INFINITY, check.newestAgreementSecs(LIMIT), "one view");
    }

    @Test
    void anErrorThatIsNoNumberIsNotAView() {
        see(20.0, 20.0, 20.0, 20.0, Double.NaN);
        assertEquals(4, check.sampleCount());
        assertFalse(check.isMismatched(LIMIT));
        see(20.0, Double.NaN);
        assertEquals(20.0, medianDeg(), 1e-6);
    }
}
