// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class HeadingCheckTest {
    private static final double LIMIT = Math.toRadians(5.0);

    private static void addSamples(HeadingCheck check, double start, double visionDeg, double robotDeg, int count) {
        for (int i = 0; i < count; i++) {
            check.addSample(start + i * 0.05, Math.toRadians(visionDeg), Math.toRadians(robotDeg));
        }
    }

    @Test
    void noVerdictWithTooFewSamples() {
        HeadingCheck check = HeadingCheck.defaults();
        addSamples(check, 0.0, 30.0, 0.0, 4);
        check.update(0.2);
        assertTrue(Double.isNaN(check.medianErrorRad()));
        assertFalse(check.isMismatched(LIMIT));
    }

    @Test
    void agreeingHeadingIsNotAMismatch() {
        HeadingCheck check = HeadingCheck.defaults();
        addSamples(check, 0.0, 91.0, 90.0, 10);
        check.update(0.5);
        assertEquals(Math.toRadians(1.0), check.medianErrorRad(), 1e-9);
        assertFalse(check.isMismatched(LIMIT));
    }

    @Test
    void robotBootedFacingTheWrongWayIsAMismatch() {
        HeadingCheck check = HeadingCheck.defaults();
        // Gyro says 0 deg, vision says the robot faces 180 deg (e.g. red alliance, never reset).
        addSamples(check, 0.0, 180.0, 0.0, 10);
        check.update(0.5);
        assertTrue(check.isMismatched(LIMIT));
    }

    @Test
    void oneBadSolveDoesNotRaiseTheAlert() {
        HeadingCheck check = HeadingCheck.defaults();
        addSamples(check, 0.0, 0.5, 0.0, 6);
        check.addSample(0.31, Math.toRadians(40.0), 0.0);
        check.update(0.4);
        assertFalse(check.isMismatched(LIMIT));
    }

    @Test
    void errorsWrapAcrossPlusMinus180() {
        HeadingCheck check = HeadingCheck.defaults();
        addSamples(check, 0.0, 179.0, -179.0, 6);
        check.update(0.3);
        assertEquals(Math.toRadians(-2.0), check.medianErrorRad(), 1e-9);
        assertFalse(check.isMismatched(LIMIT));
    }

    @Test
    void oldSamplesAgeOut() {
        HeadingCheck check = HeadingCheck.defaults();
        addSamples(check, 0.0, 30.0, 0.0, 10);
        check.update(5.0);
        assertEquals(0, check.sampleCount());
        assertFalse(check.isMismatched(LIMIT));
    }

    @Test
    void outOfOrderSamplesStillAgeOut() {
        HeadingCheck check = HeadingCheck.defaults();
        check.addSample(2.0, 0.0, 0.0);
        check.addSample(0.5, 0.0, 0.0); // older sample from a slower camera, added later
        check.update(2.2);
        assertEquals(1, check.sampleCount());
    }

    @Test
    void theNewestAgreementIsTheNewestSolveThatAgrees() {
        double limit = Math.toRadians(5.0);
        HeadingCheck check = new HeadingCheck(1.0, 5);
        for (double t : new double[] {10.0, 10.3, 10.2, 10.1}) { // cameras report out of order
            check.addSample(t, Math.toRadians(-4.0), 0.0);
        }
        assertEquals(Double.NEGATIVE_INFINITY, check.newestAgreementSecs(limit), "too few");
        check.addSample(10.4, Math.toRadians(-90.0), 0.0);
        check.addSample(10.5, Math.toRadians(90.0), 0.0);
        assertEquals(10.3, check.newestAgreementSecs(limit), "two newer ones disagree");
        for (int i = 0; i < 5; i++) {
            check.addSample(10.6, Math.toRadians(-90.0), 0.0);
        }
        assertEquals(Double.NEGATIVE_INFINITY, check.newestAgreementSecs(limit), "most disagree");
    }

    /** One second and five solves, written out: Vision's alert and trust in the heading use these. */
    @Test
    void theDefaultsAreFiveSolvesWithinOneSecond() {
        HeadingCheck check = HeadingCheck.defaults();
        addSamples(check, 10.0, 30.0, 0.0, 4);
        check.update(10.2);
        assertFalse(check.isMismatched(LIMIT), "four solves");
        check.addSample(10.5, Math.toRadians(30.0), 0.0);
        assertTrue(check.isMismatched(LIMIT), "five solves");

        check.update(11.0);
        assertEquals(5, check.sampleCount(), "the oldest is exactly a second old");
        check.update(11.01);
        assertEquals(4, check.sampleCount());
        assertFalse(check.isMismatched(LIMIT));
        check.update(11.49);
        assertEquals(1, check.sampleCount());
        check.update(11.51);
        assertEquals(0, check.sampleCount());
    }

    @Test
    void theMedianIsTheMiddleErrorWhateverTheOrder() {
        HeadingCheck check = new HeadingCheck(1.0, 3);
        double[] errors = {3.0, -40.0, 1.0, 2.0, 50.0};
        for (double error : errors) {
            check.addSample(10.0, Math.toRadians(error), 0.0);
        }
        assertEquals(Math.toRadians(2.0), check.medianErrorRad(), 1e-9);
        check.addSample(10.0, Math.toRadians(4.0), 0.0);
        assertEquals(Math.toRadians(2.5), check.medianErrorRad(), 1e-9, "even: between 2 and 3");
    }

    @Test
    void aHeadingOffEitherWayIsAMismatchOnlyBeyondTheLimit() {
        for (double sign : new double[] {-1.0, 1.0}) {
            HeadingCheck check = new HeadingCheck(1.0, 1);
            check.addSample(10.0, sign * 0.1, 0.0);
            assertFalse(check.isMismatched(0.1), "at the limit");
            assertEquals(10.0, check.newestAgreementSecs(0.1), "at the limit it still agrees");
            assertTrue(check.isMismatched(0.09));
            assertEquals(Double.NEGATIVE_INFINITY, check.newestAgreementSecs(0.09));
        }
    }
}
