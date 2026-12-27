// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.ImuMountCheck.Verdict;

/**
 * How much evidence {@link ImuMountCheck} needs, tried on both sides of each limit: too little and a
 * good mount raises the alarm, too much and a bad one never does. Loops of 20 ms, rad/s.
 */
class ImuMountCheckLimitsTest {
    private static final double DT = 0.02;

    private ImuMountCheck check = new ImuMountCheck();

    private void turn(double seconds, double wheelOmega, double gyroOmega) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            check.update(DT, wheelOmega, gyroOmega);
        }
    }

    @Test
    void aSlowTurnIsNoEvidenceOnEitherSide() {
        turn(5.0, 0.7, -0.7);
        turn(5.0, 3.0, -0.7); // the gyro hardly moves: the wheels slip or are off the floor
        turn(5.0, 0.7, -3.0); // the wheels hardly turn: something pushes the robot around
        assertEquals(Verdict.UNKNOWN, check.yawSense());
        turn(1.0, 0.9, -0.9);
        assertEquals(Verdict.WRONG, check.yawSense());
    }

    @Test
    void halfASecondOfTurningDecides() {
        turn(0.4, 2.0, -2.0);
        assertEquals(Verdict.UNKNOWN, check.yawSense());
        turn(0.2, 2.0, -2.0);
        assertEquals(Verdict.WRONG, check.yawSense());

        check = new ImuMountCheck();
        turn(0.4, -2.0, -2.0);
        assertEquals(Verdict.UNKNOWN, check.yawSense());
        turn(0.2, -2.0, -2.0);
        assertEquals(Verdict.OK, check.yawSense());
    }

    /** Seconds, not loops: a slow loop counts for as long as it took. */
    @Test
    void evidenceIsMeasuredInTime() {
        for (int i = 0; i < 6; i++) {
            check.update(0.1, 2.0, -2.0);
        }
        assertEquals(Verdict.WRONG, check.yawSense());
    }

    @Test
    void mixedEvidenceDecidesNothingUntilOneSideHasThreeTimesTheOther() {
        turn(1.0, 2.0, 2.0);
        turn(2.8, 2.0, -2.0);
        assertEquals(Verdict.UNKNOWN, check.yawSense());
        turn(0.4, 2.0, -2.0);
        assertEquals(Verdict.WRONG, check.yawSense());

        check = new ImuMountCheck();
        turn(1.0, 2.0, -2.0);
        turn(2.8, 2.0, 2.0);
        assertEquals(Verdict.UNKNOWN, check.yawSense());
        turn(0.4, 2.0, 2.0);
        assertEquals(Verdict.OK, check.yawSense());
    }

    @Test
    void aLoopThatTookNoTimeIsIgnored() {
        turn(1.0, 2.0, 2.0);
        for (double dt : new double[] {0.0, -0.02, Double.NaN}) {
            check.update(dt, 2.0, -2.0);
        }
        assertEquals(Verdict.OK, check.yawSense());
    }
}
