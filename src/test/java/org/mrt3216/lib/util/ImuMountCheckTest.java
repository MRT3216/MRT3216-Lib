// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.ImuMountCheck.Verdict;

class ImuMountCheckTest {
    private static final double DT = 0.02;

    /**
     * Drives a synthetic spinning run. The gyro sees it through the given yaw sign and a scale (0 for
     * a robot on a cart, where the wheels turn but nothing moves).
     */
    private static ImuMountCheck run(double yawSign, double scale) {
        ImuMountCheck check = new ImuMountCheck();
        for (int i = 0; i < 200; i++) {
            double t = i * DT;
            double omega = 2.0 * Math.sin(2 * Math.PI * t / 1.5);
            check.update(DT, omega, scale * yawSign * omega);
        }
        return check;
    }

    @Test
    void correctMountReadsOk() {
        ImuMountCheck check = run(1.0, 1.0);
        assertEquals(Verdict.OK, check.yawSense());
    }

    @Test
    void reversedYawIsWrong() {
        ImuMountCheck check = run(-1.0, 1.0);
        assertEquals(Verdict.WRONG, check.yawSense());
    }

    @Test
    void robotOnACartGivesNoEvidence() {
        // Wheels turn, the gyro does not move. Nothing is judged.
        ImuMountCheck check = run(1.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.yawSense());
    }

    @Test
    void resetForgetsEvidence() {
        ImuMountCheck check = run(-1.0, 1.0);
        check.reset();
        assertEquals(Verdict.UNKNOWN, check.yawSense());
    }
}
