// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.ImuMountCheck.Verdict;

class ImuMountCheckTest {
    private static final double DT = 0.02;

    /**
     * Drives a synthetic back-and-forth, sideways and spinning run, then sits still. The gyro sees
     * it through the given mount: yaw sign, the angle its X axis is turned from the robot's, its
     * resting pitch and roll, and a scale (0 for a robot on a cart, where the wheels turn but
     * nothing moves).
     */
    private static ImuMountCheck run(
            double yawSign, double turnedRad, double pitch, double roll, double scale) {
        ImuMountCheck check = new ImuMountCheck();
        double prevVx = 0.0;
        double prevVy = 0.0;
        for (int i = 0; i < 200; i++) {
            double t = i * DT;
            double vx = 3.0 * Math.sin(2 * Math.PI * t);
            double vy = 2.0 * Math.sin(2 * Math.PI * t * 0.7 + 1.0);
            double omega = 2.0 * Math.sin(2 * Math.PI * t / 1.5);
            double ax = (vx - prevVx) / DT;
            double ay = (vy - prevVy) / DT;
            prevVx = vx;
            prevVy = vy;
            // Gyro axes are the robot's rotated by turnedRad: rotate the vector the other way.
            double gx = Math.cos(turnedRad) * ax + Math.sin(turnedRad) * ay;
            double gy = -Math.sin(turnedRad) * ax + Math.cos(turnedRad) * ay;
            check.update(
                    DT, vx, vy, omega, scale * yawSign * omega, 0.0, 0.0, scale * gx, scale * gy);
        }
        for (int i = 0; i < 100; i++) { // sits still for two seconds
            check.update(DT, 0.0, 0.0, 0.0, 0.0, pitch, roll, 0.0, 0.0);
        }
        return check;
    }

    @Test
    void correctMountReadsOkEverywhere() {
        ImuMountCheck check = run(1.0, 0.0, 0.01, -0.01, 1.0);
        assertEquals(Verdict.OK, check.yawSense());
        assertEquals(Verdict.OK, check.accelDirection());
        assertEquals(Verdict.OK, check.levelAtRest());
    }

    @Test
    void reversedYawIsWrong() {
        ImuMountCheck check = run(-1.0, 0.0, 0.0, 0.0, 1.0);
        assertEquals(Verdict.WRONG, check.yawSense());
    }

    @Test
    void ninetyDegreeTurnedPigeonFailsAccelDirectionButNotYaw() {
        ImuMountCheck check = run(1.0, Math.PI / 2, 0.0, 0.0, 1.0);
        assertEquals(Verdict.WRONG, check.accelDirection());
        assertEquals(Verdict.OK, check.yawSense());
    }

    @Test
    void tippedOrFlippedMountFailsLevelCheck() {
        assertEquals(Verdict.WRONG, run(1.0, 0.0, Math.toRadians(20), 0.0, 1.0).levelAtRest());
        assertEquals(Verdict.WRONG, run(1.0, 0.0, 0.0, Math.PI, 1.0).levelAtRest());
    }

    @Test
    void robotOnACartGivesNoEvidence() {
        // Wheels turn, the gyro does not move. Nothing is judged, even with a tilted resting pose.
        ImuMountCheck check = run(1.0, 0.0, Math.toRadians(30), 0.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.yawSense());
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
        // A tilted, stationary chassis: wheel speed without gyro motion is not driving.
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }

    @Test
    void tiltedStationaryCartWithGravityInTheAccelerometerIsNotMotion() {
        ImuMountCheck check = new ImuMountCheck();
        // 30 degree tilt leaves about 4.9 m/s^2 of steady gravity in the horizontal reading.
        for (int i = 0; i < 300; i++) {
            check.update(DT, 1.0, 0.0, 0.0, 0.0, Math.toRadians(30), 0.0, 4.9, 0.0);
        }
        for (int i = 0; i < 100; i++) {
            check.update(DT, 0.0, 0.0, 0.0, 0.0, Math.toRadians(30), 0.0, 4.9, 0.0);
        }
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }

    @Test
    void levelCheckWaitsUntilTheRobotHasDriven() {
        ImuMountCheck check = new ImuMountCheck();
        for (int i = 0; i < 200; i++) {
            check.update(DT, 0.0, 0.0, 0.0, 0.0, Math.toRadians(30), 0.0, 0.0, 0.0);
        }
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }

    @Test
    void skippedLoopKeepsEvidenceAndDoesNotDifferenceAcrossTheGap() {
        ImuMountCheck check = run(1.0, 0.0, 0.0, 0.0, 1.0);
        check.skipLoop();
        assertEquals(Verdict.OK, check.yawSense());
        // A jump in wheel velocity right after the gap must not be read as hard acceleration.
        check.update(DT, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertEquals(Verdict.OK, check.accelDirection());
    }

    @Test
    void resetForgetsEvidence() {
        ImuMountCheck check = run(-1.0, 0.0, 0.0, 0.0, 1.0);
        check.reset();
        assertEquals(Verdict.UNKNOWN, check.yawSense());
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }
}
