// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.ImuMountCheck.Verdict;

/**
 * How much evidence {@link ImuMountCheck} needs, tried on both sides of each limit: too little and a
 * good mount raises the alarm, too much and a bad one never does. Loops of 20 ms, m/s and rad/s.
 */
class ImuMountCheckLimitsTest {
    private static final double DT = 0.02;

    private ImuMountCheck check = new ImuMountCheck();
    private double vx = 0.0;

    // --- Yaw sense ----------------------------------------------------------------------------

    private void turn(double seconds, double wheelOmega, double gyroOmega) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            check.update(DT, 0.0, 0.0, wheelOmega, gyroOmega, 0.0, 0.0, 0.0, 0.0);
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
            check.update(0.1, 0.0, 0.0, 2.0, -2.0, 0.0, 0.0, 0.0, 0.0);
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
            // Wheels that jump in no time would be an endless acceleration.
            check.update(dt, 5.0, 0.0, 2.0, 2.0, 0.0, 0.0, -5.0, 0.0);
        }
        accelerate(1.0, 5.0, 5.0, 0.0);
        assertEquals(Verdict.OK, check.accelDirection());
        assertEquals(Verdict.OK, check.yawSense());
    }

    // --- Acceleration direction ---------------------------------------------------------------

    /** The wheels speed up forward at {@code wheel}; the gyro feels this much, turned left. */
    private void accelerate(double seconds, double wheel, double gyro, double turnedDegrees) {
        double gx = gyro * Math.cos(Math.toRadians(turnedDegrees));
        double gy = gyro * Math.sin(Math.toRadians(turnedDegrees));
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            vx += wheel * DT;
            check.update(DT, vx, 0.0, 0.0, 0.0, 0.0, 0.0, gx, gy);
        }
    }

    @Test
    void gentleAccelerationIsNoEvidence() {
        accelerate(3.0, 1.5, 1.5, 0.0);
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
        accelerate(3.0, 2.5, 2.5, 0.0);
        assertEquals(Verdict.OK, check.accelDirection());
    }

    @Test
    void aGyroThatHardlyFeelsItIsNoEvidence() {
        accelerate(3.0, 5.0, 0.3, 90.0);
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
        accelerate(3.0, 5.0, 0.7, 90.0);
        assertEquals(Verdict.WRONG, check.accelDirection());
    }

    @Test
    void aMountMayLookFortyFiveDegreesOffButNoMore() {
        for (double side : new double[] {1.0, -1.0}) {
            check = new ImuMountCheck();
            accelerate(2.0, 5.0, 5.0, side * 40.0);
            assertEquals(Verdict.OK, check.accelDirection());
            check = new ImuMountCheck();
            accelerate(2.0, 5.0, 5.0, side * 50.0);
            assertEquals(Verdict.WRONG, check.accelDirection());
        }
    }

    /** Four small steps up and one down, over and over: big in every loop, but no driving. */
    @Test
    void shakingWheelsAreNoEvidence() {
        for (int i = 0; i < 500; i++) {
            vx += i % 5 == 4 ? -0.2 : 0.05;
            check.update(DT, vx, 0.0, 0.0, 0.0, 0.0, 0.0, 0.8, 0.0);
        }
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
    }

    /** The wheels' speed after each gap has nothing to do with the one before it. */
    @Test
    void gapsInTheReadingsAreNotAccelerations() {
        for (int gap = 0; gap < 10; gap++) {
            check.skipLoop();
            vx = gap % 2 == 0 ? 3.0 : 0.0;
            for (int i = 0; i < 20; i++) {
                check.update(DT, vx, 0.0, 0.0, 0.0, 0.0, 0.0, gap % 2 == 0 ? -1.0 : 1.0, 0.0);
            }
        }
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
    }

    // --- Level at rest ------------------------------------------------------------------------

    /** Drives with the gyro feeling it, so that the level check may start. */
    private void drive() {
        for (int i = 0; i < 10; i++) {
            check.update(DT, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0);
        }
    }

    private void rest(double seconds, double pitchDegrees, double rollDegrees) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            check.update(
                    DT,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    Math.toRadians(pitchDegrees),
                    Math.toRadians(rollDegrees),
                    0.0,
                    0.0);
        }
    }

    /** Between 5 and 10 degrees the floor may be to blame: no verdict. */
    @Test
    void theTiltLimitsAreFiveAndTenDegreesEitherWay() {
        double[] tilts = {0.0, 4.5, 5.5, 9.5, 10.5, 180.0, 357.0};
        Verdict[] expected = {
            Verdict.OK, Verdict.OK, Verdict.UNKNOWN, Verdict.UNKNOWN, Verdict.WRONG, Verdict.WRONG, Verdict.OK
        };
        for (int i = 0; i < tilts.length; i++) {
            for (double tilt : new double[] {tilts[i], -tilts[i]}) {
                check = new ImuMountCheck();
                drive();
                rest(1.5, tilt, 0.0);
                assertEquals(expected[i], check.levelAtRest(), "pitch " + tilt);
                check = new ImuMountCheck();
                drive();
                rest(1.5, 0.0, tilt);
                assertEquals(expected[i], check.levelAtRest(), "roll " + tilt);
            }
        }
    }

    @Test
    void theTiltIsJudgedAfterOneSecondOfRestInOnePiece() {
        drive();
        rest(0.9, 0.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
        rest(0.2, 0.0, 0.0);
        assertEquals(Verdict.OK, check.levelAtRest());

        check = new ImuMountCheck();
        for (int i = 0; i < 4; i++) {
            drive();
            rest(0.6, 0.0, 0.0);
        }
        assertEquals(Verdict.UNKNOWN, check.levelAtRest(), "short stops do not add up");
        check.skipLoop();
        rest(0.6, 0.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest(), "nothing known in between");
        rest(0.6, 0.0, 0.0);
        assertEquals(Verdict.OK, check.levelAtRest());
    }

    /** Creeping, or being turned by hand, is not rest. */
    @Test
    void aRobotThatStillMovesALittleIsNotAtRest() {
        drive();
        for (int i = 0; i < 100; i++) {
            check.update(DT, 0.1, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0);
        }
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
        for (int i = 0; i < 100; i++) {
            check.update(DT, 0.0, 0.0, 0.0, -0.1, 0.5, 0.0, 0.0, 0.0);
        }
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }

    /** The wheels at {@code speed} with the gyro turning, then a rest on a 30 degree slope. */
    private Verdict afterMoving(double speed, double gyroOmega) {
        check = new ImuMountCheck();
        for (int i = 0; i < 50; i++) {
            check.update(DT, 0.0, speed, 0.0, gyroOmega, 0.0, 0.0, 0.0, 0.0);
        }
        rest(1.5, 30.0, 0.0);
        return check.levelAtRest();
    }

    @Test
    void drivingMeansHalfAMeterPerSecondWithTheGyroMoving() {
        assertEquals(Verdict.UNKNOWN, afterMoving(0.4, 1.0), "too slow");
        assertEquals(Verdict.UNKNOWN, afterMoving(3.0, 0.5), "a robot on a cart");
        assertEquals(Verdict.WRONG, afterMoving(0.6, 1.0));
        assertEquals(Verdict.WRONG, afterMoving(0.6, -1.0));
    }

    /** A push of 1 m/s^2 is still felt as motion a third of a second after it began. */
    @Test
    void aLongPushStillCountsAsMotion() {
        rest(0.1, 0.0, 0.0);
        for (int i = 0; i < 20; i++) {
            double speed = i < 15 ? 0.0 : 1.0; // the wheels only get going at the end
            check.update(DT, speed, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
        }
        rest(1.5, 30.0, 0.0);
        assertEquals(Verdict.WRONG, check.levelAtRest());
    }

    /** Gravity on a sideways slope, steady for seconds, is no motion: the robot is on its cart. */
    @Test
    void aSteadySidewaysPullIsNotMotion() {
        rest(0.1, 0.0, 0.0);
        for (int i = 0; i < 300; i++) {
            check.update(DT, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 4.9);
        }
        for (int i = 0; i < 50; i++) {
            check.update(DT, 1.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 4.9);
        }
        for (int i = 0; i < 100; i++) {
            check.update(DT, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 4.9);
        }
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }

    // --- Reset --------------------------------------------------------------------------------

    @Test
    void resetForgetsTheAccelerationsToo() {
        accelerate(1.0, 2.5, 2.5, 180.0);
        assertEquals(Verdict.WRONG, check.accelDirection());
        check.reset();
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
        // 0.6 s at 2.5 m/s^2: the filter needs 0.14 s to pass 2 m/s^2, so this is not enough.
        accelerate(0.6, 2.5, 2.5, 180.0);
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
        accelerate(0.2, 2.5, 2.5, 180.0);
        assertEquals(Verdict.WRONG, check.accelDirection());
    }

    @Test
    void afterAResetTheRobotMustDriveAgain() {
        drive();
        rest(1.5, 0.0, 0.0);
        assertEquals(Verdict.OK, check.levelAtRest());
        check.reset();
        rest(1.5, 0.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }

    /** The mount was changed: the pull of gravity it shows now is where it starts from. */
    @Test
    void afterAResetTheFirstReadingIsTheNewRestingPoint() {
        rest(1.0, 0.0, 0.0);
        check.reset();
        for (int i = 0; i < 50; i++) {
            check.update(DT, 1.0, 0.0, 0.0, 0.0, 0.5, 0.0, 4.9, 0.0);
        }
        rest(0.02, 30.0, 0.0);
        for (int i = 0; i < 100; i++) {
            check.update(DT, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 4.9, 0.0);
        }
        assertEquals(Verdict.UNKNOWN, check.levelAtRest(), "a robot on its cart");
    }

    /**
     * The wheels' speed from before a reset is not where an acceleration starts. In slow loops of 0.1
     * s, a step from 0 to 4 m/s would be filtered to a hard one for 0.7 s.
     */
    @Test
    void resetForgetsTheLastWheelSpeed() {
        check.update(0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        check.reset();
        for (int i = 0; i < 10; i++) {
            check.update(0.1, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 3.0);
        }
        assertEquals(Verdict.UNKNOWN, check.accelDirection());
    }
}
