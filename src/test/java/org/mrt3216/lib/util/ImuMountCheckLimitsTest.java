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

    // --- Level at rest ------------------------------------------------------------------------

    private void move(double seconds, double speed, double gyroOmega, double pitchDegrees) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            check.updateLevel(DT, speed, gyroOmega, Math.toRadians(pitchDegrees), 0.0);
        }
    }

    /** Drives and turns, so that the level check may start. */
    private void drive() {
        move(0.2, 1.0, 1.0, 0.0);
    }

    private void rest(double seconds, double pitchDegrees, double rollDegrees) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            check.updateLevel(
                    DT, 0.0, 0.0, Math.toRadians(pitchDegrees), Math.toRadians(rollDegrees));
        }
    }

    /** Between 5 and 10 degrees the floor may be to blame: no verdict. */
    @Test
    void theTiltLimitsAreFiveAndTenDegreesEitherWay() {
        double[] tilts = {0.0, 4.5, 5.5, 9.5, 10.5, 90.0, 180.0, 357.0};
        Verdict[] expected = {
            Verdict.OK,
            Verdict.OK,
            Verdict.UNKNOWN,
            Verdict.UNKNOWN,
            Verdict.WRONG,
            Verdict.WRONG,
            Verdict.WRONG,
            Verdict.OK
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
        check.skipLevel();
        rest(0.6, 0.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest(), "nothing known in between");
        rest(0.6, 0.0, 0.0);
        assertEquals(Verdict.OK, check.levelAtRest());
    }

    /** A hit in the middle of a match: the mount was good, and is found tilted at the next stop. */
    @Test
    void aGyroThatTiltsLaterIsFoundAtTheNextStop() {
        drive();
        rest(1.5, 0.0, 0.0);
        assertEquals(Verdict.OK, check.levelAtRest());
        move(1.0, 1.0, 1.0, 30.0);
        assertEquals(Verdict.OK, check.levelAtRest(), "not judged while driving");
        rest(1.5, 30.0, 0.0);
        assertEquals(Verdict.WRONG, check.levelAtRest());
        rest(0.1, 0.0, 0.0);
        assertEquals(Verdict.OK, check.levelAtRest(), "put straight again");
    }

    /** Creeping, or being turned by hand, is not rest. */
    @Test
    void aRobotThatStillMovesALittleIsNotAtRest() {
        drive();
        move(2.0, 0.1, 0.0, 30.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
        move(2.0, 0.0, -0.1, 30.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }

    /** The wheels at {@code speed} with the gyro turning, then a rest on a 30 degree slope. */
    private Verdict afterMoving(double speed, double gyroOmega) {
        check = new ImuMountCheck();
        move(1.0, speed, gyroOmega, 0.0);
        rest(1.5, 30.0, 0.0);
        return check.levelAtRest();
    }

    @Test
    void drivingMeansHalfAMeterPerSecondWithTheGyroMoving() {
        assertEquals(Verdict.UNKNOWN, afterMoving(0.0, 0.0), "never driven");
        assertEquals(Verdict.UNKNOWN, afterMoving(0.4, 1.0), "too slow");
        assertEquals(Verdict.UNKNOWN, afterMoving(3.0, 0.5), "a robot on a cart");
        assertEquals(Verdict.WRONG, afterMoving(0.6, 1.0));
        assertEquals(Verdict.WRONG, afterMoving(0.6, -1.0));
    }

    @Test
    void aLevelLoopThatTookNoTimeIsIgnored() {
        for (double dt : new double[] {0.0, -0.02, Double.NaN}) {
            check.updateLevel(dt, 1.0, 1.0, 0.0, 0.0);
        }
        rest(1.5, 30.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest(), "it has not driven");
    }

    @Test
    void afterAResetTheRobotMustDriveAgain() {
        drive();
        rest(1.5, 0.0, 0.0);
        check.reset();
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
        rest(1.5, 0.0, 0.0);
        assertEquals(Verdict.UNKNOWN, check.levelAtRest());
    }
}
