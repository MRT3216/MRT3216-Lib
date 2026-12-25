// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;

/** The heading stays right, or at least does not jump, whatever the gyro does. */
class GyroHeadingTest {
    private static final double EPS = 1e-9;

    private GyroHeading heading = new GyroHeading();

    /** One loop of one sample; the wheels say the robot turned {@code wheelDegrees}. */
    private void loop(double yawDegrees, double wheelDegrees, boolean reset) {
        heading.startLoop(true, reset);
        heading.sample(Rotation2d.fromDegrees(yawDegrees), Math.toRadians(wheelDegrees));
    }

    private void loop(double yawDegrees, double wheelDegrees) {
        loop(yawDegrees, wheelDegrees, false);
    }

    /** One loop in which the gyro answers, but only yaw from before its return or report is queued. */
    private void onlyOldYaw(double wheelDegrees, boolean reset) {
        heading.startLoop(true, reset);
        heading.sample(null, Math.toRadians(wheelDegrees));
    }

    /** One loop without the gyro. */
    private void gone(double wheelDegrees) {
        heading.startLoop(false, false);
        heading.sample(null, Math.toRadians(wheelDegrees));
    }

    private void assertHeading(double degrees) {
        assertEquals(degrees, heading.heading().getDegrees(), EPS);
    }

    @Test
    void theGyroDecidesFromTheFirstLoopWhateverTheWheelsSay() {
        loop(30.0, 5.0);
        assertHeading(30.0);
        loop(36.0, -3.0);
        assertHeading(36.0);
        assertFalse(heading.rebooted());
    }

    @Test
    void theWheelsTurnItWhileTheGyroIsGone() {
        loop(30.0, 0.0);
        gone(4.0);
        gone(-1.0);
        assertHeading(33.0);
    }

    /** It never stopped counting, and wheels slip: 50 degrees is right and 45 is not. */
    @Test
    void aGyroThatKeptCountingIsBelievedAgainAfterHalfASecond() {
        loop(30.0, 0.0);
        gone(15.0);
        onlyOldYaw(0.0, false);
        assertHeading(45.0);
        for (int i = 0; i < 25; i++) {
            loop(50.0 + i, 0.0);
            assertHeading(45.0 + i); // its turning counts at once
        }
        loop(75.0, 0.0);
        assertHeading(75.0);
        loop(76.0, 0.0);
        assertHeading(76.0);
        assertFalse(heading.rebooted());
    }

    @Test
    void aRebootDuringTheOutageGoesOnFromTheWheels() {
        loop(30.0, 0.0);
        gone(15.0);
        onlyOldYaw(2.0, true);
        assertHeading(47.0);
        loop(0.0, 1.0);
        assertHeading(48.0);
        loop(-7.0, 0.0);
        assertHeading(41.0);
        assertTrue(heading.rebooted());
    }

    /** With no loop missed. The old yaw may still be in the loop that reports the reboot. */
    @Test
    void aRebootWithNoOutageDoesNotJump() {
        loop(90.0, 0.0);
        heading.startLoop(true, true);
        heading.sample(null, 0.0);
        heading.sample(Rotation2d.fromDegrees(0.0), Math.toRadians(1.0));
        assertHeading(91.0);
        loop(0.5, 0.5);
        assertHeading(91.5);
        loop(10.5, 0.0);
        assertHeading(101.5);
    }

    /** The gyro is back at zero before the report is: at no time may the heading show that zero. */
    @Test
    void aReportThatComesAfterTheGyroIsInTimeForHalfASecond() {
        for (int late : new int[] {1, 25}) {
            GyroHeading fresh = new GyroHeading();
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(90.0), 0.0);
            fresh.startLoop(false, false);
            fresh.sample(null, Math.toRadians(10.0));
            for (int i = 0; i < late; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(i), 0.0);
                assertEquals(100.0 + i, fresh.heading().getDegrees(), EPS, "loop " + i);
            }
            fresh.startLoop(true, true);
            fresh.sample(null, Math.toRadians(1.0));
            assertEquals(100.0 + late, fresh.heading().getDegrees(), EPS, late + " loops late");
            for (int i = 0; i < 40; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(late + 1), 0.0);
                assertEquals(100.0 + late, fresh.heading().getDegrees(), EPS, "for good");
            }
            assertTrue(fresh.rebooted());
        }
    }

    @Test
    void aLateReportWithTheGyroGoneAgainStaysOnTheWheels() {
        loop(90.0, 0.0);
        gone(10.0);
        loop(0.0, 0.0);
        loop(0.0, 0.0);
        assertHeading(100.0);
        heading.startLoop(false, true);
        heading.sample(null, Math.toRadians(3.0));
        assertHeading(103.0);
        for (int i = 0; i < 40; i++) {
            loop(0.0, 0.0);
            assertHeading(103.0);
        }
    }

    /** No loop missed and no report yet: only the jump of the yaw shows that it rebooted. */
    @Test
    void aZeroThatComesBeforeItsReportDoesNotShow() {
        for (double facing : new double[] {90.0, -90.0, 170.0}) {
            for (int late : new int[] {1, 25}) {
                GyroHeading fresh = new GyroHeading();
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(facing), 0.0);
                for (int i = 0; i < late + 40; i++) {
                    fresh.startLoop(true, i == late);
                    fresh.sample(Rotation2d.fromDegrees(0.0), 0.0);
                    assertEquals(facing, fresh.heading().getDegrees(), EPS, late + " late, loop " + i);
                }
                assertTrue(fresh.rebooted());
            }
        }
    }

    /** A hard hit turns the robot 40 degrees at once and the wheels slip: the gyro is right. */
    @Test
    void aHealthyGyroIsBelievedAgainAfterAHardHit() {
        loop(30.0, 0.0);
        loop(70.0, 1.0);
        assertHeading(31.0);
        for (int i = 1; i < 25; i++) {
            loop(70.0 + i, 0.0);
            assertHeading(31.0 + i); // it still turns with the gyro
        }
        for (int i = 25; i < 80; i++) {
            loop(70.0 + i, 0.0);
            assertHeading(70.0 + i); // and what it knew is not lost
        }
        assertFalse(heading.rebooted());
    }

    @Test
    void onlyMoreThanTenDegreesBetweenSamplesIsAJump() {
        for (double turn : new double[] {9.9, -9.9, 10.1, -10.1}) {
            for (double wheels : new double[] {0.0, 20.0, -20.0}) { // both turning is no jump
                GyroHeading fresh = new GyroHeading();
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(50.0), 0.0);
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(50.0 + wheels + turn), Math.toRadians(wheels));
                double expected = 50.0 + wheels + (Math.abs(turn) < 10.0 ? turn : 0.0);
                assertEquals(expected, fresh.heading().getDegrees(), EPS, turn + " and " + wheels);
            }
        }
    }

    /** The half second does not run out while it is gone again. */
    @Test
    void aSecondOutageLongerThanTheHalfSecondDoesNotJumpEither() {
        loop(90.0, 0.0);
        gone(0.0);
        loop(0.0, 0.0); // it rebooted, not reported yet
        loop(0.0, 0.0);
        for (int i = 0; i < 30; i++) {
            gone(0.0);
            assertHeading(90.0);
        }
        for (int i = 0; i < 5; i++) {
            loop(0.0, 0.0);
            assertHeading(90.0);
        }
        for (int i = 0; i < 40; i++) {
            loop(0.0, 0.0, i == 0);
            assertHeading(90.0);
        }
    }

    /**
     * The gyro's own heading (50) is only taken in a loop with a yaw. The second outage starts after
     * every number of good loops, so also when the half second is about to run out. It rebooted in that
     * second outage: whatever the heading was when it started stays.
     */
    @Test
    void aSecondOutageNeverMovesTheHeadingWhenItStarts() {
        for (int goodLoops = 1; goodLoops <= 30; goodLoops++) {
            heading = new GyroHeading();
            loop(30.0, 0.0);
            gone(15.0);
            onlyOldYaw(0.0, false);
            for (int i = 0; i < goodLoops; i++) {
                loop(50.0, 0.0);
            }
            double before = goodLoops <= 25 ? 45.0 : 50.0;
            assertHeading(before);
            for (int i = 0; i < 3; i++) {
                gone(1.0);
                assertHeading(before + 1.0 + i);
            }
            for (int i = 0; i < 40; i++) {
                loop(0.0, 0.0, i == 0);
                assertHeading(before + 3.0);
            }
        }
    }

    /** The same when the gyro answers, but with no yaw that can be used. */
    @Test
    void anUnusableYawDoesNotMoveTheHeadingWhenTheHalfSecondRunsOut() {
        loop(30.0, 0.0);
        gone(15.0);
        onlyOldYaw(0.0, false);
        for (int i = 0; i < 25; i++) {
            loop(50.0, 0.0);
        }
        loop(Double.NaN, 1.0);
        assertHeading(46.0);
        for (int i = 0; i < 25; i++) {
            loop(51.0, i == 0 ? 1.0 : 0.0);
            assertHeading(47.0); // an outage of its own, so the half second starts over
        }
        loop(51.0, 0.0);
        assertHeading(51.0);
    }

    /** The gap healed by itself, and then the gyro really reboots, with no loop missed. */
    @Test
    void aRebootSoonAfterAnOrdinaryReturnDoesNotJump() {
        for (int later : new int[] {1, 24, 26}) { // 26: its own heading is trusted again already
            GyroHeading fresh = new GyroHeading();
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(90.0), 0.0);
            fresh.startLoop(false, false);
            fresh.sample(null, Math.toRadians(10.0));
            for (int i = 0; i < 1 + later; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(98.0), 0.0);
            }
            double before = later < 26 ? 100.0 : 98.0;
            assertEquals(before, fresh.heading().getDegrees(), EPS);
            fresh.startLoop(true, true);
            fresh.sample(Rotation2d.fromDegrees(98.0), 0.0); // the report is ahead of the new yaw
            assertEquals(before, fresh.heading().getDegrees(), EPS);
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(0.0), Math.toRadians(1.0));
            assertEquals(before + 1.0, fresh.heading().getDegrees(), EPS, "the new zero does not show");
            for (int i = 0; i < 40; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(5.0), 0.0);
                assertEquals(before + 6.0, fresh.heading().getDegrees(), EPS);
            }
        }
    }

    /** It rebooted in the first gap; the report comes in a second one, or after it. */
    @Test
    void aLateReportAcrossASecondOutageDoesNotJump() {
        for (boolean backAgain : new boolean[] {false, true}) {
            GyroHeading fresh = new GyroHeading();
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(90.0), 0.0);
            fresh.startLoop(false, false);
            fresh.sample(null, 0.0);
            for (int i = 0; i < 2; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(0.0), 0.0);
            }
            assertEquals(90.0, fresh.heading().getDegrees(), EPS);
            fresh.startLoop(false, false);
            fresh.sample(null, Math.toRadians(4.0));
            for (int i = 0; backAgain && i < 25; i++) { // past the half second of the first gap
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(3.0), 0.0); // the wheels slipped a degree
                assertEquals(94.0, fresh.heading().getDegrees(), EPS, "loop " + i);
            }
            fresh.startLoop(backAgain, true);
            fresh.sample(null, 0.0);
            for (int i = 0; i < 40; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(3.0), 0.0);
                assertEquals(94.0, fresh.heading().getDegrees(), EPS);
            }
        }
    }

    /** Two gaps close together and no reboot: its own heading is right, however much wheels slipped. */
    @Test
    void afterTwoOutagesWithoutARebootItIsBelievedAgain() {
        loop(30.0, 0.0);
        gone(5.0);
        loop(40.0, 0.0);
        loop(40.0, 0.0);
        loop(41.0, 0.0);
        assertHeading(36.0);
        gone(5.0);
        for (int i = 0; i < 25; i++) {
            loop(50.0, 0.0);
            assertHeading(41.0);
        }
        loop(50.0, 0.0);
        assertHeading(50.0);
    }

    @Test
    void aSecondReportRightAfterALateOneDoesNotMoveIt() {
        loop(90.0, 0.0);
        gone(10.0);
        loop(0.0, 0.0);
        loop(0.0, 0.0);
        loop(0.0, 0.0, true);
        assertHeading(100.0);
        loop(0.0, 0.0, true);
        assertHeading(100.0);
        loop(0.0, 0.0);
        assertHeading(100.0);
    }

    /** After half a second its own heading is used again, and a reboot then keeps that. */
    @Test
    void aRebootLongAfterAReturnIsItsOwn() {
        loop(90.0, 0.0);
        gone(10.0);
        for (int i = 0; i < 27; i++) {
            loop(95.0, 0.0);
        }
        assertHeading(95.0);
        loop(0.0, 0.0, true);
        assertHeading(95.0);
        loop(0.0, 0.0);
        assertHeading(95.0);
        loop(3.0, 0.0);
        assertHeading(98.0);
    }

    @Test
    void aGyroFirstSeenLateGoesOnFromTheWheels() {
        gone(20.0);
        loop(-60.0, 0.0);
        loop(-60.0, 0.0);
        assertHeading(20.0);
        for (int i = 0; i < 40; i++) { // its own heading never means anything
            loop(-55.0, 0.0);
            assertHeading(25.0);
        }
        assertFalse(heading.rebooted());
    }

    /** The gyro's word is from before the reset, so using it would undo part of the reset. */
    @Test
    void aHeadingResetDuringAnOutageIsNotUndoneByTheReturn() {
        loop(30.0, 0.0);
        gone(15.0);
        heading.headingReset();
        gone(1.0);
        loop(50.0, 0.0);
        loop(50.0, 0.0);
        assertHeading(46.0);
        loop(52.0, 0.0);
        assertHeading(48.0);

        for (int i = 0; i < 25; i++) {
            loop(52.0, 0.0);
        }
        assertHeading(48.0);
        gone(5.0); // only for the half second: after the next outage it is believed again
        for (int i = 0; i < 26; i++) {
            loop(60.0, 0.0);
        }
        assertHeading(56.0);
    }

    @Test
    void aHeadingResetWhileTheGyroAnswersChangesNothingLater() {
        loop(30.0, 0.0);
        heading.headingReset();
        gone(5.0);
        for (int i = 0; i < 27; i++) {
            loop(40.0, 0.0);
        }
        assertHeading(40.0);
    }

    /** What the gyro knew is from before the reset, so the half second must not end in a jump. */
    @Test
    void aHeadingResetWhileItIsOnlyLinedUpKeepsItThere() {
        loop(30.0, 0.0);
        gone(5.0);
        loop(40.0, 0.0);
        loop(40.0, 0.0);
        assertHeading(35.0);
        heading.headingReset();
        for (int i = 0; i < 40; i++) {
            loop(41.0, 0.0);
            assertHeading(36.0);
        }
    }

    /** Whatever the gap looks like, a reset in it counts, and slip from before it never comes back. */
    @Test
    void aHeadingResetInAnyKindOfGapIsNotUndone() {
        for (Look gap : new Look[] {Look.GONE, Look.ONLY_OLD, Look.UNUSABLE, Look.NO_SAMPLES}) {
            for (boolean available : new boolean[] {true, false}) {
                heading = new GyroHeading();
                loop(30.0, 0.0);
                heading.startLoop(available && gap != Look.GONE, false);
                if (gap != Look.NO_SAMPLES) {
                    heading.sample(gap == Look.UNUSABLE ? new Rotation2d(Double.NaN) : null, 0.0);
                }
                heading.headingReset();
                for (int i = 0; i < 40; i++) {
                    loop(35.0, 0.0); // the wheels slipped
                    assertHeading(30.0);
                }
            }
        }
    }

    @Test
    void aLateReportAfterAHeadingResetDoesNotMoveIt() {
        loop(90.0, 0.0);
        gone(0.0);
        loop(0.0, 0.0);
        loop(0.0, 0.0);
        heading.headingReset();
        loop(0.0, 0.0, true);
        loop(0.0, 0.0);
        assertHeading(90.0);
        assertTrue(heading.rebooted());
        heading.headingReset();
        assertFalse(heading.rebooted());
    }

    @Test
    void twoRebootsInARowKeepTheHeading() {
        loop(90.0, 0.0);
        onlyOldYaw(0.0, true);
        loop(5.0, 0.0);
        assertHeading(90.0);
        onlyOldYaw(0.0, true);
        loop(-8.0, 0.0);
        loop(-9.0, 0.0);
        assertHeading(89.0);
    }

    /** After its report it goes on with its old yaw, and only then counts from zero. */
    @Test
    void anOldYawAfterTheReportDoesNotLetTheNewZeroIn() {
        for (int oldLoops : new int[] {1, 2, 23, 24, 25, 26, 27, 50, 100, 1000}) {
            heading = new GyroHeading();
            loop(90.0, 0.0);
            onlyOldYaw(0.0, true);
            for (int i = 0; i < oldLoops; i++) {
                loop(90.0, 0.0);
                assertHeading(90.0);
            }
            for (int i = 0; i < 60; i++) {
                loop(0.0, 0.0);
                assertHeading(90.0);
            }
        }
    }

    /**
     * A reported reboot in every order: four stretches in which the gyro sends its yaw or is gone, each
     * from one loop to over a second, the new zero at the start of any of them, its report at the start
     * of any, and the driver resetting the heading at the start of any or never. The wheels are right,
     * so the heading must be the robot's in every loop. It never
     * faces near its zero, as a small jump does not show. Left out is only the report that comes over half
     * a second after the new zero.
     */
    @Test
    void noOrderOfAReportedRebootMovesTheHeading() {
        int[] lengths = {1, 26, 60};
        int stretches = 4;
        int runs = 0;
        for (double turnPerLoop : new double[] {0.0, 0.5}) {
            for (int lengthCode = 0; lengthCode < Math.pow(lengths.length, stretches); lengthCode++) {
                for (int goneBits = 0; goneBits < 1 << stretches; goneBits++) {
                    for (int zeroAt = 0; zeroAt < stretches; zeroAt++) {
                        for (int reportAt = 0; reportAt < stretches; reportAt++) {
                            for (int resetAt = 0; resetAt <= stretches; resetAt++) {
                                int[] loops = new int[stretches + 1];
                                for (int i = 0, code = lengthCode; i < stretches; i++) {
                                    loops[i] = lengths[code % lengths.length];
                                    code /= lengths.length;
                                }
                                loops[stretches] = 40; // and then it answers
                                if (play(loops, goneBits, zeroAt, reportAt, resetAt, turnPerLoop)) {
                                    runs++;
                                }
                            }
                        }
                    }
                }
            }
        }
        assertTrue(runs > 150_000, "only " + runs);
    }

    /** Returns false for a report that comes too late to be covered. */
    private static boolean play(
            int[] loops, int goneBits, int zeroAt, int reportAt, int resetAt, double turnPerLoop) {
        int newYawLoops = 0;
        for (int i = zeroAt; i < reportAt; i++) {
            newYawLoops = (goneBits >> i & 1) == 1 ? 0 : newYawLoops + loops[i];
            if (newYawLoops > GyroHeading.LATE_REPORT_LOOPS) {
                return false;
            }
        }
        GyroHeading gyro = new GyroHeading();
        double truth = 90.0;
        double zero = 0.0;
        gyro.startLoop(true, false);
        gyro.sample(Rotation2d.fromDegrees(truth), 0.0);
        for (int i = 0; i < loops.length; i++) {
            boolean gone = (goneBits >> i & 1) == 1;
            if (i == zeroAt) {
                zero = truth;
            }
            if (i == resetAt) {
                gyro.headingReset();
            }
            for (int loop = 0; loop < loops[i]; loop++) {
                truth += turnPerLoop;
                gyro.startLoop(!gone, i == reportAt && loop == 0);
                gyro.sample(
                        gone ? null : Rotation2d.fromDegrees(truth - zero), Math.toRadians(turnPerLoop));
                double off = gyro.heading().minus(Rotation2d.fromDegrees(truth)).getDegrees();
                if (Math.abs(off) > EPS) {
                    fail(
                            off + " degrees off in loop " + loop + " of stretch " + i + ": loops "
                                    + Arrays.toString(loops) + ", gone " + Integer.toBinaryString(goneBits)
                                    + ", zero " + zeroAt + ", report " + reportAt + ", reset " + resetAt
                                    + ", turning " + turnPerLoop);
                }
            }
        }
        return true;
    }

    /**
     * The new zero is in, with the report or after it: later outages are nothing special. One before the
     * report could have been a hit, so another is waited for and the wheels count in later outages.
     */
    @Test
    void onceTheNewZeroIsInItsOwnHeadingCountsAfterAnOutage() {
        for (int facing : new int[] {90, -90}) {
            for (int reportLoop = 0; reportLoop <= 55; reportLoop++) { // the new zero: loop 30
                heading = new GyroHeading();
                loop(facing, 0.0);
                for (int i = 0; i < 90; i++) {
                    loop(i < 30 ? facing : 0.0, 0.0, i == reportLoop);
                    assertHeading(facing);
                }
                gone(15.0);
                for (int i = 0; i < 25; i++) {
                    loop(20.0, 0.0);
                    assertHeading(facing + 15.0);
                }
                loop(20.0, 0.0);
                assertHeading(facing + (reportLoop <= 30 ? 20.0 : 15.0));
            }
        }
    }

    /**
     * Slip in the outage of the reboot is a jump too, but not to zero. The new zero long after it is
     * still taken for that, also when the driver reset the heading meanwhile, and in another outage.
     */
    @Test
    void slipInTheOutageIsNotTakenForTheNewZero() {
        for (boolean slipFirst : new boolean[] {true, false}) {
            for (boolean zeroInOutage : new boolean[] {true, false}) {
                heading = new GyroHeading();
                loop(90.0, 0.0);
                if (slipFirst) {
                    gone(20.0);
                    loop(90.0, 0.0); // it did not really turn
                    loop(90.0, 0.0, true);
                } else {
                    heading.startLoop(false, true);
                    heading.sample(null, Math.toRadians(20.0));
                }
                for (int i = 0; i < 60; i++) {
                    loop(90.0, 0.0);
                    assertHeading(110.0);
                }
                heading.headingReset();
                if (zeroInOutage) {
                    gone(0.0);
                }
                for (int i = 0; i < 60; i++) {
                    loop(0.0, 0.0);
                    assertHeading(110.0);
                }
            }
        }
    }

    /**
     * A reboot that is over does not make a healthy gyro suspect: after a hit, or an outage in which the
     * wheels slipped, its own heading is used again, before a heading reset and after it.
     */
    @Test
    void longAfterAReportAHitOrSlipIsPutRight() {
        for (boolean rebootInOutage : new boolean[] {false, true}) {
            for (boolean reset : new boolean[] {false, true}) {
                for (double turned : new double[] {0.0, 25.0}) { // slip only, or a hit
                    heading = new GyroHeading();
                    loop(90.0, 0.0);
                    if (rebootInOutage) {
                        gone(0.0);
                    }
                    loop(0.0, 0.0, true);
                    for (int i = 0; i < 30; i++) {
                        loop(0.0, 0.0);
                    }
                    assertHeading(90.0);
                    if (reset) {
                        heading.headingReset();
                    }
                    double wheels = turned == 0.0 ? 20.0 : 5.0;
                    loop(turned, wheels);
                    assertHeading(90.0 + wheels);
                    for (int i = 0; i < 25; i++) {
                        loop(turned, 0.0);
                    }
                    assertHeading(90.0 + turned);
                    gone(20.0); // slip: it did not turn
                    for (int i = 0; i < 26; i++) {
                        loop(turned, 0.0);
                    }
                    // The price of a new zero that came in an outage: it may still be to come.
                    assertHeading(90.0 + turned + (rebootInOutage ? 20.0 : 0.0));
                }
            }
        }
    }

    /** All that a loop can look like to this class, whatever the reason. */
    private enum Look {
        /** Two samples with a yaw. */
        YAW,
        /** The gyro is gone. */
        GONE,
        /** It answers, but every yaw queued is from before its return or report. */
        ONLY_OLD,
        /** The first yaw is an old one, the second is good. */
        OLD_THEN_GOOD,
        /** It answers, and the yaw is not a number. */
        UNUSABLE,
        /** No sample at all, of the wheels either: the next one holds their turn. */
        NO_SAMPLES
    }

    /**
     * Every look of a loop, in every order of three stretches, with the new zero, its report and 20
     * degrees of wheel slip at the start of any of them, on a robot that turns through its gyro's zero
     * and has its heading reset. The slip may stay in the heading, and a small jump may add 10 degrees,
     * but the new zero itself never shows.
     */
    @Test
    void noLookOfALoopLetsTheNewZeroIn() {
        int stretches = 3;
        int[] lengths = {1, 2, 27};
        Look[] looks = Look.values();
        int runs = 0;
        for (int lengthCode = 0; lengthCode < Math.pow(lengths.length, stretches); lengthCode++) {
            for (int lookCode = 0; lookCode < Math.pow(looks.length, stretches); lookCode++) {
                Look[] look = new Look[stretches + 1];
                int[] loops = new int[stretches + 1];
                for (int i = 0, code = lookCode, length = lengthCode; i < stretches; i++) {
                    look[i] = looks[code % looks.length];
                    code /= looks.length;
                    loops[i] = lengths[length % lengths.length];
                    length /= lengths.length;
                }
                look[stretches] = Look.YAW;
                loops[stretches] = 40;
                for (int zeroAt = 0; zeroAt < stretches; zeroAt++) {
                    for (int reportAt = 0; reportAt < stretches; reportAt++) {
                        for (int slipAt = 0; slipAt < stretches; slipAt++) {
                            if (playLooks(look, loops, zeroAt, reportAt, slipAt)) {
                                runs++;
                            }
                        }
                    }
                }
            }
        }
        assertTrue(runs > 100_000, "only " + runs);
    }

    /** Returns false for a report that comes too late to be covered. */
    private static boolean playLooks(Look[] look, int[] loops, int zeroAt, int reportAt, int slipAt) {
        int newYawLoops = 0;
        for (int i = zeroAt; i < reportAt; i++) {
            boolean yaw = look[i] == Look.YAW || look[i] == Look.OLD_THEN_GOOD;
            newYawLoops = look[i] == Look.GONE ? 0 : newYawLoops + (yaw || newYawLoops > 0 ? loops[i] : 0);
            if (newYawLoops > GyroHeading.LATE_REPORT_LOOPS) {
                return false;
            }
        }
        GyroHeading gyro = new GyroHeading();
        double truth = 5.0;
        double zero = 0.0;
        double wheels = 0.0;
        gyro.startLoop(true, false);
        gyro.sample(Rotation2d.fromDegrees(truth), 0.0);
        for (int i = 0; i < loops.length; i++) {
            if (i == zeroAt) {
                zero = truth;
            }
            if (i == 1) {
                gyro.headingReset();
            }
            for (int loop = 0; loop < loops[i]; loop++) {
                truth += 3.0;
                wheels += 3.0 + (i == slipAt && loop == 0 ? 20.0 : 0.0);
                gyro.startLoop(look[i] != Look.GONE, i == reportAt && loop == 0);
                if (look[i] == Look.NO_SAMPLES) {
                    continue;
                }
                Rotation2d yaw = Rotation2d.fromDegrees(truth - zero);
                Rotation2d bad = look[i] == Look.UNUSABLE ? new Rotation2d(Double.NaN) : null;
                gyro.sample(look[i] == Look.YAW ? yaw : bad, Math.toRadians(wheels));
                gyro.sample(look[i] == Look.YAW || look[i] == Look.OLD_THEN_GOOD ? yaw : bad, 0.0);
                wheels = 0.0;
                double off = gyro.heading().minus(Rotation2d.fromDegrees(truth)).getDegrees();
                if (!(Math.abs(off) <= 20.0 + GyroHeading.JUMP_DEGREES + EPS)) {
                    fail(
                            off + " degrees off in loop " + loop + " of stretch " + i + ": "
                                    + Arrays.toString(look) + Arrays.toString(loops) + ", zero " + zeroAt
                                    + ", report " + reportAt + ", slip " + slipAt);
                }
            }
        }
        return true;
    }

    /**
     * The robot turns to near its gyro's zero while no yaw can be used, and the wheels slip. Whatever
     * the reason for that gap, it is not the new zero, which comes later.
     */
    @Test
    void aTurnToNearZeroInAGapIsNotTheNewZero() {
        for (Look gap : new Look[] {Look.GONE, Look.ONLY_OLD, Look.UNUSABLE, Look.NO_SAMPLES}) {
            heading = new GyroHeading();
            loop(60.0, 0.0);
            onlyOldYaw(0.0, true);
            for (int i = 0; i < 40; i++) {
                loop(60.0, 0.0);
            }
            heading.startLoop(gap != Look.GONE, false);
            double wheels = -35.0; // it really turned 55 degrees
            if (gap != Look.NO_SAMPLES) {
                Rotation2d yaw = gap == Look.UNUSABLE ? new Rotation2d(Double.NaN) : null;
                heading.sample(yaw, Math.toRadians(wheels));
                wheels = 0.0;
            }
            loop(5.0, wheels);
            double before = heading.heading().getDegrees();
            assertEquals(25.0, before, EPS, gap.name());
            for (int i = 0; i < 45; i++) {
                loop(7.0 + 2.0 * i, 2.0); // to 95
            }
            double facing = heading.heading().getDegrees();
            for (int i = 0; i < 60; i++) {
                loop(0.0, 0.0);
                assertEquals(facing, heading.heading().getDegrees(), EPS, gap.name());
            }
        }
    }

    /** What looked like zero before is not the new zero of this report. */
    @Test
    void anEarlierZeroIsNotTheOneThatAReportAnnounces() {
        for (String earlier :
                new String[] {"old yaw near zero", "long ago", "of an earlier report", "of the report before", "slip", "a turn"}) {
            heading = new GyroHeading();
            loop(earlier.equals("a turn") ? 20.0 : earlier.matches("old.*|slip") ? 5.0 : 90.0, 0.0);
            if (earlier.equals("long ago")) {
                for (int i = 0; i < 40; i++) {
                    loop(5.0, 0.0); // never reported, so believed
                }
            } else if (earlier.equals("of an earlier report")) {
                loop(5.0, 0.0, true);
            } else if (earlier.equals("of the report before")) {
                loop(5.0, 0.0);
                onlyOldYaw(0.0, true);
            }
            double before = earlier.equals("slip") ? 25.0 : heading.heading().getDegrees();
            boolean turn = earlier.equals("a turn"); // in the loop of the report itself
            if (!turn) {
                onlyOldYaw(0.0, true);
            }
            for (int i = 0; i < 45; i++) {
                double wheels = i > 0 ? 2.0 : turn ? -15.0 : 0.0;
                loop(5.0 + 2 * i, wheels, turn && i == 0); // the old yaw, turning to 93
                if (i == 0 && earlier.equals("slip")) {
                    loop(5.0, 20.0); // the wheels jump, the yaw does not
                }
            }
            for (int i = 0; i < 60; i++) {
                loop(0.0, 0.0);
                assertEquals(
                        before + (turn ? 73.0 : 88.0),
                        heading.heading().getDegrees(),
                        EPS,
                        earlier);
            }
        }
    }

    /** A hit that ends near zero just before a report is not the new zero, which is still to come. */
    @Test
    void aHitNearZeroBeforeTheReportIsNotTheNewZero() {
        for (int before = 1; before <= GyroHeading.LATE_REPORT_LOOPS; before++) {
            heading = new GyroHeading();
            loop(90.0, 0.0);
            for (int i = 0; i < before; i++) {
                loop(5.0, 0.0);
            }
            for (int i = 0; i < 45; i++) {
                loop(5.0 + 2 * i, i == 0 ? 0.0 : 2.0, i == 0); // the old yaw, turning to 93
            }
            for (int i = 0; i < 60; i++) {
                loop(0.0, 0.0);
                assertHeading(178.0);
            }
        }
    }

    /**
     * The new zero comes in a gap long after the report. Whatever the gap looked like, and however far
     * it turns the yaw, the heading is exactly the robot's in every loop from the return on.
     */
    @Test
    void theNewZeroInAGapNeverShowsHoweverSmallItsJump() {
        for (Look gap : Look.values()) {
            if (gap == Look.YAW) {
                continue;
            }
            for (double facing : new double[] {1.0, 5.0, 9.0, 11.0, 90.0, -1.0, -5.0, -9.0, -11.0, -90.0}) {
                for (int gapLoops : new int[] {1, 2, 40}) {
                    for (double turn : new double[] {0.0, 0.1}) {
                        zeroInAGap(gap, facing, gapLoops, turn);
                    }
                }
            }
        }
    }

    private static void zeroInAGap(Look gap, double facing, int gapLoops, double turn) {
        GyroHeading gyro = new GyroHeading();
        gyro.startLoop(true, false);
        gyro.sample(Rotation2d.fromDegrees(facing), 0.0);
        double truth = facing;
        double wheels = 0.0;
        for (int loop = 0; loop < 40 + gapLoops + 40; loop++) {
            boolean inGap = loop >= 40 && loop < 40 + gapLoops;
            truth += turn;
            wheels += turn;
            gyro.startLoop(!inGap || gap != Look.GONE, loop == 0);
            if (inGap && gap == Look.NO_SAMPLES) {
                continue;
            }
            Rotation2d yaw = Rotation2d.fromDegrees(loop < 40 ? truth : truth - facing - 40 * turn);
            Rotation2d bad = gap == Look.UNUSABLE ? new Rotation2d(Double.NaN) : null;
            gyro.sample(inGap ? bad : yaw, Math.toRadians(wheels));
            gyro.sample(inGap && gap != Look.OLD_THEN_GOOD ? bad : yaw, 0.0);
            wheels = 0.0;
            assertEquals(
                    truth,
                    gyro.heading().getDegrees(),
                    EPS,
                    gap + ", facing " + facing + ", " + gapLoops + " loops, turn " + turn + ", loop " + loop);
        }
    }

    /** Only a yaw near zero is the new zero that a report announced. */
    @Test
    void theNewZeroIsAJumpToWithinTenDegreesOfZero() {
        for (double yaw : new double[] {9.9, -9.9, 10.1, -10.1}) {
            heading = new GyroHeading();
            loop(90.0, 0.0);
            onlyOldYaw(0.0, true);
            for (int i = 0; i < 40; i++) {
                loop(90.0, 0.0);
            }
            for (int i = 0; i < 40; i++) {
                loop(yaw, 0.0);
            }
            assertHeading(Math.abs(yaw) < 10.0 ? 90.0 : yaw);
        }
        for (double yaw : new double[] {1.9, 2.1}) { // the yaw itself moves by 10.1, or by 9.9
            heading = new GyroHeading();
            loop(12.0, 0.0);
            onlyOldYaw(0.0, true);
            for (int i = 0; i < 40; i++) {
                loop(12.0, 0.0);
            }
            loop(yaw, 5.0);
            assertHeading(17.0);
            for (int i = 0; i < 40; i++) {
                loop(yaw, 0.0);
            }
            assertHeading(yaw < 2.0 ? 17.0 : yaw);
        }
    }

    /** Not for good, once the new zero is in: the wheels' slip in a later outage is put right again. */
    @Test
    void longAfterAReportItsOwnHeadingCountsAfterAnOutage() {
        for (boolean seen : new boolean[] {true, false}) {
            heading = new GyroHeading();
            loop(90.0, 0.0);
            if (!seen) {
                onlyOldYaw(0.0, true); // so the new zero comes right after a gap
            }
            for (int i = 0; i < 27; i++) {
                loop(0.0, 0.0, seen && i == 0);
            }
            gone(15.0);
            for (int i = 0; i < 26; i++) {
                loop(20.0, 0.0);
            }
            assertHeading(seen ? 110.0 : 105.0); // the price: the new zero may still be to come
        }
    }

    /** Logs from before the IO dropped them hold samples of a gyro that is gone. */
    @Test
    void samplesInALoopWithoutTheGyroDoNotCount() {
        loop(30.0, 0.0);
        heading.startLoop(false, false);
        heading.sample(Rotation2d.fromDegrees(30.0), Math.toRadians(4.0));
        heading.sample(Rotation2d.fromDegrees(30.0), Math.toRadians(4.0));
        assertHeading(38.0);
    }

    @Test
    void aSampleWithoutAUsableYawTakesTheWheels() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            GyroHeading fresh = new GyroHeading();
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(30.0), 0.0);
            assertFalse(fresh.usesGyro(null));
            assertFalse(fresh.usesGyro(new Rotation2d(bad)));
            fresh.sample(new Rotation2d(bad), Math.toRadians(2.0));
            assertEquals(32.0, fresh.heading().getDegrees(), EPS);
            fresh.sample(null, Math.toRadians(-3.0));
            assertEquals(29.0, fresh.heading().getDegrees(), EPS);
            fresh.sample(Rotation2d.fromDegrees(31.0), 0.0);
            assertEquals(29.0, fresh.heading().getDegrees(), EPS);
            for (int i = 0; i < 25; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(31.0), 0.0);
            }
            assertEquals(31.0, fresh.heading().getDegrees(), EPS);
        }
    }

    @Test
    void theHeadingGoesOnAcrossHalfATurn() {
        loop(175.0, 0.0);
        loop(0.0, 0.0, true);
        loop(0.0, 0.0);
        loop(9.0, 0.0);
        assertHeading(-176.0);
    }
}
