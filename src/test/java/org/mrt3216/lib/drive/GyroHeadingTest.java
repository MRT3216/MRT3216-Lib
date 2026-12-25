// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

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
        loop(51.0, 1.0);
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
        for (int oldLoops : new int[] {1, 2, 23, 24}) {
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

    /** That only lasts half a second: the wheels' slip in a later outage is put right again. */
    @Test
    void longAfterAReportItsOwnHeadingCountsAfterAnOutage() {
        loop(90.0, 0.0);
        onlyOldYaw(0.0, true);
        for (int i = 0; i < 26; i++) {
            loop(0.0, 0.0);
        }
        gone(15.0);
        for (int i = 0; i < 26; i++) {
            loop(20.0, 0.0);
        }
        assertHeading(110.0);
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
