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

    private final GyroHeading heading = new GyroHeading();

    /** One loop of one sample; the wheels say the robot turned {@code wheelDegrees}. */
    private void loop(double yawDegrees, double wheelDegrees, boolean reset) {
        heading.startLoop(true, reset);
        heading.sample(Rotation2d.fromDegrees(yawDegrees), Math.toRadians(wheelDegrees));
    }

    private void loop(double yawDegrees, double wheelDegrees) {
        loop(yawDegrees, wheelDegrees, false);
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
        loop(42.0, -5.0);
        assertHeading(42.0);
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
    void aGyroThatKeptCountingIsBelievedAgain() {
        loop(30.0, 0.0);
        gone(15.0);
        loop(30.0, 0.0); // its first sample can still be the last one from before the outage
        assertHeading(45.0);
        loop(50.0, 0.0);
        assertHeading(50.0);
        loop(51.0, 0.0);
        assertHeading(51.0);
        assertFalse(heading.rebooted());
    }

    @Test
    void aRebootDuringTheOutageGoesOnFromTheWheels() {
        loop(30.0, 0.0);
        gone(15.0);
        loop(0.0, 2.0, true);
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
        heading.sample(Rotation2d.fromDegrees(90.0), 0.0);
        heading.sample(Rotation2d.fromDegrees(0.0), Math.toRadians(1.0));
        assertHeading(91.0);
        loop(0.5, 0.5);
        assertHeading(91.5);
        loop(10.5, 0.0);
        assertHeading(101.5);
    }

    @Test
    void aReportThatComesAfterTheGyroUndoesTheJump() {
        for (int late : new int[] {1, 25}) {
            GyroHeading fresh = new GyroHeading();
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(90.0), 0.0);
            fresh.startLoop(false, false);
            fresh.sample(null, Math.toRadians(10.0));
            for (int i = 0; i < 1 + late; i++) { // one loop on the wheels, then its own yaw
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(i), 0.0);
            }
            assertEquals(late, fresh.heading().getDegrees(), EPS, "it jumped");
            fresh.startLoop(true, true);
            // The loop of the report is on the wheels, which see the robot turn too.
            fresh.sample(Rotation2d.fromDegrees(late + 1), Math.toRadians(1.0));
            // 100 when the gyro came back at 1, and it has turned by late since.
            assertEquals(100.0 + late, fresh.heading().getDegrees(), EPS, late + " loops late");
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(late + 2), Math.toRadians(1.0)); // lines up here
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(late + 3), 0.0);
            assertEquals(102.0 + late, fresh.heading().getDegrees(), EPS, "on the gyro again");
            assertTrue(fresh.rebooted());
        }
    }

    /** The jump is taken back at once, also when the next samples come from the wheels. */
    @Test
    void aLateReportUndoesTheJumpWithoutWaitingForTheGyro() {
        loop(90.0, 0.0);
        gone(10.0);
        loop(0.0, 0.0);
        loop(0.0, 0.0);
        assertHeading(0.0);
        heading.startLoop(false, true);
        heading.sample(null, Math.toRadians(3.0));
        assertHeading(103.0);
    }

    /** The gap healed by itself, and then the gyro really reboots, with no loop missed. */
    @Test
    void aRebootSoonAfterAnOrdinaryReturnDoesNotJump() {
        for (int later : new int[] {1, 24}) {
            GyroHeading fresh = new GyroHeading();
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(90.0), 0.0);
            fresh.startLoop(false, false);
            fresh.sample(null, Math.toRadians(10.0));
            for (int i = 0; i < 1 + later; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(98.0), 0.0);
            }
            assertEquals(98.0, fresh.heading().getDegrees(), EPS, "believed again");
            fresh.startLoop(true, true);
            fresh.sample(Rotation2d.fromDegrees(98.0), 0.0); // the report is ahead of the new yaw
            assertEquals(100.0, fresh.heading().getDegrees(), EPS, "back to the wheels' 10 degrees");
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(0.0), Math.toRadians(1.0));
            assertEquals(101.0, fresh.heading().getDegrees(), EPS, "the new zero does not show");
            fresh.startLoop(true, false);
            fresh.sample(Rotation2d.fromDegrees(5.0), 0.0);
            assertEquals(106.0, fresh.heading().getDegrees(), EPS);
        }
    }

    /** It rebooted in the first gap; the report comes in a second one, or after it. */
    @Test
    void aLateReportAcrossASecondOutageUndoesTheFirstJump() {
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
            assertEquals(0.0, fresh.heading().getDegrees(), EPS, "it jumped");
            fresh.startLoop(false, false);
            fresh.sample(null, Math.toRadians(4.0));
            for (int i = 0; backAgain && i < 2; i++) {
                fresh.startLoop(true, false);
                fresh.sample(Rotation2d.fromDegrees(3.0), 0.0); // the wheels slipped a degree
            }
            fresh.startLoop(backAgain, true);
            fresh.sample(null, 0.0);
            assertEquals(94.0, fresh.heading().getDegrees(), EPS);
        }
    }

    /** Only what changed within the half second: an older return has nothing to do with it. */
    @Test
    void aReturnFromLongAgoIsNotUndone() {
        loop(90.0, 0.0);
        gone(10.0);
        for (int i = 0; i < 40; i++) {
            loop(95.0, 0.0);
        }
        gone(3.0);
        loop(97.0, 0.0);
        loop(97.0, 0.0);
        assertHeading(97.0);
        loop(97.0, 0.0, true);
        assertHeading(98.0);
    }

    /** A second reboot soon after is one of its own: the first jump is not taken back twice. */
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

    /** After half a second it is a new reboot: nothing is undone, and nothing jumps. */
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
        loop(-55.0, 0.0);
        assertHeading(25.0);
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

        gone(5.0); // only for that outage: after the next one it is believed again
        loop(60.0, 0.0);
        loop(60.0, 0.0);
        assertHeading(56.0);
    }

    @Test
    void aHeadingResetWhileTheGyroAnswersChangesNothingLater() {
        loop(30.0, 0.0);
        heading.headingReset();
        gone(5.0);
        loop(40.0, 0.0);
        loop(40.0, 0.0);
        assertHeading(40.0);
    }

    /** Measured from the reset, the jump is already gone: taking it back would make a new one. */
    @Test
    void aLateReportAfterAHeadingResetDoesNotMoveIt() {
        loop(90.0, 0.0);
        gone(0.0);
        loop(0.0, 0.0);
        loop(0.0, 0.0);
        assertHeading(0.0);
        heading.headingReset();
        loop(0.0, 0.0, true);
        loop(0.0, 0.0);
        assertHeading(0.0);
        assertTrue(heading.rebooted());
        heading.headingReset();
        assertFalse(heading.rebooted());
    }

    @Test
    void twoRebootsInARowKeepTheHeading() {
        loop(90.0, 0.0);
        loop(0.0, 0.0, true);
        loop(5.0, 0.0);
        assertHeading(90.0);
        loop(0.0, 0.0, true);
        loop(-8.0, 0.0);
        loop(-9.0, 0.0);
        assertHeading(89.0);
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
        loop(170.0, 0.0);
        loop(0.0, 0.0, true);
        loop(0.0, 0.0);
        loop(20.0, 0.0);
        assertHeading(-170.0);
    }
}
