// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.OdometryGuard.Reject;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;

/**
 * Where {@link OdometryGuard} draws the line between a fast wheel and a bad reading, and what a
 * module that is left out gets instead. The robot tops out at 4 m/s.
 */
class OdometryGuardLimitsTest {
    private static final Translation2d[] MODULES = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)
    };
    private static final boolean[] ALL = {true, true, true, true};
    private static final boolean[] WITHOUT_2 = {true, true, false, true};

    private OdometryGuard guard;

    @BeforeEach
    void start() {
        guard = new OdometryGuard(MODULES, 4.0);
        sample(guard, 0.0, ALL, all(0.0, 0.0));
    }

    /** One sample of all modules, some of which may not be answering. */
    private static void sample(
            OdometryGuard guard, double seconds, boolean[] answering, SwerveModulePosition[] raw) {
        guard.update(seconds, answering, raw);
    }

    private static SwerveModulePosition[] all(double meters, double degrees) {
        SwerveModulePosition[] out = new SwerveModulePosition[4];
        Arrays.setAll(
                out, i -> new SwerveModulePosition(meters, Rotation2d.fromDegrees(degrees)));
        return out;
    }

    /** What the guard says to module 3 having gone {@code meters} in {@code seconds}. */
    private Reject travels(double meters, double seconds) {
        OdometryGuard fresh = new OdometryGuard(MODULES, 4.0);
        sample(fresh, 1.0, ALL, all(5.0, 0.0));
        SwerveModulePosition[] raw = all(5.0, 0.0);
        raw[3] = new SwerveModulePosition(5.0 + meters, Rotation2d.ZERO);
        sample(fresh, 1.0 + seconds, ALL, raw);
        return fresh.reject(3);
    }

    /** A full battery and a wheel that spins: a quarter above the robot's top speed is real. */
    @Test
    void aWheelMayBeAQuarterFasterThanTheRobotsTopSpeedAndNoMore() {
        // 0.1 s at 5 m/s is 0.5 m.
        assertEquals(Reject.NONE, travels(0.5, 0.1));
        assertEquals(Reject.NONE, travels(-0.5, 0.1));
        assertEquals(Reject.JUMP, travels(0.55, 0.1));
        assertEquals(Reject.JUMP, travels(-0.55, 0.1));
    }

    /** After a pause of the thread, two samples can carry almost the same time. */
    @Test
    void samplesStampedCloserThanTheyWereTakenAreNotJumps() {
        for (double seconds : new double[] {0.001, 1e-6}) {
            // 20 ms at 5 m/s, and 2 cm for the jitter of the time stamps.
            assertEquals(Reject.NONE, travels(0.115, seconds));
            assertEquals(Reject.JUMP, travels(0.13, seconds));
        }
    }

    /** Checked from the newest sample each time, not from the first one. */
    @Test
    void timeThatHasPassedBeforeDoesNotExcuseAJump() {
        for (int i = 1; i <= 50; i++) {
            sample(guard, i * 0.02, ALL, all(0.0, 0.0));
        }
        SwerveModulePosition[] raw = all(0.0, 0.0);
        raw[0] = new SwerveModulePosition(0.3, Rotation2d.ZERO);
        sample(guard, 1.02, ALL, raw);
        assertEquals(Reject.JUMP, guard.reject(0));
    }

    /** Every wheel keeps its sign: a robot that backs up must not seem to drive ahead. */
    @Test
    void wheelsThatRollBackwardsCountBackwards() {
        sample(guard, 0.02, ALL, all(-0.05, 30.0));
        for (SwerveModulePosition position : guard.positions()) {
            assertEquals(-0.05, position.distance, 1e-9);
            assertEquals(30.0, position.angle.getDegrees(), 1e-9);
        }
        sample(guard, 0.04, ALL, all(-0.02, 30.0));
        assertEquals(-0.02, guard.positions()[0].distance, 1e-9, "and ahead again");
    }

    /** An infinite reading must not become the baseline of the good one after it. */
    @Test
    void anInfiniteReadingIsLeftOutAndTheNextOneIsOnlyABaseline() {
        for (double bad : new double[] {Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            SwerveModulePosition[] raw = all(0.0, 0.0);
            raw[1] = new SwerveModulePosition(bad, Rotation2d.ZERO);
            sample(guard, 0.02, ALL, raw);
            assertEquals(Reject.NOT_FINITE, guard.reject(1));
            sample(guard, 0.04, ALL, all(0.0, 0.0));
            assertEquals(Reject.NEW_BASELINE, guard.reject(1));
            sample(guard, 0.06, ALL, all(0.0, 0.0));
            assertEquals(Reject.NONE, guard.reject(1));
            assertEquals(0.0, guard.positions()[1].distance, 1e-9);
        }
    }

    /** What a wheel rolled while nobody could hear it is counted through the other wheels. */
    @Test
    void aSmallStepOverAnOutageIsNotCountedTwice() {
        sample(guard, 0.02, WITHOUT_2, all(0.05, 0.0));
        sample(guard, 0.04, ALL, all(0.10, 0.0));
        assertEquals(Reject.NEW_BASELINE, guard.reject(2));
        assertEquals(0.10, guard.positions()[2].distance, 1e-9);
        sample(guard, 0.06, ALL, all(0.15, 0.0));
        assertEquals(Reject.NONE, guard.reject(2));
        assertEquals(0.15, guard.positions()[2].distance, 1e-9);
    }

    /** Standing still, the wheels give no direction. A zero would look like the module turned. */
    @Test
    void aMissingModuleKeepsItsAngleWhileTheRobotStands() {
        sample(guard, 0.02, WITHOUT_2, all(0.05, 60.0));
        assertEquals(60.0, guard.positions()[2].angle.getDegrees(), 1e-6);
        sample(guard, 0.04, WITHOUT_2, all(0.05, 60.0));
        assertEquals(60.0, guard.positions()[2].angle.getDegrees(), 1e-6);
        assertEquals(0.05, guard.positions()[2].distance, 1e-9);
    }

    /** Even at walking pace: 2 mm in a sample. */
    @Test
    void aMissingModuleFollowsASlowMoveInANewDirection() {
        sample(guard, 0.02, WITHOUT_2, all(0.05, 60.0));
        sample(guard, 0.024, WITHOUT_2, all(0.052, -30.0));
        assertEquals(-30.0, guard.positions()[2].angle.getDegrees(), 1e-6);
        assertEquals(0.052, guard.positions()[2].distance, 1e-9);
    }

    /** A turn from before must not go on while nothing says how the robot moves. */
    @Test
    void holdingSaysTheRobotDoesNotTurn() {
        SwerveModulePosition[] turning = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            // At right angles to the arm, 0.02 rad to the left.
            turning[i] =
                    new SwerveModulePosition(
                            0.02 * MODULES[i].getNorm(),
                            new Rotation2d(Math.atan2(MODULES[i].getX(), -MODULES[i].getY())));
        }
        sample(guard, 0.02, ALL, turning);
        assertEquals(0.02, guard.headingChangeRad(), 1e-9);
        sample(guard, 0.04, new boolean[] {false, false, false, true}, turning);
        assertTrue(guard.isHolding());
        assertEquals(0.0, guard.headingChangeRad(), 0.0);
    }

    /** The estimator and the drive keep these arrays; neither may reach into the guard with them. */
    @Test
    void theGuardSharesNoPositionsWithItsCallers() {
        Translation2d[] modules = MODULES.clone();
        OdometryGuard own = new OdometryGuard(modules, 4.0);
        Arrays.fill(modules, Translation2d.ZERO);
        SwerveModulePosition[] raw = all(0.0, 0.0);
        sample(own, 0.0, ALL, raw);
        for (SwerveModulePosition position : raw) {
            position.distance = 0.05; // the caller fills the same objects again
        }
        sample(own, 0.02, ALL, raw);
        assertEquals(0.05, own.positions()[0].distance, 1e-9);
        for (SwerveModulePosition position : own.positions()) {
            position.distance = 99.0;
        }
        assertEquals(0.05, own.positions()[0].distance, 1e-9);

        SwerveModulePosition[] turning = all(0.05, 0.0);
        turning[0] = new SwerveModulePosition(0.05 - 0.006, Rotation2d.ZERO);
        turning[1] = new SwerveModulePosition(0.05 + 0.006, Rotation2d.ZERO);
        sample(own, 0.04, new boolean[] {true, true, false, false}, turning);
        assertEquals(0.02, own.headingChangeRad(), 1e-9, "12 mm over the 0.6 m between them");
    }

    /** Never divides by zero, even for a config whose module places were never filled in. */
    @Test
    void modulesInOnePlaceGiveNoTurnInsteadOfNoNumber() {
        Translation2d[] same = new Translation2d[4];
        Arrays.fill(same, Translation2d.ZERO);
        OdometryGuard flat = new OdometryGuard(same, 4.0);
        sample(flat, 0.0, ALL, all(0.0, 0.0));
        sample(flat, 0.02, WITHOUT_2, all(0.05, 0.0));
        assertEquals(0.0, flat.headingChangeRad(), 0.0);
        assertEquals(0.05, flat.positions()[2].distance, 1e-9);
    }
}
