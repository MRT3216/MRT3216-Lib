// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.shooting;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.shooting.ShotSolver.Config;
import org.mrt3216.lib.shooting.ShotSolver.Solution;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class ShotSolverTest {
    private static final double EPS = 1e-6;
    private static final Translation2d TARGET = new Translation2d(5.0, 0.0);
    private static final ChassisVelocities STILL = new ChassisVelocities();

    /** Launcher at the robot center facing forward, no delay, time of flight 0.2 s per meter. */
    private static Config config(Transform2d robotToLauncher, double delay) {
        return new Config(robotToLauncher, delay, d -> 0.2 * d, 0.0, 1.0, 8.0, 20, 1e-6);
    }

    private static final Config CENTERED = config(new Transform2d(), 0.0);

    @Test
    void stillRobotAimsStraightAtTheTarget() {
        Solution s = new ShotSolver(CENTERED).solve(Pose2d.ZERO, STILL, TARGET);
        assertEquals(0.0, s.robotHeading().getRadians(), EPS);
        assertEquals(5.0, s.distanceMeters(), EPS);
        assertEquals(1.0, s.timeOfFlightSecs(), EPS);
        assertEquals(0.0, s.headingRateRadPerSec(), EPS);
        assertTrue(s.valid());
    }

    @Test
    void drivingStraightAtTheTargetShortensTheShot() {
        // Closing at 2 m/s: aim point moves away so the shot is softer, heading unchanged.
        ChassisVelocities toward = new ChassisVelocities(2.0, 0.0, 0.0);
        Solution s = new ShotSolver(CENTERED).solve(Pose2d.ZERO, toward, TARGET);
        assertEquals(0.0, s.robotHeading().getRadians(), EPS);
        assertEquals(0.0, s.aimPoint().getY(), EPS);
        // Fixed point d = 5 - 2 * 0.2 d, so d = 5 / 1.4.
        assertEquals(5.0 / 1.4, s.distanceMeters(), 1e-5);
    }

    @Test
    void dragShrinksTheLead() {
        ChassisVelocities left = new ChassisVelocities(0.0, 2.0, 0.0);
        Config withDrag =
                new Config(new Transform2d(), 0.0, d -> 0.2 * d, 0.375, 1.0, 8.0, 20, 1e-6);
        Solution plain = new ShotSolver(CENTERED).solve(Pose2d.ZERO, left, TARGET);
        Solution dragged = new ShotSolver(withDrag).solve(Pose2d.ZERO, left, TARGET);
        assertTrue(Math.abs(dragged.aimPoint().getY()) < Math.abs(plain.aimPoint().getY()));
        ShotSolver solver = new ShotSolver(withDrag);
        assertEquals(0.375 * (1.0 - Math.exp(-1.0 / 0.375)), solver.driftTime(1.0), EPS);
    }

    @Test
    void outOfRangeShotsAreNotValid() {
        Solution far =
                new ShotSolver(CENTERED).solve(Pose2d.ZERO, STILL, new Translation2d(10.0, 0.0));
        assertTrue(far.converged());
        assertFalse(far.inRange());
        assertFalse(far.valid());
    }

    @Test
    void movingSidewaysLeadsTheShotSoThePieceLandsOnTheTarget() {
        ChassisVelocities left = new ChassisVelocities(0.0, 2.0, 0.0);
        Solution s = new ShotSolver(CENTERED).solve(Pose2d.ZERO, left, TARGET);
        assertTrue(s.converged());
        // Aim point is behind the target along the robot's motion.
        assertTrue(s.aimPoint().getY() < 0.0);
        // The piece flies toward the aim point and drifts with the robot: it lands on the target.
        Translation2d landing =
                s.aimPoint().plus(new Translation2d(0.0, 2.0).times(s.timeOfFlightSecs()));
        assertEquals(TARGET.getX(), landing.getX(), 1e-4);
        assertEquals(TARGET.getY(), landing.getY(), 1e-4);
        // Time of flight matches the distance actually flown to the aim point.
        assertEquals(0.2 * s.distanceMeters(), s.timeOfFlightSecs(), EPS);
    }

    @Test
    void phaseDelayShootsFromWhereTheRobotWillBe() {
        ChassisVelocities forward = new ChassisVelocities(2.0, 0.0, 0.0);
        Solution s = new ShotSolver(config(new Transform2d(), 0.1)).solve(Pose2d.ZERO, forward, TARGET);
        assertEquals(0.2, s.launcherPosition().getX(), EPS);
    }

    @Test
    void aRearFacingLauncherTurnsTheRobotAround() {
        Config rear = config(new Transform2d(new Translation2d(), Rotation2d.PI), 0.0);
        Solution s = new ShotSolver(rear).solve(Pose2d.ZERO, STILL, TARGET);
        assertEquals(Math.PI, Math.abs(s.robotHeading().getRadians()), EPS);
    }

    @Test
    void anOffsetLauncherIsPlacedOnTheField() {
        // Launcher 0.5 m to the robot's left; robot faces +y, so the launcher is at -x.
        Config offset = config(new Transform2d(new Translation2d(0.0, 0.5), new Rotation2d()), 0.0);
        Pose2d facingLeft = new Pose2d(1.0, 0.0, new Rotation2d(Math.PI / 2));
        Solution s = new ShotSolver(offset).solve(facingLeft, STILL, TARGET);
        assertEquals(0.5, s.launcherPosition().getX(), EPS);
        assertEquals(0.0, s.launcherPosition().getY(), EPS);
        assertEquals(4.5, s.distanceMeters(), EPS);
    }

    @Test
    void headingRateMatchesTheBearingChangeFromMotion() {
        // Moving +y past a target dead ahead: the bearing turns clockwise at about v / d.
        Config noLead = new Config(new Transform2d(), 0.0, d -> 0.0, 0.0, 1.0, 8.0, 1, 1e-6);
        Solution s =
                new ShotSolver(noLead).solve(Pose2d.ZERO, new ChassisVelocities(0.0, 1.0, 0.0), TARGET);
        assertEquals(-1.0 / 5.0, s.headingRateRadPerSec(), EPS);
    }

    @Test
    void isAimedUsesTheTargetsAngularSize() {
        Solution s = new ShotSolver(CENTERED).solve(Pose2d.ZERO, STILL, TARGET);
        double halfWidth = Math.atan2(0.5, 5.0); // about 5.7 degrees
        assertTrue(ShotSolver.isAimed(new Rotation2d(halfWidth * 0.9), s, 0.5, 0.0));
        assertFalse(ShotSolver.isAimed(new Rotation2d(halfWidth * 1.1), s, 0.5, 0.0));
        assertTrue(ShotSolver.isAimed(new Rotation2d(halfWidth * 1.1), s, 0.5, 0.1));
    }
}
