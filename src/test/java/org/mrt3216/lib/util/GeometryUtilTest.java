// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;

class GeometryUtilTest {
    private static final double EPS = 1e-9;

    @Test
    void poseInFrontOfTagFacesTheTag() {
        // Tag at (5, 3) facing -X (toward the blue wall)
        Pose3d tag = new Pose3d(5.0, 3.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI));
        Pose2d robot = GeometryUtil.poseInFrontOfTag(tag, 1.0, 0.0);
        assertEquals(4.0, robot.getX(), EPS);
        assertEquals(3.0, robot.getY(), EPS);
        assertEquals(0.0, robot.getRotation().getRadians(), 1e-6);
    }

    @Test
    void lateralOffsetIsToRobotLeft() {
        Pose3d tag = new Pose3d(5.0, 3.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI));
        // Robot faces +X, so its left is +Y.
        Pose2d robot = GeometryUtil.poseInFrontOfTag(tag, 1.0, 0.2);
        assertEquals(3.2, robot.getY(), EPS);
    }

    @Test
    void isNearChecksDistanceAndAngle() {
        Pose2d a = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(0));
        Pose2d b = new Pose2d(1.01, 1.0, Rotation2d.fromDegrees(1));
        assertTrue(GeometryUtil.isNear(a, b, 0.02, Rotation2d.fromDegrees(2)));
        assertFalse(GeometryUtil.isNear(a, b, 0.005, Rotation2d.fromDegrees(2)));
        assertFalse(GeometryUtil.isNear(a, b, 0.02, Rotation2d.fromDegrees(0.5)));
    }

    @Test
    void angleToPointsAtTarget() {
        assertEquals(
                90.0,
                GeometryUtil.angleTo(new Translation2d(1, 1), new Translation2d(1, 3)).getDegrees(),
                1e-6);
    }

    @Test
    void isNearAllowsTheToleranceItselfInEitherDirection() {
        Pose2d a = new Pose2d(1.0, 1.0, Rotation2d.ZERO);
        Rotation2d tolerance = new Rotation2d(0.25);
        for (double sign : new double[] {-1.0, 1.0}) {
            Pose2d atLimit = new Pose2d(1.0 + sign * 0.5, 1.0, new Rotation2d(sign * 0.25));
            assertTrue(GeometryUtil.isNear(atLimit, a, 0.5, tolerance));
            assertTrue(GeometryUtil.isNear(atLimit, a, 0.5, tolerance.unaryMinus()), "a size has no sign");
            assertFalse(GeometryUtil.isNear(atLimit, a, 0.49, tolerance));
            assertFalse(GeometryUtil.isNear(atLimit, a, 0.5, new Rotation2d(0.24)));
        }
    }

    @Test
    void isNearComparesHeadingsAcrossTheHalfTurn() {
        Pose2d a = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(179.0));
        Pose2d b = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(-179.0));
        assertTrue(GeometryUtil.isNear(a, b, 0.1, Rotation2d.fromDegrees(3.0)));
        assertTrue(GeometryUtil.isNear(b, a, 0.1, Rotation2d.fromDegrees(3.0)));
        assertFalse(GeometryUtil.isNear(a, b, 0.1, Rotation2d.fromDegrees(1.0)));
    }

    @Test
    void nearestPicksTheClosestPoseOrStaysPut() {
        Pose2d from = new Pose2d(5.0, 4.0, Rotation2d.ZERO);
        Pose2d far = new Pose2d(1.0, 4.0, Rotation2d.ZERO);
        Pose2d near = new Pose2d(6.0, 4.0, Rotation2d.PI);
        assertEquals(near, GeometryUtil.nearest(from, List.of(far, near)));
        assertEquals(near, GeometryUtil.nearest(from, List.of(near, far)));
        assertEquals(from, GeometryUtil.nearest(from, List.of()));
    }
}
