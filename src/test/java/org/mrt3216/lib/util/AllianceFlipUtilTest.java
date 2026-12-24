// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class AllianceFlipUtilTest {
    private static final double EPS = 1e-9;

    @AfterEach
    void reset() {
        AllianceFlipUtil.configure(16.541, 8.069, AllianceFlipUtil.Symmetry.ROTATIONAL);
    }

    @Test
    void noFlipLeavesPoseAlone() {
        Pose2d pose = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30));
        assertEquals(pose, AllianceFlipUtil.apply(pose, false));
    }

    @Test
    void rotationalFlipMirrorsBothAxesAndTurnsAround() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
        Pose2d flipped = AllianceFlipUtil.apply(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30)), true);
        assertEquals(-1.0, flipped.getX(), EPS);
        assertEquals(-2.0, flipped.getY(), EPS);
        assertEquals(-150.0, flipped.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void mirroredFlipKeepsYAndReflectsHeading() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.MIRRORED);
        Pose2d flipped = AllianceFlipUtil.apply(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30)), true);
        assertEquals(-1.0, flipped.getX(), EPS);
        assertEquals(2.0, flipped.getY(), EPS);
        assertEquals(150.0, flipped.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void flippingTwiceIsIdentity() {
        Pose2d pose = new Pose2d(3.3, 4.4, Rotation2d.fromDegrees(-70));
        Pose2d twice = AllianceFlipUtil.apply(AllianceFlipUtil.apply(pose, true), true);
        assertEquals(pose.getX(), twice.getX(), EPS);
        assertEquals(pose.getY(), twice.getY(), EPS);
        assertEquals(pose.getRotation().getDegrees(), twice.getRotation().getDegrees(), 1e-6);
    }
}
