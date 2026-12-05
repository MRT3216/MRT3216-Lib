// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class ControllerUtilTest {
    private static final double EPS = 1e-9;

    @Test
    void insideDeadbandIsZero() {
        Translation2d v = ControllerUtil.linearVelocityFromSticks(0.05, 0.05, 0.1);
        assertEquals(0.0, v.getNorm(), EPS);
        assertEquals(0.0, ControllerUtil.shapeRotation(0.09, 0.1), EPS);
    }

    @Test
    void fullStickIsFullSpeed() {
        assertEquals(1.0, ControllerUtil.linearVelocityFromSticks(1.0, 0.0, 0.1).getX(), EPS);
        assertEquals(-1.0, ControllerUtil.linearVelocityFromSticks(0.0, -1.0, 0.1).getY(), EPS);
        assertEquals(-1.0, ControllerUtil.shapeRotation(-1.0, 0.1), EPS);
    }

    @Test
    void diagonalIsClampedToUnitCircle() {
        Translation2d v = ControllerUtil.linearVelocityFromSticks(1.0, 1.0, 0.1);
        assertEquals(1.0, v.getNorm(), EPS);
        assertEquals(v.getX(), v.getY(), EPS);
    }

    @Test
    void responseIsSquaredAndKeepsSign() {
        double half = ControllerUtil.shapeRotation(-0.55, 0.1); // deadbanded to -0.5
        assertEquals(-0.25, half, EPS);
    }
}
