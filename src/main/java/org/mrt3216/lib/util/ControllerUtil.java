// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/** Joystick shaping shared by every robot's teleop drive. Pure math, so it is unit tested. */
public final class ControllerUtil {
    private ControllerUtil() {}

    /**
     * Converts two stick axes into a translation of magnitude 0 to 1, with a circular deadband and a
     * squared response for fine control at low speed.
     *
     * @param x forward axis, already sign-corrected (+ = away from driver)
     * @param y left axis, already sign-corrected (+ = left)
     * @param deadband deadband on the stick magnitude, 0 to 1
     */
    public static Translation2d linearVelocityFromSticks(double x, double y, double deadband) {
        double magnitude = MathUtil.applyDeadband(Math.min(1.0, Math.hypot(x, y)), deadband);
        if (magnitude == 0.0) {
            return Translation2d.ZERO;
        }
        double direction = Math.atan2(y, x);
        magnitude = magnitude * magnitude;
        return new Translation2d(magnitude * Math.cos(direction), magnitude * Math.sin(direction));
    }

    /**
     * Shapes a rotation axis: deadband, then squared with the sign kept.
     *
     * @param omega rotation axis, -1 to 1 (+ = counterclockwise)
     * @param deadband deadband, 0 to 1
     */
    public static double shapeRotation(double omega, double deadband) {
        double value = MathUtil.applyDeadband(omega, deadband);
        return Math.copySign(value * value, value);
    }
}
