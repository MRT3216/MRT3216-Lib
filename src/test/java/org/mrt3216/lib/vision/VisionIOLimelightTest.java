// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;

/**
 * {@link VisionIOLimelight#limelightCameraPose} turns a WPILib robot-to-camera transform into the
 * Limelight's [forward, side, up, roll, pitch, yaw]. Limelight robot space is X forward, Y right,
 * Z up, so WPILib's left-positive Y flips, and pitch flips (Limelight's positive pitch is up). Roll
 * and yaw pass through until a bench check settles their direction (Lib issue #33).
 */
class VisionIOLimelightTest {
    private static final double EPS = 1e-9;

    @Test
    void aCameraOnTheRightIsReportedOnTheRight() {
        // WPILib Y is positive left, so 4 inches to the right is a negative Y.
        double[] pose =
                VisionIOLimelight.limelightCameraPose(
                        new Transform3d(new Translation3d(0.30, -0.1016, 0.50), Rotation3d.ZERO));
        assertArrayEquals(new double[] {0.30, 0.1016, 0.50, 0.0, 0.0, 0.0}, pose, EPS);
    }

    @Test
    void pitchedUpIsPositivePitchAndRollYawPassThrough() {
        // Pitched up 10 degrees: WPILib pitch is positive pointing down, so -10 here.
        double[] pose =
                VisionIOLimelight.limelightCameraPose(
                        new Transform3d(
                                Translation3d.ZERO,
                                new Rotation3d(
                                        UnitConversions.degreesToRadians(20),
                                        UnitConversions.degreesToRadians(-10),
                                        UnitConversions.degreesToRadians(15))));
        assertArrayEquals(new double[] {0.0, 0.0, 0.0, 20.0, 10.0, 15.0}, pose, EPS);
    }

    @Test
    void mountRightPitchedUpAndYawedTogether() {
        double[] pose =
                VisionIOLimelight.limelightCameraPose(
                        new Transform3d(
                                new Translation3d(0.25, -0.10, 0.45),
                                new Rotation3d(
                                        UnitConversions.degreesToRadians(5),
                                        UnitConversions.degreesToRadians(-10),
                                        UnitConversions.degreesToRadians(15))));
        assertArrayEquals(new double[] {0.25, 0.10, 0.45, 5.0, 10.0, 15.0}, pose, EPS);
    }

    @Test
    void identityStaysZero() {
        double[] pose = VisionIOLimelight.limelightCameraPose(Transform3d.ZERO);
        assertArrayEquals(new double[] {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, pose, EPS);
    }
}
