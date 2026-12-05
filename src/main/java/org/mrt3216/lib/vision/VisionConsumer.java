// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** Anything that accepts vision pose measurements, normally the drive's pose estimator. */
@FunctionalInterface
public interface VisionConsumer {
    void addVisionMeasurement(
            Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> visionMeasurementStdDevs);
}
