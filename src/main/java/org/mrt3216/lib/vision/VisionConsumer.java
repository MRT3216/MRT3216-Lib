// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * Where vision measurements go, normally the drive's pose estimator. It also tells vision the
 * robot's heading history and turn rate, which the gyro owns.
 */
public interface VisionConsumer extends VisionProcessor.RobotHistory {
    void addVisionMeasurement(
            Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> visionMeasurementStdDevs);

    /** Current robot heading on the field. */
    Rotation2d getRotation();

    /**
     * Turns the robot's heading by this much and keeps its position. Vision asks for it only when
     * {@link Vision#correctHeadingAfterRestart} allows it, until it was done once.
     *
     * <p>No default, so that a wrapper around the drive cannot forget to pass it on.
     *
     * @return whether the heading was turned. False if it may not be now: vision asks again.
     */
    boolean turnHeading(Rotation2d by);

    /**
     * How many times the robot's heading was set, other than by {@link #turnHeading}. No default, as
     * above: without it vision would overrule the driver.
     */
    int headingSetCount();

    @Override
    default Optional<Rotation2d> headingAt(double timestampSeconds) {
        return Optional.empty();
    }

    @Override
    default double yawRateRadPerSec() {
        return 0.0;
    }
}
