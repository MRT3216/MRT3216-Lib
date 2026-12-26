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
     * The way to turn the robot's heading, or empty when vision cannot. A wrapper around the drive that
     * does not pass it on makes {@link Vision#correctHeadingAfterRestart} fail at boot.
     */
    default Optional<HeadingControl> headingControl() {
        return Optional.empty();
    }

    /**
     * Turning the robot's heading, together with knowing when it may be and who else set it: without
     * those, vision would use a wrong tag map or overrule the driver.
     */
    interface HeadingControl {
        /**
         * Turns the robot's heading by this much and keeps its position. By nothing when the cameras
         * agree with a guess, which is from the cameras then. Vision asks for it only when
         * {@link Vision#correctHeadingAfterRestart} or {@link
         * Vision#correctHeadingWhileDisabled} allows it.
         *
         * @return whether the heading was turned. False if it may not be now: vision asks again.
         */
        boolean turnHeading(Rotation2d by);

        /**
         * Whether a heading from vision may be used now. While it may not, what the cameras see is not
         * kept for later either.
         */
        boolean mayTurnHeading();

        /** What set the heading no longer counts: from now on it is a guess. */
        void doubtHeading();

        /** Where the robot's heading comes from. */
        HeadingSource headingSource();

        /** How many times the robot's heading was set, other than by {@link #turnHeading}. */
        int headingSetCount();

        /**
         * How many of those can have been the driver: with a Driver Station connected, and not during
         * auto. Without one it is the robot code's own start, and in auto it is the auto itself.
         */
        int headingSetByDriverCount();
    }

    @Override
    default Optional<Rotation2d> headingAt(double timestampSeconds) {
        return Optional.empty();
    }

    @Override
    default double yawRateRadPerSec() {
        return 0.0;
    }
}
