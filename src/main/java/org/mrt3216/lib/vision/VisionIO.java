// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Hardware abstraction for one camera.
 *
 * <p>An IO reports what the camera saw, in the camera's own frame, and nothing else: no
 * robot-to-camera math and no filtering. All of that happens in {@link VisionProcessor} on the
 * logged inputs, so a replay can try a corrected camera transform or new trust values without
 * driving again.
 */
public interface VisionIO {
    @AutoLog
    class VisionIOInputs {
        public boolean connected = false;

        /** Why the camera cannot be read (its frames are ignored meanwhile); empty when it can. */
        public String error = "";

        /**
         * Whether the camera sees a target now. False with no target, no camera or no recent frame,
         * so "no target" and "dead ahead" can be told apart.
         */
        public boolean hasTarget = false;

        /** Angle to the best target in the newest frame, for simple aiming; zero with no target. */
        public TargetObservation latestTargetObservation =
                new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);

        /** One entry per unread camera frame (PhotonVision). */
        public FrameObservation[] frames = new FrameObservation[0];

        /** Every AprilTag seen in those frames; {@code frameIndex} points into {@link #frames}. */
        public TagObservation[] tags = new TagObservation[0];

        /**
         * Robot poses already solved by the camera (Limelight MegaTag 1 and 2). These are in the
         * robot frame, unlike everything else here.
         */
        public RobotPoseObservation[] robotPoses = new RobotPoseObservation[0];

        /** Tag IDs used by each robot pose, in order; see {@link RobotPoseObservation#firstTagIndex}. */
        public int[] robotPoseTagIds = new int[0];
    }

    /** Angle to a target, for simple aiming. Not used for pose estimation. */
    record TargetObservation(Rotation2d tx, Rotation2d ty) {}

    /**
     * One camera frame.
     *
     * @param timestamp capture time, seconds, robot time base
     * @param hasMultitag whether the coprocessor solved a multi-tag camera pose for this frame
     * @param fieldToCamera the multi-tag camera pose ({@link Transform3d#ZERO} if none)
     * @param multitagReprojectionError reprojection error of the multi-tag solve, pixels
     */
    record FrameObservation(
            double timestamp,
            boolean hasMultitag,
            Transform3d fieldToCamera,
            double multitagReprojectionError) {}

    /**
     * One AprilTag in one frame.
     *
     * @param frameIndex index of its frame in {@link VisionIOInputs#frames}
     * @param id fiducial ID
     * @param bestCameraToTarget lowest-error solve of the tag from the camera
     * @param altCameraToTarget the other (mirror) solution of the same tag
     * @param ambiguity ratio of best to alt error, 0 to 1 (lower is clearer); PhotonVision's -1 means
     *     that this tag has no 3D solve of its own
     * @param usedInMultitag whether the coprocessor used this tag in the frame's multi-tag solve
     */
    record TagObservation(
            int frameIndex,
            int id,
            Transform3d bestCameraToTarget,
            Transform3d altCameraToTarget,
            double ambiguity,
            boolean usedInMultitag) {}

    /**
     * A robot pose solved on the camera (Limelight).
     *
     * @param timestamp capture time, seconds, robot time base
     * @param robotPose field-relative robot pose
     * @param tagCount tags used
     * @param averageTagDistance mean camera-to-tag distance of the tags used, meters
     * @param type which solver produced it
     * @param firstTagIndex where this pose's tag IDs start in {@link VisionIOInputs#robotPoseTagIds}
     *     ({@code tagCount} entries)
     */
    record RobotPoseObservation(
            double timestamp,
            Pose3d robotPose,
            int tagCount,
            double averageTagDistance,
            RobotPoseType type,
            int firstTagIndex) {}

    /** Which camera-side solver produced a robot pose. */
    enum RobotPoseType {
        /** Limelight MegaTag 1: full 3D solve, heading included. Logged only, never fused. */
        MEGATAG_1,
        /** Limelight MegaTag 2: uses our gyro heading, so position only. */
        MEGATAG_2
    }

    default void updateInputs(VisionIOInputs inputs) {}

    /**
     * Gives the IO the robot heading and turn rate. Called every loop before {@link #updateInputs}.
     * A Limelight needs it for MegaTag 2; other cameras ignore it.
     */
    default void setRobotOrientation(Rotation2d heading, double yawRateRadPerSec) {}
}
