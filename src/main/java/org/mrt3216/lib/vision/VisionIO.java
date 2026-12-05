// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

/** Hardware abstraction for one camera. All pose filtering happens on the logged inputs. */
public interface VisionIO {
    @AutoLog
    class VisionIOInputs {
        public boolean connected = false;
        public TargetObservation latestTargetObservation =
                new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
        public PoseObservation[] poseObservations = new PoseObservation[0];
        public int[] tagIds = new int[0];
    }

    /** Angle to the best target, for simple aiming. Not used for pose estimation. */
    record TargetObservation(Rotation2d tx, Rotation2d ty) {}

    /** One robot pose estimate from one camera frame. */
    record PoseObservation(
            double timestamp,
            Pose3d pose,
            double ambiguity,
            int tagCount,
            double averageTagDistance,
            PoseObservationType type) {}

    /** Where a pose observation came from. */
    enum PoseObservationType {
        MEGATAG_1,
        MEGATAG_2,
        PHOTONVISION
    }

    default void updateInputs(VisionIOInputs inputs) {}
}
