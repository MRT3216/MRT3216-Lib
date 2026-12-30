// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Math for checking a camera's CAD mount. With the robot at a measured pose facing a tag, the
 * camera's view of the tag gives the mount: robotToCamera = robotPose^-1 * tagPose *
 * cameraToTarget^-1. Compare that with CAD; if they differ by more than about 1 cm or 1 degree,
 * find out why (a mount, a sign, a unit) rather than pasting the solved value in.
 */
public final class CameraTransformCheck {
    private CameraTransformCheck() {}

    /** The camera mount implied by one tag sighting from a known robot pose. */
    public static Transform3d solveRobotToCamera(
            Pose3d robotPose, Pose3d tagPose, Transform3d cameraToTarget) {
        return new Transform3d(robotPose, tagPose).plus(cameraToTarget.inverse());
    }

    /** Averages several camera-to-tag solves (translation mean, rotation mean about the first). */
    public static Transform3d average(List<Transform3d> samples) {
        if (samples.isEmpty()) {
            return Transform3d.ZERO;
        }
        Translation3d translationSum = Translation3d.ZERO;
        Rotation3d reference = samples.get(0).getRotation();
        Translation3d rotationVectorSum = Translation3d.ZERO;
        for (Transform3d sample : samples) {
            translationSum = translationSum.plus(sample.getTranslation());
            var delta = sample.getRotation().relativeTo(reference).toVector();
            rotationVectorSum =
                    rotationVectorSum.plus(new Translation3d(delta.get(0), delta.get(1), delta.get(2)));
        }
        int n = samples.size();
        Translation3d meanDelta = rotationVectorSum.div(n);
        Rotation3d meanRotation =
                new Rotation3d(meanDelta.toVector()).rotateBy(reference);
        return new Transform3d(translationSum.div(n), meanRotation);
    }

    /** Position difference between two mounts, meters. */
    public static double translationError(Transform3d solved, Transform3d cad) {
        return solved.getTranslation().getDistance(cad.getTranslation());
    }

    /**
     * Rotation difference between two mounts, radians, 0 to pi. {@code Rotation3d.getAngle} runs to 2
     * pi, so a perfect mount could read 360 degrees when the camera wrote its rotation as the other,
     * equal quaternion; the rotation vector takes the short way round.
     */
    public static double rotationError(Transform3d solved, Transform3d cad) {
        return solved.getRotation().relativeTo(cad.getRotation()).toVector().norm();
    }
}
