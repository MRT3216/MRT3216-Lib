// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.util.Collection;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

/** Small geometry helpers used across robots. */
public final class GeometryUtil {
    private GeometryUtil() {}

    /** True if two poses are within a distance and angle tolerance. */
    public static boolean isNear(
            Pose2d a, Pose2d b, double toleranceMeters, Rotation2d angleTolerance) {
        return a.getTranslation().getDistance(b.getTranslation()) <= toleranceMeters
                && Math.abs(a.getRotation().minus(b.getRotation()).getRadians())
                        <= Math.abs(angleTolerance.getRadians());
    }

    /** The pose in {@code poses} closest to {@code from}, or {@code from} if the list is empty. */
    public static Pose2d nearest(Pose2d from, Collection<Pose2d> poses) {
        return poses.isEmpty() ? from : from.nearest(poses);
    }

    /**
     * A robot pose facing a tag, backed off from it. Typical auto-align target: stand {@code
     * distanceMeters} in front of the tag, offset sideways by {@code lateralMeters} (+ = to the
     * robot's left when facing the tag), facing the tag.
     *
     * @param tagPose the tag's field pose (its +X points out of the tag face)
     */
    public static Pose2d poseInFrontOfTag(Pose3d tagPose, double distanceMeters, double lateralMeters) {
        Pose2d tag = tagPose.toPose2d();
        // Step out from the tag face, then turn around so the robot faces the tag.
        return tag.transformBy(new Transform2d(distanceMeters, -lateralMeters, Rotation2d.PI));
    }

    /** Heading that points from {@code from} toward {@code to}. */
    public static Rotation2d angleTo(Translation2d from, Translation2d to) {
        Translation2d delta = to.minus(from);
        return new Rotation2d(Math.atan2(delta.getY(), delta.getX()));
    }
}
