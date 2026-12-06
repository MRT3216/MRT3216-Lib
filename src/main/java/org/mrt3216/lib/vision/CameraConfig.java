// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import org.wpilib.math.geometry.Transform3d;

/**
 * One camera on a robot. Filled in per robot.
 *
 * @param name camera name, exactly as in the PhotonVision UI (or the Limelight hostname)
 * @param robotToCamera camera pose from the robot center on the floor, WPILib axes: +x forward,
 *     +y left, +z up; pitch is positive when the camera points down
 * @param stdDevFactor trust multiplier relative to the best camera; above 1 trusts it less
 * @param role what this camera is used for
 * @param allowConstrained whether precision mode may use this camera's single-tag solves with
 *     tighter trust (for auto-align)
 * @param maxSingleTagDistanceMeters single-tag poses farther than this are rejected
 * @param logOnly log this camera's accepted poses but never send them to the pose estimator (for
 *     comparing a new camera or system against the trusted ones)
 */
public record CameraConfig(
        String name,
        Transform3d robotToCamera,
        double stdDevFactor,
        Role role,
        boolean allowConstrained,
        double maxSingleTagDistanceMeters,
        boolean logOnly) {

    /** Default single-tag range limit. */
    public static final double DEFAULT_MAX_SINGLE_TAG_DISTANCE = 3.5;

    /** What a camera is for. */
    public enum Role {
        /** AprilTag localization. */
        POSE,
        /** Object detection only; never used for pose. */
        OBJECT,
        /** Both. */
        BOTH
    }

    /** A pose camera with default trust and limits. */
    public CameraConfig(String name, Transform3d robotToCamera) {
        this(name, robotToCamera, 1.0, Role.POSE, false, DEFAULT_MAX_SINGLE_TAG_DISTANCE, false);
    }

    /** True if this camera's AprilTag poses should be processed. */
    public boolean usedForPose() {
        return role != Role.OBJECT;
    }

    /** A copy with a different trust factor. */
    public CameraConfig withStdDevFactor(double factor) {
        return new CameraConfig(
                name, robotToCamera, factor, role, allowConstrained, maxSingleTagDistanceMeters, logOnly);
    }

    /** A copy that is (or is not) log-only. */
    public CameraConfig withLogOnly(boolean value) {
        return new CameraConfig(
                name, robotToCamera, stdDevFactor, role, allowConstrained, maxSingleTagDistanceMeters, value);
    }

    /** A copy with precision-mode use allowed or not. */
    public CameraConfig withAllowConstrained(boolean value) {
        return new CameraConfig(
                name, robotToCamera, stdDevFactor, role, value, maxSingleTagDistanceMeters, logOnly);
    }

    /** A copy with a different single-tag range limit. */
    public CameraConfig withMaxSingleTagDistance(double meters) {
        return new CameraConfig(
                name, robotToCamera, stdDevFactor, role, allowConstrained, meters, logOnly);
    }

    /** A copy with a different role. */
    public CameraConfig withRole(Role value) {
        return new CameraConfig(
                name, robotToCamera, stdDevFactor, value, allowConstrained, maxSingleTagDistanceMeters, logOnly);
    }
}
