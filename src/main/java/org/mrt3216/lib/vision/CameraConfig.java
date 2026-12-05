// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import org.wpilib.math.geometry.Transform3d;

/**
 * One camera on a robot.
 *
 * @param name camera name as set in the PhotonVision UI (must match exactly)
 * @param robotToCamera camera pose relative to the robot center, on the floor
 * @param stdDevFactor trust multiplier for this camera; above 1 trusts it less
 */
public record CameraConfig(String name, Transform3d robotToCamera, double stdDevFactor) {
    public CameraConfig(String name, Transform3d robotToCamera) {
        this(name, robotToCamera, 1.0);
    }
}
