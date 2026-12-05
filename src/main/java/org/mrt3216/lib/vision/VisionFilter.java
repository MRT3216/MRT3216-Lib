// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import org.mrt3216.lib.vision.VisionIO.PoseObservation;
import org.mrt3216.lib.vision.VisionIO.PoseObservationType;

/**
 * Decides which vision poses to trust and how much. Pure math with no hardware, so it is unit
 * tested and behaves the same in replay.
 *
 * @param maxAmbiguity reject single-tag poses with ambiguity above this (0 to 1)
 * @param maxZErrorMeters reject poses this far above or below the floor
 * @param linearStdDevBaseline meters, at 1 m from one tag
 * @param angularStdDevBaseline radians, at 1 m from one tag
 * @param linearStdDevMegatag2Factor multiplier for MegaTag 2 (gyro-assisted) linear std dev
 * @param angularStdDevMegatag2Factor multiplier for MegaTag 2 angular std dev (huge: ignore its yaw)
 */
public record VisionFilter(
        double maxAmbiguity,
        double maxZErrorMeters,
        double linearStdDevBaseline,
        double angularStdDevBaseline,
        double linearStdDevMegatag2Factor,
        double angularStdDevMegatag2Factor) {

    /** The 2026 Rebuilt values, a reasonable start before tuning. */
    public static VisionFilter defaults() {
        return new VisionFilter(0.3, 0.75, 0.02, 0.06, 0.5, Double.POSITIVE_INFINITY);
    }

    /**
     * True if the observation is plausible: at least one tag, low ambiguity for single tags, near
     * the floor, and on the field.
     */
    public boolean accept(PoseObservation observation, double fieldLength, double fieldWidth) {
        return observation.tagCount() > 0
                && !(observation.tagCount() == 1 && observation.ambiguity() > maxAmbiguity)
                && Math.abs(observation.pose().getZ()) <= maxZErrorMeters
                && observation.pose().getX() >= 0.0
                && observation.pose().getX() <= fieldLength
                && observation.pose().getY() >= 0.0
                && observation.pose().getY() <= fieldWidth;
    }

    /**
     * Standard deviations {x, y, theta} for an accepted observation. Trust falls off with the
     * square of tag distance and rises with the number of tags.
     *
     * @param cameraFactor the camera's {@link CameraConfig#stdDevFactor()}
     */
    public double[] stdDevs(PoseObservation observation, double cameraFactor) {
        double stdDevFactor =
                Math.pow(observation.averageTagDistance(), 2.0) / Math.max(1, observation.tagCount());
        double linearStdDev = linearStdDevBaseline * stdDevFactor * cameraFactor;
        double angularStdDev = angularStdDevBaseline * stdDevFactor * cameraFactor;
        if (observation.type() == PoseObservationType.MEGATAG_2) {
            linearStdDev *= linearStdDevMegatag2Factor;
            angularStdDev *= angularStdDevMegatag2Factor;
        }
        return new double[] {linearStdDev, linearStdDev, angularStdDev};
    }
}
