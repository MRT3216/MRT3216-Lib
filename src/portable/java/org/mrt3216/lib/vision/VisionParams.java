// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

/**
 * Trust values and rejection limits for {@link VisionProcessor}. {@link Vision} publishes each one
 * as a tunable number so they can be changed during practice, then frozen here per robot.
 *
 * <p>Position std dev is {@code k * d^2 / n}: {@code d} is the mean distance to the tags used and
 * {@code n} the number of tags, never below {@code minStdDevMeters}. Heading std dev is always
 * infinite: the gyro owns heading.
 *
 * @param kMultiTag k for coprocessor multi-tag solves
 * @param kSingleTag k for single-tag solves
 * @param kPrecise k for single-tag solves in precision mode, on cameras that allow it
 * @param kMegatag2 k for Limelight MegaTag 2
 * @param maxHeadingErrorRad single-tag: reject if the chosen solve's yaw is further than this from
 *     the gyro heading at that time
 * @param fieldMarginMeters reject poses further than this outside the field
 * @param maxZMeters reject poses further than this above or below the floor
 * @param maxRollPitchRad reject poses tilted more than this
 * @param maxAgeSecs reject frames older than this
 * @param maxYawRateRadPerSec reject everything while turning faster than this (motion blur)
 * @param maxAmbiguityWithoutHeading single-tag when no heading history exists yet (just after
 *     boot): reject if ambiguity is above this
 * @param minStdDevMeters floor on every position std dev, so a close tag (or a solve with no
 *     distance) never claims near-perfect accuracy and the pose does not chase camera noise
 * @param maxMultiTagDistanceMeters multi-tag: reject if the mean distance to the tags used is
 *     above this; 0 or less means no limit (the default, until real camera logs say what to pick)
 * @param maxMultiTagReprojectionError multi-tag: reject if the coprocessor's reprojection error
 *     (pixels) is above this; 0 or less means no limit (the default)
 */
public record VisionParams(
        double kMultiTag,
        double kSingleTag,
        double kPrecise,
        double kMegatag2,
        double maxHeadingErrorRad,
        double fieldMarginMeters,
        double maxZMeters,
        double maxRollPitchRad,
        double maxAgeSecs,
        double maxYawRateRadPerSec,
        double maxAmbiguityWithoutHeading,
        double minStdDevMeters,
        double maxMultiTagDistanceMeters,
        double maxMultiTagReprojectionError) {

    /** The values before the multi-tag limits existed; both limits are off. */
    public VisionParams(
            double kMultiTag,
            double kSingleTag,
            double kPrecise,
            double kMegatag2,
            double maxHeadingErrorRad,
            double fieldMarginMeters,
            double maxZMeters,
            double maxRollPitchRad,
            double maxAgeSecs,
            double maxYawRateRadPerSec,
            double maxAmbiguityWithoutHeading,
            double minStdDevMeters) {
        this(
                kMultiTag,
                kSingleTag,
                kPrecise,
                kMegatag2,
                maxHeadingErrorRad,
                fieldMarginMeters,
                maxZMeters,
                maxRollPitchRad,
                maxAgeSecs,
                maxYawRateRadPerSec,
                maxAmbiguityWithoutHeading,
                minStdDevMeters,
                0.0,
                0.0);
    }

    /**
     * Starting values: k from the 2026 Rebuilt baseline (0.02 at 1 m, one tag), limits from the
     * 2027 vision review. Measure k per camera with the tuning procedure before trusting them. The
     * 3 cm floor is about the repeatability of a well-calibrated camera at 1 m.
     */
    public static VisionParams defaults() {
        return new VisionParams(
                0.02,
                0.04,
                0.01,
                0.02,
                Math.toRadians(10.0),
                0.5,
                0.25,
                Math.toRadians(10.0),
                0.3,
                3.0,
                0.2,
                0.03,
                0.0,
                0.0);
    }
}
