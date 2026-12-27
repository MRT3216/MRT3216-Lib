// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

/**
 * Checks a gyro's yaw sense against the wheels' own motion: the gyro's yaw rate must have the same
 * sign as the wheels' rotation rate. Reversed yaw makes field-relative driving and odometry wrong.
 * This class is pure: feed it logged gyro and wheel values once per loop through {@link #update} and
 * read the verdict.
 *
 * <p>Evidence counts only when the gyro and the wheels move together. Wheels spinning on a cart
 * give no evidence, because the gyro does not move. The check is {@link Verdict#UNKNOWN} until there
 * is evidence, reads {@link Verdict#WRONG} only after clear contrary evidence, and {@link
 * Verdict#OK} only after clear agreement.
 *
 * <p>Tilt is not checked. A gyro that is mounted on its side, or that tilts after the check before
 * driving, can read {@link Verdict#OK} on flat ground and still give a wrong heading on a ramp. The
 * tilt alert was removed on purpose, by the owner's decision (issue 264). People check instead that
 * pitch and roll read about 0 on level ground: after mounting, before each match day and after a
 * hard hit (README, "Gyro mount").
 */
public final class ImuMountCheck {
    /** Outcome of one check. */
    public enum Verdict {
        UNKNOWN,
        OK,
        WRONG
    }

    /** Yaw rates below this (rad/s) give no yaw evidence, on either the gyro or the wheels. */
    public static final double MIN_YAW_RATE = 0.8;

    /** Seconds of one-sided evidence before a verdict is given. */
    public static final double EVIDENCE_SECS = 0.5;

    private static final double ONE_SIDED_RATIO = 3.0;

    private double yawAgreeSecs;
    private double yawContraSecs;

    /**
     * Feeds one loop of logged inputs.
     *
     * @param dtSec seconds since the last call
     * @param wheelOmega wheel-measured rotation rate, rad/s, counterclockwise positive
     * @param gyroOmega gyro yaw rate, rad/s, counterclockwise positive
     */
    public void update(double dtSec, double wheelOmega, double gyroOmega) {
        if (!(dtSec > 0.0)) {
            return;
        }
        // Yaw sense: both must be clearly turning, and in the same or opposite direction.
        if (Math.abs(wheelOmega) > MIN_YAW_RATE && Math.abs(gyroOmega) > MIN_YAW_RATE) {
            if (wheelOmega * gyroOmega > 0.0) {
                yawAgreeSecs += dtSec;
            } else {
                yawContraSecs += dtSec;
            }
        }
    }

    /** Whether the gyro's yaw turns the same way as the wheels. WRONG means reversed yaw. */
    public Verdict yawSense() {
        return verdict(yawAgreeSecs, yawContraSecs);
    }

    /** Forgets all evidence, for example after the gyro or its mount setting is changed. */
    public void reset() {
        yawAgreeSecs = yawContraSecs = 0.0;
    }

    private static Verdict verdict(double agreeSecs, double contraSecs) {
        if (contraSecs >= EVIDENCE_SECS && contraSecs > ONE_SIDED_RATIO * agreeSecs) {
            return Verdict.WRONG;
        }
        if (agreeSecs >= EVIDENCE_SECS && agreeSecs > ONE_SIDED_RATIO * contraSecs) {
            return Verdict.OK;
        }
        return Verdict.UNKNOWN;
    }
}
