// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

/**
 * Checks a gyro's mounting against the wheels' own motion. A gyro that is reversed or tilted makes
 * field-relative driving and odometry wrong. This class is pure: feed it logged gyro and wheel
 * values once per loop and read the two verdicts, each {@link Verdict#UNKNOWN} until there is
 * evidence:
 *
 * <ul>
 *   <li><b>Yaw sense</b> ({@link #update}): the gyro's yaw rate must have the same sign as the
 *       wheels' rotation rate. {@link Verdict#WRONG} only after clear contrary evidence, {@link
 *       Verdict#OK} only after clear agreement.
 *   <li><b>Level at rest</b> ({@link #updateLevel}): each time the robot stands still for {@value
 *       #REST_SECS} s after it has driven, pitch and roll must be near zero. That also finds a gyro
 *       that a hit has tilted since the last stop.
 * </ul>
 *
 * <p>Evidence counts only when the gyro and the wheels move together. Wheels spinning on a cart
 * give none, because the gyro does not move.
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

    /** Pitch or roll beyond this at rest reads as a tipped mount. */
    public static final double TILT_WRONG_DEG = 10.0;

    /** Pitch and roll within this at rest read as level. */
    public static final double TILT_OK_DEG = 5.0;

    /** The robot counts as having driven once the wheels pass this speed (m/s) while it turns. */
    public static final double DRIVEN_SPEED = 0.5;

    /** At rest means wheels (m/s) and gyro (rad/s) both below these. */
    private static final double REST_SPEED = 0.05;

    private static final double REST_YAW_RATE = 0.05;
    private static final double REST_SECS = 1.0;
    private static final double ONE_SIDED_RATIO = 3.0;

    private double yawAgreeSecs;
    private double yawContraSecs;
    private double restSecs;
    private boolean hasDriven;
    private Verdict levelVerdict = Verdict.UNKNOWN;

    /**
     * Feeds one loop of logged inputs to the yaw check.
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

    /**
     * Feeds one loop of logged inputs to the level check.
     *
     * @param dtSec seconds since the last loop
     * @param wheelSpeed wheel-measured speed over the floor, m/s
     * @param gyroOmega gyro yaw rate, rad/s
     * @param pitchRad gyro pitch, radians
     * @param rollRad gyro roll, radians
     */
    public void updateLevel(
            double dtSec, double wheelSpeed, double gyroOmega, double pitchRad, double rollRad) {
        if (!(dtSec > 0.0)) {
            return;
        }
        // Wheel speed alone is not driving: a robot on a cart spins its wheels without moving.
        if (wheelSpeed > DRIVEN_SPEED && Math.abs(gyroOmega) > MIN_YAW_RATE) {
            hasDriven = true;
        }
        boolean atRest = wheelSpeed < REST_SPEED && Math.abs(gyroOmega) < REST_YAW_RATE;
        restSecs = atRest ? restSecs + dtSec : 0.0;
        if (hasDriven && restSecs >= REST_SECS) {
            double tilt = Math.max(Math.abs(wrap(pitchRad)), Math.abs(wrap(rollRad)));
            if (tilt > Math.toRadians(TILT_WRONG_DEG)) {
                levelVerdict = Verdict.WRONG;
            } else if (tilt < Math.toRadians(TILT_OK_DEG)) {
                levelVerdict = Verdict.OK;
            }
        }
    }

    /** Call when a loop's inputs were unusable for {@link #updateLevel}: a rest starts over. */
    public void skipLevel() {
        restSecs = 0.0;
    }

    /** Whether the gyro read level the last time the robot stood still after it had driven. */
    public Verdict levelAtRest() {
        return levelVerdict;
    }

    /** Whether the gyro's yaw turns the same way as the wheels. WRONG means reversed yaw. */
    public Verdict yawSense() {
        return verdict(yawAgreeSecs, yawContraSecs);
    }

    /** Forgets all evidence, for example after the gyro or its mount setting is changed. */
    public void reset() {
        yawAgreeSecs = yawContraSecs = 0.0;
        restSecs = 0.0;
        hasDriven = false;
        levelVerdict = Verdict.UNKNOWN;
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

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
}
