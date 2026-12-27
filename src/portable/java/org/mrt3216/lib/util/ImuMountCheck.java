// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

/**
 * Checks a gyro's mounting against the wheels' own motion. A Pigeon that is turned or flipped, or a
 * SystemCore IMU mount setting that does not match how it sits, makes field-relative driving and
 * odometry wrong in ways that look like tuning problems. This class is pure: feed it logged gyro
 * and wheel values once per loop through {@link #update} and read the three verdicts.
 *
 * <p>Three checks, each {@link Verdict#UNKNOWN} until there is evidence:
 *
 * <ul>
 *   <li><b>Yaw sense</b>: the gyro's yaw rate must have the same sign as the wheels' rotation rate.
 *       Reversed yaw is a hard error.
 *   <li><b>Level at rest</b>: after the robot has driven and then sits still, pitch and roll must be
 *       near zero. A tipped or upside-down mount fails.
 *   <li><b>Acceleration direction</b>: under hard wheel acceleration, the gyro's X/Y acceleration
 *       must point the same way (within {@value #ACCEL_MAX_ANGLE_DEG} degrees) as the wheels'. A
 *       mount turned 90 degrees fails.
 * </ul>
 *
 * <p>Evidence counts only when the gyro and the wheels move together. Wheels spinning on a cart
 * give no yaw or acceleration evidence, because the gyro does not move. A check reads {@link
 * Verdict#WRONG} only after clear contrary evidence, and {@link Verdict#OK} only after clear
 * agreement. Gyro acceleration is expected in the robot frame (X forward, Y left), in m/s^2; the
 * gravity share is small on a few degrees of tilt, and a steady gravity share from a larger tilt is
 * removed by a slow baseline before it counts as motion.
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

    /** Wheel acceleration (m/s^2) that counts as hard enough to compare directions. */
    public static final double HARD_ACCEL = 2.0;

    /** The gyro must see at least this share of the wheels' acceleration to count as moving. */
    public static final double MIN_GYRO_ACCEL = 0.5;

    /** Largest angle between gyro and wheel acceleration that still reads as a correct mount. */
    public static final double ACCEL_MAX_ANGLE_DEG = 45.0;

    /** Pitch or roll beyond this at rest reads as a tipped mount. */
    public static final double TILT_WRONG_DEG = 10.0;

    /** Pitch and roll within this at rest read as level. */
    public static final double TILT_OK_DEG = 5.0;

    /** Seconds of one-sided evidence before a verdict is given. */
    public static final double EVIDENCE_SECS = 0.5;

    /** The robot counts as having driven once the wheels pass this speed (m/s) and the gyro moves. */
    public static final double DRIVEN_SPEED = 0.5;

    /** At rest means wheels and gyro both below these. */
    private static final double REST_SPEED = 0.05;

    private static final double REST_YAW_RATE = 0.05;
    private static final double REST_SECS = 1.0;
    private static final double BASELINE_SECS = 1.0;
    private static final double ACCEL_FILTER = 0.2;
    private static final double ONE_SIDED_RATIO = 3.0;

    private double baseAx;
    private double baseAy;
    private boolean haveBase;
    private double lastVx;
    private double lastVy;
    private boolean haveLast;
    private double wheelAx;
    private double wheelAy;
    private double gyroAx;
    private double gyroAy;

    private double yawAgreeSecs;
    private double yawContraSecs;
    private double accelAgreeSecs;
    private double accelContraSecs;
    private double restSecs;
    private boolean hasDriven;
    private Verdict levelVerdict = Verdict.UNKNOWN;

    /**
     * Feeds one loop of logged inputs.
     *
     * @param dtSec seconds since the last call
     * @param wheelVx wheel-measured robot-relative forward speed, m/s
     * @param wheelVy wheel-measured robot-relative left speed, m/s
     * @param wheelOmega wheel-measured rotation rate, rad/s, counterclockwise positive
     * @param gyroOmega gyro yaw rate, rad/s, counterclockwise positive
     * @param pitchRad gyro pitch, radians
     * @param rollRad gyro roll, radians
     * @param gyroAx gyro forward acceleration, m/s^2
     * @param gyroAy gyro left acceleration, m/s^2
     */
    public void update(
            double dtSec,
            double wheelVx,
            double wheelVy,
            double wheelOmega,
            double gyroOmega,
            double pitchRad,
            double rollRad,
            double gyroAx,
            double gyroAy) {
        if (!(dtSec > 0.0)) {
            return;
        }
        double speed = Math.hypot(wheelVx, wheelVy);
        // Slow baseline of the raw acceleration: a tilt leaves a steady gravity share in it, which
        // is not motion. Motion is the part that moves away from the baseline.
        if (!haveBase) {
            baseAx = gyroAx;
            baseAy = gyroAy;
            haveBase = true;
        } else {
            double k = Math.min(1.0, dtSec / BASELINE_SECS);
            baseAx += k * (gyroAx - baseAx);
            baseAy += k * (gyroAy - baseAy);
        }
        // Wheel speed alone is not driving: a robot on a cart spins its wheels without moving. The
        // gyro must also feel motion (turning, or acceleration above the noise).
        if (speed > DRIVEN_SPEED
                && (Math.abs(gyroOmega) > MIN_YAW_RATE
                        || Math.hypot(gyroAx - baseAx, gyroAy - baseAy) > MIN_GYRO_ACCEL)) {
            hasDriven = true;
        }

        // Yaw sense: both must be clearly turning, and in the same or opposite direction.
        if (Math.abs(wheelOmega) > MIN_YAW_RATE && Math.abs(gyroOmega) > MIN_YAW_RATE) {
            if (wheelOmega * gyroOmega > 0.0) {
                yawAgreeSecs += dtSec;
            } else {
                yawContraSecs += dtSec;
            }
        }

        // Acceleration: wheel acceleration from the change in wheel velocity, both filtered.
        if (haveLast) {
            double ax = (wheelVx - lastVx) / dtSec;
            double ay = (wheelVy - lastVy) / dtSec;
            wheelAx += ACCEL_FILTER * (ax - wheelAx);
            wheelAy += ACCEL_FILTER * (ay - wheelAy);
            this.gyroAx += ACCEL_FILTER * (gyroAx - this.gyroAx);
            this.gyroAy += ACCEL_FILTER * (gyroAy - this.gyroAy);
            double wheelMag = Math.hypot(wheelAx, wheelAy);
            double gyroMag = Math.hypot(this.gyroAx, this.gyroAy);
            if (wheelMag > HARD_ACCEL && gyroMag > MIN_GYRO_ACCEL) {
                double cos = (wheelAx * this.gyroAx + wheelAy * this.gyroAy) / (wheelMag * gyroMag);
                if (cos >= Math.cos(Math.toRadians(ACCEL_MAX_ANGLE_DEG))) {
                    accelAgreeSecs += dtSec;
                } else {
                    accelContraSecs += dtSec;
                }
            }
        }
        lastVx = wheelVx;
        lastVy = wheelVy;
        haveLast = true;

        // Level at rest, after the robot has driven (so a robot still on its cart is not judged).
        boolean atRest = speed < REST_SPEED && Math.abs(gyroOmega) < REST_YAW_RATE;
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

    /** Whether the gyro's yaw turns the same way as the wheels. WRONG means reversed yaw. */
    public Verdict yawSense() {
        return verdict(yawAgreeSecs, yawContraSecs);
    }

    /** Whether the gyro reads level once the robot has driven and stopped. */
    public Verdict levelAtRest() {
        return levelVerdict;
    }

    /** Whether the gyro's acceleration points where the wheels accelerate. */
    public Verdict accelDirection() {
        return verdict(accelAgreeSecs, accelContraSecs);
    }

    /**
     * Call when a loop's inputs were unusable (for example the gyro's diagnostic readings failed),
     * so the next loop does not difference wheel velocities across the gap. Evidence is kept.
     */
    public void skipLoop() {
        haveLast = false;
        restSecs = 0.0;
    }

    /** Forgets all evidence, for example after the gyro or its mount setting is changed. */
    public void reset() {
        haveLast = false;
        haveBase = false;
        wheelAx = wheelAy = gyroAx = gyroAy = 0.0;
        yawAgreeSecs = yawContraSecs = accelAgreeSecs = accelContraSecs = 0.0;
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
