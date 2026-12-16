// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

/**
 * Detects a robot being hit from the gyro's acceleration, log-only.
 *
 * <p>Gravity is removed as a direction (the gyro's gravity vector, from its attitude), so a tilted
 * robot reads no hit and a side hit counts like a front hit. A hit is then a large jerk (change in
 * linear acceleration per second) together with a minimum impact acceleration: smooth hard driving
 * peaks near 4 g/s, a 0.9 g hit inside one loop is about 45 g/s.
 *
 * <p>Pure: the caller passes the timestamps and readings (from logged inputs), so a log replays
 * exactly. Nothing here changes control; acting on a hit (trusting odometry less) is a separate,
 * high-risk change. The idea is from the YAMS collision and jerk guide; this is our own code.
 */
public final class CollisionDetector {
    /** Tuning. Accelerations are in g. */
    public record Config(
            double jerkThresholdGPerSec,
            double minImpactG,
            double cooldownSecs,
            double latchSecs,
            double maxGapSecs) {
        public static final Config DEFAULT = new Config(20.0, 0.5, 0.25, 1.0, 0.25);
    }

    private final Config config;
    private boolean havePrevious = false;
    private double previousTime;
    private double previousX;
    private double previousY;
    private double previousZ;

    private int hitCount = 0;
    private double lastHitTime = Double.NEGATIVE_INFINITY;
    private double lastImpactX;
    private double lastImpactY;
    private double lastImpactZ;
    private double lastJerkGPerSec;

    public CollisionDetector() {
        this(Config.DEFAULT);
    }

    public CollisionDetector(Config config) {
        this.config = config;
    }

    /**
     * Gravity direction in the robot frame, in g, from roll and pitch (nose up positive, right side
     * down positive roll). A flat robot reads (0, 0, 1) when the gyro reports acceleration as the
     * reaction to gravity (Z up positive).
     */
    public static double[] gravityFromAttitude(double rollRad, double pitchRad) {
        return new double[] {
            -Math.sin(pitchRad),
            Math.sin(rollRad) * Math.cos(pitchRad),
            Math.cos(rollRad) * Math.cos(pitchRad)
        };
    }

    /**
     * Feeds one reading.
     *
     * @param timestampSecs time of the reading
     * @param accelX measured acceleration, robot frame, g, gravity included
     * @param accelY same, Y
     * @param accelZ same, Z
     * @param gravityX gravity vector in the robot frame, g, as the gyro reports it
     * @param gravityY same, Y
     * @param gravityZ same, Z
     * @return true when this reading is a new hit
     */
    public boolean update(
            double timestampSecs,
            double accelX,
            double accelY,
            double accelZ,
            double gravityX,
            double gravityY,
            double gravityZ) {
        if (!allFinite(timestampSecs, accelX, accelY, accelZ, gravityX, gravityY, gravityZ)) {
            reportInvalid(); // a bad reading breaks the jerk chain
            return false;
        }
        double x = accelX - gravityX;
        double y = accelY - gravityY;
        double z = accelZ - gravityZ;

        boolean hit = false;
        double dt = timestampSecs - previousTime;
        if (havePrevious && dt > 0.0 && dt <= config.maxGapSecs()) {
            double dx = x - previousX;
            double dy = y - previousY;
            double dz = z - previousZ;
            double impact = Math.sqrt(dx * dx + dy * dy + dz * dz);
            lastJerkGPerSec = impact / dt;
            if (lastJerkGPerSec >= config.jerkThresholdGPerSec()
                    && impact >= config.minImpactG()
                    && timestampSecs - lastHitTime >= config.cooldownSecs()) {
                hit = true;
                hitCount++;
                lastHitTime = timestampSecs;
                lastImpactX = dx;
                lastImpactY = dy;
                lastImpactZ = dz;
            }
        } else {
            lastJerkGPerSec = 0.0;
        }
        havePrevious = true;
        previousTime = timestampSecs;
        previousX = x;
        previousY = y;
        previousZ = z;
        return hit;
    }

    /**
     * Tells the detector this loop's reading is not valid (the gyro is disconnected or its status
     * failed). The jerk chain breaks, so the next good reading is not differenced against one from
     * before the outage, and the reported jerk drops to 0 instead of going stale.
     */
    public void reportInvalid() {
        havePrevious = false;
        lastJerkGPerSec = 0.0;
    }

    /** True from a hit until {@code latchSecs} later. */
    public boolean bumpedRecently(double nowSecs) {
        return nowSecs - lastHitTime <= config.latchSecs();
    }

    public int hitCount() {
        return hitCount;
    }

    /** The acceleration change of the last hit, g, robot frame (X forward, Y left). */
    public double[] lastImpactVectorG() {
        return new double[] {lastImpactX, lastImpactY, lastImpactZ};
    }

    /** Jerk of the latest reading, g per second; 0 after a gap or a bad reading. */
    public double lastJerkGPerSec() {
        return lastJerkGPerSec;
    }

    private static boolean allFinite(double... values) {
        for (double v : values) {
            if (!Double.isFinite(v)) {
                return false;
            }
        }
        return true;
    }
}
