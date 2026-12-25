// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import java.util.Optional;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Keeps a module with bad readings out of the pose estimate. A motor that drops off the bus freezes
 * (its wheel looks stopped), and one that reboots, or a CANivore that loses its link, jumps to zero
 * and back. Fed straight to the pose estimator, either one moves the robot on the map.
 *
 * <p>For each odometry sample a module counts only when:
 *
 * <ul>
 *   <li>its motors were answering this sample and the one before it,
 *   <li>its position is a real number, and
 *   <li>its wheel moved no farther than it could have since the last sample, or, when all readings had
 *       stood still for a moment, no farther than that from where its speed would have taken it.
 * </ul>
 *
 * <p>The second half of the last rule is for a bus that pauses: every wheel looks stopped, and the
 * first frame afterwards brings the distance of the whole pause in one step. The step is compared with
 * the speed the wheel had just before, not with the most it could travel in that time. So a wheel that
 * has been at rest for longer than {@link #MAX_PAUSE_SECS} may not jump any farther than in a normal
 * sample, and one that moves only onward. Nor may the step be farther than the fastest wheel gets in the
 * pause. One wheel whose reading stands still while others change is not a pause of the bus, so its next
 * step gets no such room.
 *
 * <p>A pause does not begin and end in the same sample for every message. While a module is only late,
 * the others stand in for it if two of them are good. If not, nobody knows how the robot moves right
 * now, so the guard waits: every reading stays where it is, no module gets a new baseline, and the next
 * sample with two good ones brings the whole distance.
 *
 * <p>Known limit: right after a stop the repeated readings of a wheel at rest look like those of a
 * pause. If all four wheels stop from speed at once and one encoder jumps onward within {@link
 * #MAX_PAUSE_SECS}, about as far as the wheel would have rolled, the jump counts (at most 0.32 m at 4
 * m/s, for one module of four). An encoder that jumps in just that moment has not been seen.
 *
 * <p>Known limit: a wheel's speed is known about 20 ms after its first good sample. When the bus pauses
 * before that, the step is called a jump. For one module that just came back nothing is lost, because
 * the others stand in for it. If all of them just came back, the distance of that pause is lost (less
 * than 0.2 m at 4 m/s), on top of the longer outage they came back from.
 *
 * <p>The baseline is always the newest reading, counted or not. A rejected jump is therefore dropped
 * once, and a module that comes back is used again from its second good sample.
 *
 * <p>The pose estimator needs four modules, so a module left out gets the motion the others say it
 * had. Two good modules are enough to know how the robot moved. With fewer, the position holds
 * (heading still follows the gyro, and vision still corrects).
 *
 * <p>Pure: fed logged inputs, no clock or hardware, so it is unit tested and replays exactly.
 */
final class OdometryGuard {
    /** Why a module did not count in a sample. */
    enum Reject {
        /** It counted. */
        NONE,
        /** A drive or turn motor was not answering. */
        NOT_ANSWERING,
        /** It was only late, or it was good but waits for others that are. Not a bad reading. */
        LATE,
        /** Its first reading, or the first after readings that did not count: a baseline only. */
        NEW_BASELINE,
        /** The position or angle is NaN or infinite. */
        NOT_FINITE,
        /** The wheel moved farther than it can. */
        JUMP
    }

    /** Fewest modules that show how the robot moved. */
    static final int MIN_MODULES = 2;

    /** Room above the robot's top speed: a full battery, and wheels that spin. */
    private static final double SPEED_MARGIN = 1.25;

    /** Travel always allowed on top, meters, for timestamp jitter. */
    private static final double SLACK_METERS = 0.02;

    /** Samples can be stamped closer together than they were taken: allow at least this long. */
    private static final double MIN_DT_SECS = 0.02;

    /**
     * A reading that stood still for longer than this belongs to a wheel that has stopped, not to a bus
     * that paused. Above {@link PhoenixOdometryThread#MAX_POSITION_AGE_SECS}, with room for the time
     * between two samples: a longer pause is marked as not answering anyway.
     */
    static final double MAX_PAUSE_SECS = 0.06;

    /**
     * The last message of one device before a pause, or its first one after it, can be a sample away
     * from those of the others. So its own pause may be this much longer than that of all together.
     */
    private static final double MAX_SPREAD_SECS = 0.012;

    /** A wheel's speed is measured over at least this long, so timestamp jitter does not matter. */
    private static final double SPEED_WINDOW_SECS = 0.02;

    private final Translation2d[] modules;
    private final double maxSpeedMetersPerSec;

    private final SwerveModulePosition[] lastRaw;
    private final boolean[] hasBaseline;
    /** When each module's distance last changed. */
    private final double[] lastMoveTime;
    /** Since then, the longest time in which no module's reading changed. */
    private final double[] longestStill;
    /** When the distance or angle of any module that counts last changed. */
    private double lastChangeTime = Double.NaN;
    /** Each wheel's speed before its last pause, and where the measurement now running began. */
    private final double[] speed;
    private final double[] speedStartTime;
    private final double[] speedStartDistance;
    private final SwerveModulePosition[] fused;
    private final Reject[] rejects;
    private final long[] rejectCounts;
    private double lastTimestamp = Double.NaN;
    private double headingChangeRad = 0.0;
    private int usedCount = 0;
    private boolean waiting = false;

    /**
     * @param modules module positions relative to the robot center
     * @param maxSpeedMetersPerSec the fastest a wheel drives the robot
     */
    OdometryGuard(Translation2d[] modules, double maxSpeedMetersPerSec) {
        this.modules = modules.clone();
        this.maxSpeedMetersPerSec = maxSpeedMetersPerSec;
        int n = modules.length;
        lastRaw = new SwerveModulePosition[n];
        hasBaseline = new boolean[n];
        lastMoveTime = new double[n];
        longestStill = new double[n];
        speed = new double[n];
        speedStartTime = new double[n];
        speedStartDistance = new double[n];
        fused = new SwerveModulePosition[n];
        rejects = new Reject[n];
        rejectCounts = new long[n];
        for (int i = 0; i < n; i++) {
            lastRaw[i] = new SwerveModulePosition();
            fused[i] = new SwerveModulePosition();
            rejects[i] = Reject.NONE;
        }
    }

    /**
     * Takes one odometry sample.
     *
     * @param timestamp when it was taken, seconds
     * @param answering for each module, whether both motors were answering
     * @param late for each module that was not, whether it was only late
     * @param raw for each module, the wheel distance and angle it reported
     */
    void update(
            double timestamp, boolean[] answering, boolean[] late, SwerveModulePosition[] raw) {
        double dt = timestamp - lastTimestamp;
        if (!(dt > MIN_DT_SECS)) { // also NaN: the first sample
            dt = MIN_DT_SECS;
        }
        lastTimestamp = timestamp;
        double maxTravel = maxSpeedMetersPerSec * SPEED_MARGIN * dt + SLACK_METERS;

        int n = modules.length;
        measureStillness(timestamp, answering, raw);
        Translation2d[] moved = new Translation2d[n];
        usedCount = 0;
        boolean someLate = false;
        for (int i = 0; i < n; i++) {
            double travel = raw[i].distance - lastRaw[i].distance;
            Reject reject;
            if (!answering[i]) {
                reject = late[i] ? Reject.LATE : Reject.NOT_ANSWERING;
                someLate |= late[i] && hasBaseline[i]; // else it has nothing to bring
            } else if (!isFinite(raw[i])) {
                reject = Reject.NOT_FINITE;
            } else if (!hasBaseline[i]) {
                reject = Reject.NEW_BASELINE;
            } else if (Math.abs(travel) > maxTravel
                    && !fitsPause(i, timestamp, travel, maxTravel)) {
                reject = Reject.JUMP;
            } else {
                reject = Reject.NONE;
                moved[i] = new Translation2d(travel, raw[i].angle);
                usedCount++;
            }
            rejects[i] = reject;
        }

        waiting = usedCount < MIN_MODULES && someLate;
        for (int i = 0; i < n; i++) {
            if (waiting && (rejects[i] == Reject.NONE || rejects[i] == Reject.LATE)) {
                rejects[i] = Reject.LATE;
                // The same as a pause: the time since its last reading that counted
                longestStill[i] = timestamp - lastMoveTime[i];
                continue; // the baseline stays: the next good reading brings all of the distance
            }
            Reject reject = rejects[i];
            if (reject != Reject.NONE && reject != Reject.NEW_BASELINE && reject != Reject.LATE) {
                rejectCounts[i]++;
            }
            // A baseline from the middle of a wait would miss what the others are about to bring
            hasBaseline[i] =
                    !waiting
                            && (reject == Reject.NONE
                                    || reject == Reject.NEW_BASELINE
                                    || reject == Reject.JUMP);
            if (hasBaseline[i]) {
                double travel = raw[i].distance - lastRaw[i].distance;
                lastRaw[i] = new SwerveModulePosition(raw[i].distance, raw[i].angle);
                measureSpeed(i, timestamp, reject == Reject.NONE, travel != 0.0);
            }
        }

        headingChangeRad = 0.0;
        if (usedCount < MIN_MODULES) {
            return; // hold: the fused positions stay where they are
        }
        headingChangeRad = fillFromTheOthers(modules, moved);
        for (int i = 0; i < n; i++) {
            if (rejects[i] == Reject.NONE) {
                fused[i] =
                        new SwerveModulePosition(
                                fused[i].distance + rawTravel(moved[i], raw[i].angle), raw[i].angle);
            } else {
                double distance = moved[i].getNorm();
                Rotation2d angle =
                        distance > 1e-9
                                ? new Rotation2d(Math.atan2(moved[i].getY(), moved[i].getX()))
                                : fused[i].angle;
                fused[i] = new SwerveModulePosition(fused[i].distance + distance, angle);
            }
        }
    }

    private static boolean isFinite(SwerveModulePosition reading) {
        return Double.isFinite(reading.distance) && Double.isFinite(reading.angle.getRadians());
    }

    /** Notes for each module how long all readings stood still together. A dead one's don't count. */
    private void measureStillness(double timestamp, boolean[] answering, SwerveModulePosition[] raw) {
        boolean changed = false;
        for (int i = 0; i < modules.length; i++) {
            changed |=
                    answering[i]
                            && isFinite(raw[i])
                            && (raw[i].distance != lastRaw[i].distance
                                    || raw[i].angle.getRadians() != lastRaw[i].angle.getRadians());
        }
        if (changed) {
            for (int i = 0; i < modules.length; i++) {
                longestStill[i] = Math.max(longestStill[i], timestamp - lastChangeTime);
            }
            lastChangeTime = timestamp;
        }
    }

    /**
     * Whether a step brings the distance of a pause of the whole bus: about as far as the wheel's last
     * speed would have taken it since its reading stood still, and no farther than the fastest wheel
     * gets in that time. Without a pause that is never more than {@code maxTravel}.
     */
    private boolean fitsPause(int module, double timestamp, double travel, double maxTravel) {
        double pause = timestamp - lastMoveTime[module];
        return pause <= MAX_PAUSE_SECS
                && pause - longestStill[module] <= MAX_SPREAD_SECS
                && Math.abs(travel - speed[module] * pause) <= maxTravel
                && Math.abs(travel) <= maxSpeedMetersPerSec * SPEED_MARGIN * pause + SLACK_METERS;
    }

    /**
     * Keeps a wheel's speed for {@link #fitsPause}. A repeated reading leaves it alone. The first move
     * after a rest gives a speed near zero, since the rest is part of the time it is measured over.
     */
    private void measureSpeed(int module, double timestamp, boolean counted, boolean changed) {
        if (counted && !changed) {
            return;
        }
        double measured = timestamp - speedStartTime[module];
        double distance = lastRaw[module].distance;
        lastMoveTime[module] = timestamp;
        longestStill[module] = 0.0;
        if (!counted) {
            speed[module] = 0.0; // a new count: the step to it is not a speed
        } else if (measured >= SPEED_WINDOW_SECS) {
            // Single steps may be longer than a wheel can go, within the slack: that is not a speed.
            double fastest = maxSpeedMetersPerSec * SPEED_MARGIN;
            speed[module] =
                    Math.clamp((distance - speedStartDistance[module]) / measured, -fastest, fastest);
        } else {
            return; // not measured long enough yet
        }
        speedStartTime[module] = timestamp;
        speedStartDistance[module] = distance;
    }

    /** Signed wheel travel along the wheel's own direction. */
    private static double rawTravel(Translation2d moved, Rotation2d angle) {
        return moved.getX() * angle.getCos() + moved.getY() * angle.getSin();
    }

    /**
     * Least-squares robot motion from the modules that count: the turn about their center, then the
     * motion of that center. Writes the matching motion into the entries that are null.
     *
     * @return how far the robot turned, radians
     */
    private static double fillFromTheOthers(Translation2d[] modules, Translation2d[] moved) {
        int count = 0;
        for (Translation2d motion : moved) {
            count += motion != null ? 1 : 0;
        }
        Translation2d center = Translation2d.ZERO;
        Translation2d mean = Translation2d.ZERO;
        for (int i = 0; i < modules.length; i++) {
            if (moved[i] != null) {
                center = center.plus(modules[i].div(count));
                mean = mean.plus(moved[i].div(count));
            }
        }
        double cross = 0.0;
        double squares = 0.0;
        for (int i = 0; i < modules.length; i++) {
            if (moved[i] != null) {
                Translation2d arm = modules[i].minus(center);
                cross += arm.cross(moved[i].minus(mean));
                squares += arm.getSquaredNorm();
            }
        }
        double turned = squares > 1e-9 ? cross / squares : 0.0;
        for (int i = 0; i < modules.length; i++) {
            if (moved[i] == null) {
                Translation2d arm = modules[i].minus(center);
                moved[i] =
                        mean.plus(
                                new Translation2d(
                                        -turned * arm.getY(), turned * arm.getX()));
            }
        }
        return turned;
    }

    /**
     * The same for the speeds of one moment: a module that does not answer keeps its last speed for
     * good, so the others stand in for it.
     *
     * @param modules module positions relative to the robot center
     * @param measured what each module measures, or null for one that does not count
     * @return a speed for every module, or empty if too few count to know how the robot moves
     */
    static Optional<SwerveModuleVelocity[]> velocities(
            Translation2d[] modules, SwerveModuleVelocity[] measured) {
        Translation2d[] moving = new Translation2d[measured.length];
        int count = 0;
        for (int i = 0; i < measured.length; i++) {
            if (measured[i] != null) {
                moving[i] = new Translation2d(measured[i].velocity, measured[i].angle);
                count++;
            }
        }
        if (count < MIN_MODULES) {
            return Optional.empty();
        }
        fillFromTheOthers(modules, moving);
        SwerveModuleVelocity[] all = measured.clone();
        for (int i = 0; i < all.length; i++) {
            if (all[i] == null) {
                all[i] =
                        new SwerveModuleVelocity(
                                moving[i].getNorm(),
                                new Rotation2d(Math.atan2(moving[i].getY(), moving[i].getX())));
            }
        }
        return Optional.of(all);
    }

    /**
     * Module positions for the pose estimator. They start at zero and move only by travel that
     * counted, so they differ from the motors' own positions once anything has been left out.
     */
    SwerveModulePosition[] positions() {
        SwerveModulePosition[] copy = new SwerveModulePosition[fused.length];
        for (int i = 0; i < copy.length; i++) {
            copy[i] = new SwerveModulePosition(fused[i].distance, fused[i].angle);
        }
        return copy;
    }

    /** How far the modules that count say the robot turned in the last sample, radians. */
    double headingChangeRad() {
        return headingChangeRad;
    }

    /**
     * Whether too few modules counted in the last sample to know how the robot moved. Not while it only
     * waits for a late one: then nothing is lost yet.
     */
    boolean isHolding() {
        return usedCount < MIN_MODULES && !waiting;
    }

    /** Why a module did not count in the last sample. */
    Reject reject(int module) {
        return rejects[module];
    }

    /** Samples since start-up in which a module did not count because of a bad reading. */
    long rejectCount(int module) {
        return rejectCounts[module];
    }
}
