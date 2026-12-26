// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import java.util.Arrays;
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
 *   <li>its wheel moved no farther than it could have since the last sample.
 * </ul>
 *
 * <p>The baseline is always the newest reading, counted or not. A rejected jump is therefore dropped
 * once, and a module that comes back is used again from its second good sample.
 *
 * <p>The pose estimator needs four modules, so a module left out gets the motion the others say it
 * had. Two good modules are enough to know how the robot moved. With fewer, the position holds
 * (heading still follows the gyro, and vision still corrects).
 *
 * <p>When the whole bus pauses for a moment, all modules are late at once. A sample with fewer than two
 * good modules is skipped, for {@link #MAX_PAUSE_SECS} at most, if the late ones would make it two:
 * nothing moves and every baseline stays, so the next good sample brings the whole distance. How far a
 * wheel may have moved counts from the last sample that was not skipped. While two modules are good
 * nobody waits: a late one is left out like one that does not answer.
 *
 * <p>Known limit: a wheel's position that jumps during such a pause counts if the wheel could have gone
 * that far in it, at most 0.395 m at a top speed of 5 m/s. It is one module of four.
 *
 * <p>Known limit: a module that is late now and then is left out for two samples each time, as it always
 * was, and each time a little distance is lost. In simulation with 250 messages a second, 10% of them
 * lost cost 8 cm in 5 s of driving, and 30% cost 56 cm. {@link #isLosingDistance} says so.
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
        /** It was late, and the sample was skipped. Not a bad reading. */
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
     * Longest time without a counted sample. A message is late for {@link
     * PhoenixOdometryThread#MAX_POSITION_AGE_SECS} at most, and there is a sample before and after.
     */
    static final double MAX_PAUSE_SECS = 0.06;

    /**
     * Modules left out this often within {@link #LEFT_OUT_WINDOW_SECS} lose too much distance together.
     * In simulation with 250 messages a second, three short pauses of the bus in that time stay below
     * this, and drives with 15% of the messages lost all reach it.
     */
    static final int MANY_LEFT_OUT = 12;

    static final double LEFT_OUT_WINDOW_SECS = 1.0;

    private final Translation2d[] modules;
    private final double maxSpeedMetersPerSec;

    private final SwerveModulePosition[] lastRaw;
    private final boolean[] hasBaseline;
    private final SwerveModulePosition[] fused;
    private final Reject[] rejects;
    private final long[] rejectCounts;
    /** When the last sample that was not skipped was taken. */
    private double lastTimestamp = Double.NaN;
    /** When a module that counted until then was left out: the newest ones, round and round. */
    private final double[] leftOutTimes = new double[MANY_LEFT_OUT];
    /** Where the next one goes, so also where the oldest is. */
    private int oldestLeftOut = 0;
    private double headingChangeRad = 0.0;
    private int usedCount = 0;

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
        fused = new SwerveModulePosition[n];
        rejects = new Reject[n];
        rejectCounts = new long[n];
        for (int i = 0; i < n; i++) {
            lastRaw[i] = new SwerveModulePosition();
            fused[i] = new SwerveModulePosition();
            rejects[i] = Reject.NONE;
        }
        Arrays.fill(leftOutTimes, Double.NaN);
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
        if (timestamp - lastTimestamp <= MAX_PAUSE_SECS && isWorthWaiting(answering, late, raw)) {
            for (int i = 0; i < modules.length; i++) {
                rejects[i] = late[i] ? Reject.LATE : Reject.NONE;
            }
            headingChangeRad = 0.0;
            return;
        }
        double dt = timestamp - lastTimestamp;
        if (!(dt > MIN_DT_SECS)) { // also NaN: the first sample
            dt = MIN_DT_SECS;
        }
        lastTimestamp = timestamp;
        double maxTravel = maxSpeedMetersPerSec * SPEED_MARGIN * dt + SLACK_METERS;

        int n = modules.length;
        Translation2d[] moved = new Translation2d[n];
        usedCount = 0;
        for (int i = 0; i < n; i++) {
            double travel = raw[i].distance - lastRaw[i].distance;
            Reject reject;
            if (!answering[i]) {
                reject = Reject.NOT_ANSWERING;
                if (hasBaseline[i]) {
                    leftOutTimes[oldestLeftOut] = timestamp;
                    oldestLeftOut = (oldestLeftOut + 1) % MANY_LEFT_OUT;
                }
            } else if (!isFinite(raw[i])) {
                reject = Reject.NOT_FINITE;
            } else if (!hasBaseline[i]) {
                reject = Reject.NEW_BASELINE;
            } else if (Math.abs(travel) > maxTravel) {
                reject = Reject.JUMP;
            } else {
                reject = Reject.NONE;
                moved[i] = new Translation2d(travel, raw[i].angle);
                usedCount++;
            }
            rejects[i] = reject;
            if (reject != Reject.NONE && reject != Reject.NEW_BASELINE) {
                rejectCounts[i]++;
            }
            hasBaseline[i] = reject != Reject.NOT_ANSWERING && reject != Reject.NOT_FINITE;
            if (hasBaseline[i]) {
                lastRaw[i] = new SwerveModulePosition(raw[i].distance, raw[i].angle);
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

    /** Whether too few modules are good now to know how the robot moves, but the late ones may still say. */
    private boolean isWorthWaiting(boolean[] answering, boolean[] late, SwerveModulePosition[] raw) {
        int good = 0;
        int waiting = 0;
        for (int i = 0; i < modules.length; i++) {
            if (hasBaseline[i] && answering[i] && isFinite(raw[i])) {
                good++;
            } else if (hasBaseline[i] && late[i]) {
                waiting++;
            }
        }
        return good < MIN_MODULES && good + waiting >= MIN_MODULES;
    }

    private static boolean isFinite(SwerveModulePosition reading) {
        return Double.isFinite(reading.distance) && Double.isFinite(reading.angle.getRadians());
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
     * Whether too few modules counted to know how the robot moved, in the last sample that was not
     * skipped.
     */
    boolean isHolding() {
        return usedCount < MIN_MODULES;
    }

    /**
     * Whether modules keep dropping out and coming back, so often that the position is likely off though
     * it never holds. A module that stays silent drops out only once.
     */
    boolean isLosingDistance() {
        return lastTimestamp - leftOutTimes[oldestLeftOut] <= LEFT_OUT_WINDOW_SECS; // NaN: false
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
