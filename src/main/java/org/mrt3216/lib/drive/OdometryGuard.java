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
 *   <li>its wheel moved no farther than it could have since the last sample, or, when no message
 *       had come for a moment, no farther than that from where its speed would have taken it.
 * </ul>
 *
 * <p>The second half of the last rule is for a bus that pauses: every wheel looks stopped, and the
 * first frame afterwards brings the distance of the whole pause in one step. The step is compared with
 * the speed the wheel had just before, not with the most it could travel in that time, and may not be
 * farther than the fastest wheel gets in the pause.
 *
 * <p>What tells a pause from a stop is the arrival time of the messages, not the readings: a motor at
 * rest goes on sending the same position. So a wheel that stops gets no room for a jump. Nor does one
 * whose messages stop while those of other motors still come: that is not a pause of the bus.
 *
 * <p>A pause does not begin and end in the same sample for every message. While a module is only late,
 * the others stand in for it if two of them are good. If not, nobody knows how the robot moves right
 * now, so the guard waits: every reading stays where it is, no module gets a new baseline, and the next
 * sample with two good ones brings the whole distance.
 *
 * <p>Known limit: an encoder that jumps while nothing is heard, onward and about as far as its wheel
 * would have rolled, counts. Nothing can tell it from a real pause. It is one module of four, and at
 * most 0.32 m at a top speed of 4 m/s, 0.395 m at 5 m/s: the time is fixed, so it grows with the speed.
 * While the guard waits, with fewer than two good modules, the same goes for the modules it waits with,
 * even if another motor is still heard.
 *
 * <p>Known limit: a wheel's speed is known about 20 ms after its first good sample. When the bus pauses
 * before that, the step is called a jump. For one module that just came back nothing is lost, because
 * the others stand in for it. If all of them just came back, the distance of that pause is lost (less
 * than 0.2 m at 4 m/s), on top of the longer outage they came back from.
 *
 * <p>Known limit: during one pause an encoder starts anew and, of the other three modules, two die. Only
 * one module then knows the distance of that pause, and one is not enough, so it is lost once (less than
 * 0.24 m at 4 m/s) and the guard says that it holds. On purpose, the encoder that started anew gets no
 * baseline while the guard waits: its steps cover less time than those of the others, so together they
 * would give a wrong motion. If even one of the late modules comes back, nothing is lost.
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
     * After a longer time without messages the speed from before says nothing any more. Above {@link
     * PhoenixOdometryThread#MAX_POSITION_AGE_SECS}, with room for the time between two samples: a longer
     * pause is marked as not answering anyway.
     */
    static final double MAX_PAUSE_SECS = 0.06;

    /**
     * The last message of one device before a pause, or its first one after it, can be a sample away
     * from those of the others. So its own pause may be this much longer than that of all together, or
     * one sample longer when the samples themselves are farther apart (a slow bus, a busy computer).
     */
    private static final double MAX_SPREAD_SECS = 0.012;

    /** A wheel's speed is measured over at least this long, so timestamp jitter does not matter. */
    private static final double SPEED_WINDOW_SECS = 0.02;

    private final Translation2d[] modules;
    private final double maxSpeedMetersPerSec;

    private final SwerveModulePosition[] lastRaw;
    private final boolean[] hasBaseline;
    /** When a drive message of each module last came that counted. */
    private final double[] lastMessageTime;
    /** Since then, the longest time in which no motor sent anything. */
    private final double[] longestSilence;
    /** When a message of any motor last came. */
    private double lastAnyMessageTime = Double.NaN;
    /** Each wheel's speed before its last pause, and where the measurement now running began. */
    private final double[] speed;
    private final double[] speedStartTime;
    private final double[] speedStartDistance;
    /** Speed between the last two messages: rough, but it shows a stop at once. {@link #speed} is 0 after a jump. */
    private final double[] lastStepSpeed;
    private final SwerveModulePosition[] fused;
    private final Reject[] rejects;
    private final long[] rejectCounts;
    private double lastTimestamp = Double.NaN;
    private double sampleGapSecs = Double.NaN; // since the sample before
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
        lastMessageTime = new double[n];
        longestSilence = new double[n];
        speed = new double[n];
        speedStartTime = new double[n];
        speedStartDistance = new double[n];
        lastStepSpeed = new double[n];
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
     * @param driveNew for each module, whether a message of its drive motor came since the last sample
     * @param turnNew the same for its turn motor
     * @param raw for each module, the wheel distance and angle it reported
     */
    void update(
            double timestamp,
            boolean[] answering,
            boolean[] late,
            boolean[] driveNew,
            boolean[] turnNew,
            SwerveModulePosition[] raw) {
        double dt = timestamp - lastTimestamp;
        sampleGapSecs = dt;
        if (!(dt > MIN_DT_SECS)) { // also NaN: the first sample
            dt = MIN_DT_SECS;
        }
        lastTimestamp = timestamp;
        double maxTravel = maxSpeedMetersPerSec * SPEED_MARGIN * dt + SLACK_METERS;

        int n = modules.length;
        measureSilence(timestamp, driveNew, turnNew);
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
                // The same as a pause: the time since its last message that counted
                longestSilence[i] = timestamp - lastMessageTime[i];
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
                measureSpeed(i, timestamp, travel, reject == Reject.NONE, driveNew[i]);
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

    /** Notes for each module how long no motor sent anything. */
    private void measureSilence(double timestamp, boolean[] driveNew, boolean[] turnNew) {
        boolean anyNew = false;
        for (int i = 0; i < modules.length; i++) {
            anyNew |= driveNew[i] || turnNew[i];
        }
        if (anyNew) {
            for (int i = 0; i < modules.length; i++) {
                longestSilence[i] = Math.max(longestSilence[i], timestamp - lastAnyMessageTime);
            }
            lastAnyMessageTime = timestamp;
        }
    }

    /**
     * Whether a step brings the distance of a pause of the whole bus: about as far as the wheel's last
     * speed would have taken it since its last message, and no farther than the fastest wheel
     * gets in that time. Without a pause that is never more than {@code maxTravel}.
     */
    private boolean fitsPause(int module, double timestamp, double travel, double maxTravel) {
        double pause = timestamp - lastMessageTime[module];
        return pause <= MAX_PAUSE_SECS
                && pause - longestSilence[module] <= Math.max(MAX_SPREAD_SECS, sampleGapSecs + 1e-9)
                && Math.abs(travel - speedBeforePause(module) * pause) <= maxTravel
                && Math.abs(travel) <= maxSpeedMetersPerSec * SPEED_MARGIN * pause + SLACK_METERS;
    }

    /**
     * The slower of the measured speed and that of the last step, so a wheel that stopped just before the
     * pause gets no room for a jump. A last step that was short only because its message came early or
     * late makes the guess too low, by an amount the travel that is always allowed covers.
     */
    private double speedBeforePause(int module) {
        double measured = speed[module];
        double lastStep = lastStepSpeed[module];
        if (measured * lastStep <= 0.0) {
            return 0.0;
        }
        return Math.abs(lastStep) < Math.abs(measured) ? lastStep : measured;
    }

    /** Keeps a wheel's speed for {@link #fitsPause}. Without a new message there is nothing to measure. */
    private void measureSpeed(
            int module, double timestamp, double travel, boolean counted, boolean isNew) {
        if (counted && !isNew) {
            return;
        }
        double measured = timestamp - speedStartTime[module];
        double distance = lastRaw[module].distance;
        lastStepSpeed[module] = travel / (timestamp - lastMessageTime[module]);
        lastMessageTime[module] = timestamp;
        longestSilence[module] = 0.0;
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
