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
 * <p>One step of the robot is made only from modules that say how far they went in the same time: from
 * the last step until now. So a module counts when:
 *
 * <ul>
 *   <li>its motors are answering, and a new message of its drive motor came,
 *   <li>its position is a real number,
 *   <li>it has been answering since the last step, and
 *   <li>its wheel moved no farther than it could have, see below.
 * </ul>
 *
 * <p>Two such modules are enough to know how the robot moved. The pose estimator needs four, so the
 * others get the motion these two say they had. For one that is only silent for a moment, that is
 * where it is taken to be: its next message brings just the difference. With fewer than two, the guard
 * waits as long as at least two may still say how far they went: nothing moves, and the next step brings
 * the whole distance. If not even two are left, that distance is lost, the position holds (heading
 * still follows the gyro, and vision still corrects) and all start over together.
 *
 * <p>What tells a silent motor from one at rest is the arrival of its messages, not what they say: at
 * rest it goes on sending the same position.
 *
 * <p>After a pause of the bus a step is longer than a wheel can go in one sample. It counts if it is no
 * farther than that from where the wheel's speed just before the pause would have taken it, and no
 * farther than the fastest wheel gets in the pause. While two modules are heard no step is longer than
 * a sample, so a module that was silent alone gets no more room than ever.
 *
 * <p>Known limit: an encoder that jumps while fewer than two modules are heard, onward and about as far as
 * its wheel would have rolled, counts. Nothing can tell it from a real pause. It is one module of four,
 * and at most 0.32 m at a top speed of 4 m/s, 0.395 m at 5 m/s: the time is fixed, so it grows with the
 * speed.
 *
 * <p>Known limit: right after all modules came back together their speeds are not known for about 20 ms,
 * and when the last messages before a pause are old ones that came late, the wheels seem to stop. A long
 * pause just then looks like a jump of all: its distance is lost once (less than 0.24 m at 4 m/s), and
 * the guard says that it holds.
 *
 * <p>Known limit: during one pause an encoder starts anew and, of the other three modules, two die. Only
 * one module then knows the distance of that pause, and one is not enough, so it is lost once, in the
 * same way.
 *
 * <p>A module that jumped, or that comes back, starts at the next step, from its reading then, and counts
 * from the one after.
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
        /** It was only late. Not a bad reading. */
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

    /** A wheel's speed is measured over at least this long, so timestamp jitter does not matter. */
    private static final double SPEED_WINDOW_SECS = 0.02;

    private final Translation2d[] modules;
    private final double maxSpeedMetersPerSec;

    /** Each module's reading at the last step that counted; of a silent one, what it would have been. */
    private final SwerveModulePosition[] lastRaw;
    private final boolean[] hasBaseline;
    /** When that was: the same moment for every module, so all travel covers the same time. */
    private double lastStepTime = Double.NaN;
    /** Each wheel's speed before the last pause, and the measurement now running. */
    private final double[] speed;
    private final double[] speedDistance;
    private double speedSecs = 0.0;
    /** Speed in the last step: rough, but it shows a stop at once. */
    private final double[] lastStepSpeed;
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
        speed = new double[n];
        speedDistance = new double[n];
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
     * @param isNew for each module, whether a message of its drive motor came since the last sample
     * @param raw for each module, the wheel distance and angle it reported
     */
    void update(
            double timestamp,
            boolean[] answering,
            boolean[] late,
            boolean[] isNew,
            SwerveModulePosition[] raw) {
        double dt = timestamp - lastTimestamp;
        if (!(dt > MIN_DT_SECS)) { // also NaN: the first sample
            dt = MIN_DT_SECS;
        }
        lastTimestamp = timestamp;
        double maxTravel = maxSpeedMetersPerSec * SPEED_MARGIN * dt + SLACK_METERS;
        double stepSecs = timestamp - lastStepTime;

        int n = modules.length;
        Translation2d[] moved = new Translation2d[n];
        usedCount = 0;
        int silent = 0;
        for (int i = 0; i < n; i++) {
            double travel = raw[i].distance - lastRaw[i].distance;
            Reject reject = Reject.NONE;
            if (!answering[i] && !late[i]) {
                reject = Reject.NOT_ANSWERING;
            } else if (!isFinite(raw[i])) {
                reject = Reject.NOT_FINITE;
            } else if (!hasBaseline[i]) {
                reject = answering[i] ? Reject.NEW_BASELINE : Reject.LATE;
            } else if (!answering[i] || !isNew[i]) {
                reject = answering[i] ? Reject.NONE : Reject.LATE;
                silent++;
            } else if (Math.abs(travel) > maxTravel
                    && !fitsPause(i, stepSecs, travel, maxTravel)) {
                reject = Reject.JUMP;
            } else {
                moved[i] = new Translation2d(travel, raw[i].angle);
                usedCount++;
            }
            rejects[i] = reject;
            if (reject == Reject.NOT_ANSWERING
                    || reject == Reject.NOT_FINITE
                    || reject == Reject.JUMP) {
                rejectCounts[i]++;
                hasBaseline[i] = false;
            }
        }

        headingChangeRad = 0.0;
        boolean known = usedCount >= MIN_MODULES;
        waiting = !known && usedCount + silent >= MIN_MODULES;
        if (waiting) {
            return; // every baseline stays: the next step brings all of the distance
        }
        if (known) {
            headingChangeRad = fillFromTheOthers(modules, moved);
            for (int i = 0; i < n; i++) {
                move(i, moved[i], raw[i].angle, rejects[i] == Reject.NONE && isNew[i]);
            }
        }
        measureSpeeds(known, moved, raw, stepSecs);
        lastStepTime = timestamp;
        for (int i = 0; i < n; i++) {
            if (known && hasBaseline[i]) {
                continue; // move() took it along
            }
            // Only a reading from this moment covers the same time as the others from here on
            hasBaseline[i] = answering[i] && isNew[i] && isFinite(raw[i]);
            lastRaw[i] = new SwerveModulePosition(raw[i].distance, raw[i].angle);
        }
    }

    /**
     * Moves one module by what it did, or by what the others say it did. A silent one's baseline goes
     * along: its next reading then brings only the difference, however long it was silent.
     */
    private void move(int module, Translation2d moved, Rotation2d angle, boolean measured) {
        double travel = rawTravel(moved, angle);
        lastRaw[module] = new SwerveModulePosition(lastRaw[module].distance + travel, angle);
        SwerveModulePosition before = fused[module];
        if (measured) {
            fused[module] = new SwerveModulePosition(before.distance + travel, angle);
            return;
        }
        double distance = moved.getNorm();
        Rotation2d direction =
                distance > 1e-9
                        ? new Rotation2d(Math.atan2(moved.getY(), moved.getX()))
                        : before.angle;
        fused[module] = new SwerveModulePosition(before.distance + distance, direction);
    }

    private static boolean isFinite(SwerveModulePosition reading) {
        return Double.isFinite(reading.distance) && Double.isFinite(reading.angle.getRadians());
    }

    /**
     * Whether a step brings the distance of a pause: about as far as the wheel's last speed would have
     * taken it since the last step, and no farther than the fastest wheel gets in that time. Without
     * a pause that is never more than {@code maxTravel}.
     */
    private boolean fitsPause(int module, double pause, double travel, double maxTravel) {
        return pause <= MAX_PAUSE_SECS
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

    /** Keeps the wheels' speeds for {@link #fitsPause}. When the motion is not known they start anew. */
    private void measureSpeeds(
            boolean known, Translation2d[] moved, SwerveModulePosition[] raw, double stepSecs) {
        speedSecs += stepSecs;
        boolean longEnough = speedSecs >= SPEED_WINDOW_SECS;
        double fastest = maxSpeedMetersPerSec * SPEED_MARGIN;
        for (int i = 0; i < modules.length; i++) {
            double travel =
                    known && isFinite(raw[i]) ? rawTravel(moved[i], raw[i].angle) : 0.0;
            lastStepSpeed[i] = travel / stepSecs;
            speedDistance[i] += travel;
            if (!known) {
                speed[i] = 0.0;
            } else if (longEnough) {
                // Single steps may be longer than a wheel can go, within the slack: that is not a speed
                speed[i] = Math.clamp(speedDistance[i] / speedSecs, -fastest, fastest);
            }
            if (!known || longEnough) {
                speedDistance[i] = 0.0;
            }
        }
        if (!known || longEnough) {
            speedSecs = 0.0;
        }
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
