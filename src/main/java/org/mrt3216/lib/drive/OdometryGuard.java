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
 * <p>When the whole bus pauses for a moment, all modules are late at once. The guard then remembers how
 * things stood before the pause and goes on as always. If two modules that were good back then are good
 * again in time, it takes one step from there, less what it counted since. So the whole distance is
 * in, whatever came back first. If they are not, nothing changes: a module that dies in the pause costs no
 * more than it would without this.
 *
 * <p>Known limit: a reading is late for 40 ms at most ({@link
 * PhoenixOdometryThread#MAX_POSITION_AGE_SECS}). A longer pause loses its distance and the position holds.
 *
 * <p>Known limit: a module that is late while two others are good is left out for two samples, and that
 * costs a little distance each time. When many single messages go missing it adds up: {@link
 * #isLosingMessages} says so.
 *
 * <p>Known limit: a wheel's position that jumps during a pause counts if it stays within half of what
 * another wheel went, plus 2 cm. While a module is missing it may be as far as a wheel can go in that
 * time, 0.27 m after 40 ms at a top speed of 5 m/s.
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
        /** It was late in a pause that may still be made up for. Not a bad reading. */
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
     * How long after the last good sample a pause may still be made up for. A single pause is over sooner,
     * see above; this ends the wait for two modules that are late in turns.
     */
    static final double MAX_PAUSE_SECS = 0.06;

    /**
     * How much farther than the second fastest wheel one may go. However the robot drives and turns, the
     * wheels of a square drivetrain differ by a factor of 1.42 at most.
     */
    private static final double FASTER_THAN_ANOTHER = 1.5;

    /** Modules that drop out this often in {@link #DROPOUT_WINDOW_SECS} say that the bus is not well. */
    static final int MANY_DROPOUTS = 12;

    static final double DROPOUT_WINDOW_SECS = 1.0;

    /** What a step over a whole pause starts from. */
    private record BeforePause(
            double timestamp,
            boolean[] hasBaseline,
            SwerveModulePosition[] lastRaw) {}

    private final Translation2d[] modules;
    private final double maxSpeedMetersPerSec;

    private final SwerveModulePosition[] lastRaw;
    private final boolean[] hasBaseline;
    private final SwerveModulePosition[] fused;
    private final Reject[] rejects;
    private final long[] rejectCounts;
    /** When the last sample was taken. */
    private double lastTimestamp = Double.NaN;
    /** How things stood when a pause began, or null when there is none. */
    private BeforePause beforePause = null;
    /** For each module, the motion counted since then, in the robot's frame. */
    private final Translation2d[] countedInPause;
    /** How far the robot has turned since then by what was counted, radians. */
    private double turnedInPauseRad = 0.0;
    /** Whether the last sample gave up on a pause. At least its first step is lost: it held there. */
    private boolean lostInPause = false;
    /** When a module that was good until then was not answering: the newest ones, round and round. */
    private final double[] dropoutTimes = new double[MANY_DROPOUTS];
    /** Where the next one goes, so also where the oldest is. */
    private int oldestDropout = 0;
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
        countedInPause = new Translation2d[n];
        for (int i = 0; i < n; i++) {
            lastRaw[i] = new SwerveModulePosition();
            fused[i] = new SwerveModulePosition();
            rejects[i] = Reject.NONE;
        }
        Arrays.fill(dropoutTimes, Double.NaN);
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
        boolean[] good = new boolean[modules.length];
        for (int i = 0; i < modules.length; i++) {
            good[i] = answering[i] && isFinite(raw[i]);
            if (hasBaseline[i] && !answering[i]) { // also in a pause that is made up for
                dropoutTimes[oldestDropout] = timestamp;
                oldestDropout = (oldestDropout + 1) % MANY_DROPOUTS;
            }
        }
        if (beforePause == null && countBoth(hasBaseline, good) < MIN_MODULES) {
            beforePause =
                    new BeforePause(
                            lastTimestamp, hasBaseline.clone(), lastRaw.clone());
            Arrays.fill(countedInPause, Translation2d.ZERO);
            turnedInPauseRad = 0.0;
        }
        BeforePause resumed = null;
        lostInPause = false;
        if (beforePause != null) {
            double sincePause = timestamp - beforePause.timestamp;
            int back = 0;
            int mayComeBack = 0;
            for (int i = 0; i < modules.length; i++) {
                // A module that was neither may have restarted: its old reading is of no use any more
                beforePause.hasBaseline[i] &= good[i] || late[i];
                if (beforePause.hasBaseline[i] && good[i]) {
                    // One that jumped does not end the pause: others may be counting since
                    double travel = Math.abs(raw[i].distance - beforePause.lastRaw[i].distance);
                    back += travel <= maxTravel(sincePause) ? 1 : 0;
                } else if (beforePause.hasBaseline[i]) {
                    mayComeBack++;
                }
            }
            if (!(sincePause <= MAX_PAUSE_SECS) || back + mayComeBack < MIN_MODULES) {
                lostInPause = true;
                beforePause = null;
            } else if (back >= MIN_MODULES) {
                resumed = beforePause;
                beforePause = null;
                lastTimestamp = resumed.timestamp;
                System.arraycopy(resumed.hasBaseline, 0, hasBaseline, 0, modules.length);
                System.arraycopy(resumed.lastRaw, 0, lastRaw, 0, modules.length);
            }
        }
        double maxTravel = maxTravel(timestamp - lastTimestamp);
        lastTimestamp = timestamp;
        if (resumed != null) {
            maxTravel = Math.min(maxTravel, maxTravelLikeTheOthers(good, raw));
        }

        int n = modules.length;
        Translation2d[] moved = new Translation2d[n];
        usedCount = 0;
        for (int i = 0; i < n; i++) {
            double travel = raw[i].distance - lastRaw[i].distance;
            Reject reject;
            if (beforePause != null && late[i]) {
                reject = Reject.LATE;
            } else if (!answering[i]) {
                reject = Reject.NOT_ANSWERING;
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
            if (reject != Reject.NONE && reject != Reject.NEW_BASELINE && reject != Reject.LATE) {
                rejectCounts[i]++;
            }
            hasBaseline[i] = good[i];
            if (hasBaseline[i]) {
                lastRaw[i] = new SwerveModulePosition(raw[i].distance, raw[i].angle);
            }
        }

        headingChangeRad = 0.0;
        if (usedCount < MIN_MODULES) {
            // After a pause this keeps what was counted in it
            return; // hold: the fused positions stay where they are
        }
        headingChangeRad = fillFromTheOthers(modules, moved);
        if (resumed != null) {
            // Taken off the step, never by putting old positions back: a wheel that runs backwards
            // gets a longer distance while others stand in for it, not a shorter one
            headingChangeRad -= turnedInPauseRad;
            for (int i = 0; i < n; i++) {
                moved[i] = moved[i].minus(countedInPause[i]);
            }
        } else if (beforePause != null) {
            turnedInPauseRad += headingChangeRad;
            for (int i = 0; i < n; i++) {
                countedInPause[i] = countedInPause[i].plus(moved[i]);
            }
        }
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

    /** A pause going on is not made up for: what was driven before now is no longer wanted. */
    void forgetPause() {
        beforePause = null;
    }

    private static int countBoth(boolean[] first, boolean[] second) {
        int count = 0;
        for (int i = 0; i < first.length; i++) {
            count += first[i] && second[i] ? 1 : 0;
        }
        return count;
    }

    /** The farthest a wheel can go in that time. */
    private double maxTravel(double secs) {
        double dt = secs > MIN_DT_SECS ? secs : MIN_DT_SECS; // also for NaN: the first sample
        return maxSpeedMetersPerSec * SPEED_MARGIN * dt + SLACK_METERS;
    }

    /**
     * A step after a pause is long, so a false jump would fit in it. One wheel alone can't have gone far:
     * the limit comes from the second longest travel. With a module missing that can be far shorter, when
     * the robot turns while it drives, so then there is no such limit.
     */
    private double maxTravelLikeTheOthers(boolean[] good, SwerveModulePosition[] raw) {
        if (countBoth(hasBaseline, good) < modules.length) {
            return Double.POSITIVE_INFINITY;
        }
        double longest = 0.0;
        double second = 0.0;
        for (int i = 0; i < modules.length; i++) {
            double travel = Math.abs(raw[i].distance - lastRaw[i].distance);
            second = Math.max(second, Math.min(longest, travel));
            longest = Math.max(longest, travel);
        }
        return FASTER_THAN_ANOTHER * second + SLACK_METERS;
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
     * Whether too few modules counted in the last sample to know how the robot moved. In a pause that may
     * still be made up for it says so only once that has failed.
     */
    boolean isHolding() {
        return lostInPause || usedCount < MIN_MODULES && beforePause == null;
    }

    /**
     * Whether modules keep dropping out and coming back, so often that the position is likely off though
     * it never holds. A module that stays silent drops out only once.
     */
    boolean isLosingMessages() {
        return lastTimestamp - dropoutTimes[oldestDropout] <= DROPOUT_WINDOW_SECS; // NaN: false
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
