// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import org.wpilib.math.geometry.Rotation2d;

/**
 * The heading that odometry uses: the gyro's while it answers, the wheels' while it does not, with
 * no jump when a gyro comes back counting from somewhere else.
 *
 * <p>A gyro that returns is first lined up with the wheels' heading and only its turning counts from
 * there. Whether its own heading is worth anything depends on what happened meanwhile:
 *
 * <ul>
 *   <li>Nothing: it kept counting, so it is right and the wheels, which slip, are not. Its own
 *       heading is used again after half a second, because the report of a reboot can come that late.
 *   <li>It rebooted, or it was never read before: its zero means nothing, so it stays lined up.
 *   <li>The robot's heading was reset: the difference between wheels and gyro is from before the
 *       reset, so it stays lined up here too.
 * </ul>
 *
 * <p>A gyro that never went away but whose yaw jumps is treated as one that returned: the zero of a
 * reboot can come before its report. A healthy gyro whose robot is hit that hard loses nothing by it, as
 * its own heading is used again after the half second.
 *
 * <p>A reported reboot is certain, but its new zero can come later than the report, and nothing says how
 * much later. So no countdown ends the wait for it, only the new zero itself: the yaw, and not just the
 * wheels, jumps to near zero from one sample to the next. Any other jump between two samples is a hit or
 * slip. A gap is a loop or a sample without a usable yaw, whatever the reason. A new zero that comes in one
 * is not told apart from a robot that turned while the wheels slipped. So while a new zero is waited for,
 * the yaw stays lined up after every gap, and the wait goes on. All that costs is that the wheels measure
 * the turn during later gaps too.
 *
 * <p>Not covered, and the heading is then wrong until it is reset. Issue #173 measures on a robot
 * whether a Pigeon ever does either:
 *
 * <ul>
 *   <li>A reboot with no missed loop, in which the yaw jumps by {@link #JUMP_DEGREES} or less in another
 *       loop than the first one with a yaw after the report. The heading is off by the jump.
 *   <li>A report later than half a second after the return or the jump, or none. That includes a second
 *       jump to zero after one report: only one new zero is expected of each.
 *   <li>While a new zero is waited for: a hit that turns the robot by more than {@link #JUMP_DEGREES}
 *       between two samples and leaves the gyro's yaw near zero. It looks the same. The heading is off by
 *       what the wheels missed, and a real new zero after it counts as never reported.
 *   <li>Such a hit in the half second before a report whose new zero is still to come: the hit is taken
 *       for that new zero.
 * </ul>
 *
 * <p>Refusing a gyro that disagrees with the wheels after the half second would cover the second, but
 * also throw away a right heading whenever the wheels slipped a lot.
 *
 * <p>Pure: fed logged inputs, no clock or hardware, so it is unit tested and replays exactly.
 */
final class GyroHeading {
    /**
     * How many loops after a gyro returns the report of its reboot may still come in: 0.5 s at 20 ms.
     * The report travels apart from the yaw, so it can be the later one.
     */
    static final int LATE_REPORT_LOOPS = 25;

    /**
     * How far gyro and wheels may disagree about the turn from one sample to the next, degrees. More
     * is a jump. Samples are at most 10 ms apart on a robot, so that would be 1000 degrees per second.
     */
    static final double JUMP_DEGREES = 10.0;

    private Rotation2d heading = Rotation2d.ZERO;
    /** Added to the gyro's yaw, for the heading it is trusted to know. */
    private Rotation2d offset = Rotation2d.ZERO;
    /** Added on top while a gyro that returned is only lined up with the wheels; else zero. */
    private Rotation2d linedUp = Rotation2d.ZERO;
    /** Loops until its own heading may be trusted again. */
    private int linedUpLoopsLeft = 0;

    private boolean everRead = false;
    /** From the first loop without the gyro, or with a report, until its yaw is used again. */
    private boolean outage = false;
    private boolean useGyro = false;
    /**
     * Whether a gyro that returns or jumps stays lined up with the wheels' heading. Stays on for the
     * half second after it returned, in case it goes on with its old yaw at first.
     */
    private boolean keepHeading = false;

    /**
     * From the report of a reboot until its new zero was seen: until then the yaw may still be the old
     * one. Unlike {@link #rebooted}, a reset of the robot's heading does not end it.
     */
    private boolean newZeroDue = false;
    /** The yaw of the last sample, or null if it had none that could be used, for whatever reason. */
    private Rotation2d lastYaw = null;

    private boolean sampledThisLoop = true;
    /** Whether the yaw jumped to near zero, unannounced, in the last half second: a report may come. */
    private boolean zeroSeen = false;

    private boolean rebooted = false;

    /**
     * Call once per loop, before its samples.
     *
     * @param available whether the gyro answers and sent yaw samples this loop
     * @param resetOccurred whether the gyro reported a reboot this loop
     */
    void startLoop(boolean available, boolean resetOccurred) {
        if (resetOccurred) {
            rebooted = true;
            keepHeading = true;
            newZeroDue = !zeroSeen;
            zeroSeen = false;
        }
        outage |= resetOccurred || !available;
        if (!sampledThisLoop) {
            lastYaw = null; // a loop without any sample is a gap too
        }
        sampledThisLoop = false;
        useGyro = available;
        if (linedUpLoopsLeft > 0) {
            linedUpLoopsLeft--; // running out changes nothing by itself: see sample
        }
    }

    /**
     * Takes one odometry sample.
     *
     * @param yaw the gyro's yaw, or null when it has none for this sample, or one that it sent before it
     *     last dropped out or reported a reboot
     * @param wheelChangeRad how far the wheels say the robot turned since the last sample, radians
     * @return the heading at this sample
     */
    Rotation2d sample(Rotation2d yaw, double wheelChangeRad) {
        Rotation2d fromWheels = heading.plus(new Rotation2d(wheelChangeRad));
        sampledThisLoop = true;
        if (!usesGyro(yaw)) {
            lastYaw = null;
            heading = fromWheels;
            return heading;
        }
        if (!outage && linedUpLoopsLeft == 0) {
            // No report came: it only dropped out, and knows best. Done here, with a yaw at hand, so
            // the heading never moves while the gyro is gone. After an outage the count starts over.
            heading = heading.minus(linedUp);
            linedUp = Rotation2d.ZERO;
            keepHeading = false;
            zeroSeen = false;
            fromWheels = heading.plus(new Rotation2d(wheelChangeRad));
        }
        Rotation2d disagreement = fromWheels.minus(yaw.plus(offset).plus(linedUp));
        boolean jumped = everRead && Math.abs(disagreement.getDegrees()) > JUMP_DEGREES;
        if (outage || jumped) {
            boolean gap = lastYaw == null;
            boolean newZero =
                    jumped
                            && !gap
                            && Math.abs(yaw.minus(lastYaw).getDegrees()) > JUMP_DEGREES
                            && Math.abs(yaw.getDegrees()) <= JUMP_DEGREES;
            boolean mayBeNewZero = newZeroDue && (gap || newZero);
            outage = false;
            if (newZero) {
                zeroSeen = !newZeroDue; // each report is owed one new zero, before it or after it
                newZeroDue = false;
            }
            linedUp = fromWheels.minus(yaw.plus(offset));
            linedUpLoopsLeft = LATE_REPORT_LOOPS;
            if (keepHeading || !everRead || mayBeNewZero) {
                stayLinedUp();
            }
        }
        everRead = true;
        lastYaw = yaw;
        heading = yaw.plus(offset).plus(linedUp);
        return heading;
    }

    private void stayLinedUp() {
        offset = offset.plus(linedUp);
        linedUp = Rotation2d.ZERO;
    }

    /** Whether {@link #sample} takes this yaw in this loop, not the wheels' turn. */
    boolean usesGyro(Rotation2d yaw) {
        return useGyro && yaw != null && Double.isFinite(yaw.getRadians());
    }

    /** Call when the robot's heading is reset: what the gyro said before no longer matters. */
    void headingReset() {
        keepHeading |= outage;
        stayLinedUp();
        rebooted = false;
    }

    /** The heading at the last sample. */
    Rotation2d heading() {
        return heading;
    }

    /** True from a reboot of the gyro until the robot's heading is reset. */
    boolean rebooted() {
        return rebooted;
    }
}
