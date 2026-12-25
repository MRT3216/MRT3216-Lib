// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import org.wpilib.math.geometry.Rotation2d;

/**
 * The heading that odometry uses: the gyro's while it answers, the wheels' while it does not, with
 * no jump when a gyro comes back counting from somewhere else.
 *
 * <p>What a returning gyro says is worth depends on what happened meanwhile:
 *
 * <ul>
 *   <li>Nothing: it kept counting, so it is right and the wheels, which slip, are not. Its own
 *       heading is used again.
 *   <li>It rebooted, or it was never read before: its zero means nothing, so it goes on from the
 *       wheels' heading.
 *   <li>The robot's heading was reset: the difference between wheels and gyro is from before the
 *       reset, so it goes on from the wheels' heading here too.
 * </ul>
 *
 * <p>Pure: fed logged inputs, no clock or hardware, so it is unit tested and replays exactly.
 */
final class GyroHeading {
    /**
     * How many loops after a gyro returns the report of its reboot may still come in and undo the
     * jump: 0.5 s at 20 ms. The report travels apart from the yaw, so it can be the later one.
     */
    static final int LATE_REPORT_LOOPS = 25;

    private Rotation2d heading = Rotation2d.ZERO;
    /** Added to the gyro's yaw. */
    private Rotation2d offset = Rotation2d.ZERO;

    private boolean everRead = false;
    /** From the first loop without the gyro until its yaw is used again. */
    private boolean outage = false;
    /** Whether the gyro answered in the loop before this one, without a reboot since. */
    private boolean settled = false;

    private boolean useGyro = false;
    /** Whether a gyro that returns goes on from the wheels' heading. */
    private boolean keepHeading = false;

    /**
     * What the last return changed, wheels minus gyro, while a late report can still undo it. Several
     * returns within that time add up: the report can be about any of them.
     */
    private Rotation2d returnChange = Rotation2d.ZERO;

    private int lateReportLoopsLeft = 0;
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
            if (lateReportLoopsLeft > 0) {
                // The jump at its return may have been this reboot, so take it back. If it was not,
                // this only undoes the wheels' slip that the gyro had corrected.
                heading = heading.plus(returnChange);
                lateReportLoopsLeft = 0;
            }
            // Always: it may also be a second reboot, whose new zero is yet to come.
            keepHeading = true;
            outage = true;
            settled = false; // this loop's first samples can still be from before the reboot
        } else if (lateReportLoopsLeft > 0) {
            lateReportLoopsLeft--;
        }

        if (!available) {
            outage = true;
            settled = false;
            useGyro = false;
        } else {
            // In the loop in which it returns, the first samples can still be its last yaw from
            // before the outage, so that loop stays on the wheels.
            useGyro = !outage || settled;
            settled = true;
        }
    }

    /**
     * Takes one odometry sample.
     *
     * @param yaw the gyro's yaw, or null when it has none for this sample
     * @param wheelChangeRad how far the wheels say the robot turned since the last sample, radians
     * @return the heading at this sample
     */
    Rotation2d sample(Rotation2d yaw, double wheelChangeRad) {
        Rotation2d fromWheels = heading.plus(new Rotation2d(wheelChangeRad));
        if (!usesGyro(yaw)) {
            heading = fromWheels;
            return heading;
        }
        if (outage) {
            outage = false;
            Rotation2d change = fromWheels.minus(yaw.plus(offset));
            if (keepHeading || !everRead) {
                offset = offset.plus(change);
            } else {
                returnChange = lateReportLoopsLeft > 0 ? returnChange.plus(change) : change;
                lateReportLoopsLeft = LATE_REPORT_LOOPS;
            }
            keepHeading = false;
        }
        everRead = true;
        heading = yaw.plus(offset);
        return heading;
    }

    /** Whether {@link #sample} takes this yaw in this loop, not the wheels' turn. */
    boolean usesGyro(Rotation2d yaw) {
        return useGyro && yaw != null && Double.isFinite(yaw.getRadians());
    }

    /** Call when the robot's heading is reset: what the gyro said before no longer matters. */
    void headingReset() {
        keepHeading |= outage;
        lateReportLoopsLeft = 0;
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
