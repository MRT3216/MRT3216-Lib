// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.OptionalDouble;
import org.wpilib.math.util.MathUtil;

/**
 * Decides what the cameras may do to the heading of a robot that stands still and is disabled, so that it
 * can be placed at any angle before a match.
 *
 * <p>One camera has to see enough steady views by itself ({@link AgreedHeading}), and not one view of any
 * other camera may be far from it. If cameras disagree, nobody can tell which is right, so nothing happens.
 * Nor does one say that a heading is right while a view of the last second is far from it. A turn that
 * the gyro notices throws away every view from before its end, however late it arrives: half a second of new
 * steady views makes a heading right again. All of those are newer than a far view from during the turn, so
 * that one does not hold them back.
 * A heading that the driver set stays, whatever the cameras see; they can only confirm it. The same goes for
 * every heading but a guess once the robot was enabled: a camera can be knocked in a match, and then agrees
 * with itself, while the gyro has kept a heading that was right.
 *
 * <p>Pure: fed logged values, no clock or hardware, so it is unit tested and replays exactly.
 */
final class DisabledHeading {
    /** Farthest a view of one camera may be from what another says. */
    static final double MAX_CAMERA_DIFFERENCE_RAD = Math.toRadians(4.0);
    /** A heading that is off by no more than this is right. */
    static final double RIGHT_WITHIN_RAD = Math.toRadians(2.0);
    /** Above this, someone turns the robot. */
    static final double STILL_RAD_PER_SEC = 0.05;

    enum State {
        /** Enabled, turning, or the heading may not come from the cameras now. */
        OFF,
        /** The cameras say another heading, but may not change the one we have. */
        CONTRADICTED,
        /** Too few views, or a camera disagrees with itself. */
        WAITING,
        /** Two cameras disagree with each other. */
        CAMERAS_DISAGREE,
        /** The cameras say how far off the heading is. */
        AGREED
    }

    private final AgreedHeading[] cameras;
    private boolean allowed = false;
    private State state = State.OFF;
    private double correctionRad = Double.NaN;
    private double now = Double.NaN;
    /** When the newest picture behind the last decision was taken. */
    private double agreedSecs = Double.NaN;
    /** When the newest picture was taken by which the heading was right, as long as no view since then says otherwise. */
    private double rightSecs = Double.NaN;
    /** When a view last said that it is wrong, if no steady views said since that it is right. */
    private double doubtedSecs = Double.NaN;
    /** When the heading was last set or turned: views from before say nothing about it. */
    private double changedSecs = Double.NEGATIVE_INFINITY;

    DisabledHeading(int cameraCount) {
        cameras = new AgreedHeading[cameraCount];
        for (int i = 0; i < cameraCount; i++) {
            cameras[i] = new AgreedHeading();
        }
    }

    /**
     * Call once per loop, before {@link #addSample}.
     *
     * @param allowed whether the robot is disabled and cameras may be believed
     */
    void update(double now, boolean allowed, double yawRateRadPerSec) {
        this.now = now;
        this.allowed = allowed && Math.abs(yawRateRadPerSec) <= STILL_RAD_PER_SEC;
        for (AgreedHeading camera : cameras) {
            camera.update(now);
        }
        if (!allowed) {
            rightSecs = Double.NaN; // the light before a match needs a check from after the last enable
        }
        if (!this.allowed) {
            startOver();
        }
    }

    /** The robot's heading was set or turned. Call after {@link #update}. */
    void headingSet() {
        startOver();
        changedSecs = now;
        rightSecs = Double.NaN;
        doubtedSecs = Double.NaN;
    }

    /** The heading is right: steady views said so. */
    void headingConfirmed() {
        rightSecs = agreedSecs; // not now: the same pictures say so for another half a second
        doubtedSecs = Double.NaN;
    }

    /**
     * Whether steady views said within this time that the heading is right, and not one view since then that
     * it is wrong. The robot can be turned without the gyro noticing, and then it takes a second until
     * steady views say so.
     */
    boolean isHeadingRight(double maxAgeSecs) {
        return now - rightSecs <= maxAgeSecs;
    }

    /** Whether a view said within this time that the heading is wrong, and steady ones have not denied it. */
    boolean isHeadingDoubted(double maxAgeSecs) {
        return now - doubtedSecs <= maxAgeSecs;
    }

    private void startOver() {
        for (AgreedHeading camera : cameras) {
            camera.startOver();
        }
    }

    /** Takes the robot yaw from one solve of two or more tags, and the robot's heading back then. */
    void addSample(int camera, double timestamp, double visionYawRad, double robotYawRad) {
        cameras[camera].addSample(timestamp, visionYawRad, robotYawRad);
        double off = Math.abs(MathUtil.angleModulus(visionYawRad - robotYawRad));
        // Written so that a view that is not a real number says that it is wrong.
        if (timestamp > changedSecs && !(off <= MAX_CAMERA_DIFFERENCE_RAD)) {
            rightSecs = Double.NaN;
            doubtedSecs = now;
        }
    }

    /**
     * Decides, after this loop's samples.
     *
     * @param source where the robot's heading comes from
     * @param wasEnabled whether the robot was ever enabled since it booted
     */
    State decide(HeadingSource source, boolean wasEnabled) {
        boolean stays =
                source.isDrivers() || (wasEnabled && source != HeadingSource.GUESS);
        state = look(stays);
        return state;
    }

    private State look(boolean stays) {
        correctionRad = Double.NaN;
        boolean aViewIsFarOff = false;
        double smallest = Double.NaN;
        if (!allowed) {
            return State.OFF;
        }
        for (AgreedHeading camera : cameras) {
            aViewIsFarOff |= !camera.allWithin(0.0, MAX_CAMERA_DIFFERENCE_RAD);
            OptionalDouble agreed = camera.correction();
            if (agreed.isEmpty()) {
                continue;
            }
            for (AgreedHeading other : cameras) {
                if (!other.allWithin(agreed.getAsDouble(), MAX_CAMERA_DIFFERENCE_RAD)) {
                    return State.CAMERAS_DISAGREE;
                }
            }
            // The smallest, so that the order of the cameras does not matter.
            if (!(Math.abs(smallest) <= Math.abs(agreed.getAsDouble()))) {
                smallest = agreed.getAsDouble();
                agreedSecs = camera.newestSecs();
            }
        }
        if (Double.isNaN(smallest)) {
            return State.WAITING;
        }
        // With a correction of zero there is no far view here: it ended above, in CAMERAS_DISAGREE.
        boolean right = !aViewIsFarOff && Math.abs(smallest) <= RIGHT_WITHIN_RAD;
        if (!right && stays) {
            return State.CONTRADICTED;
        }
        correctionRad = right ? 0.0 : smallest;
        return State.AGREED;
    }

    /** How far to turn the robot's heading, radians, in {@link State#AGREED}. Empty if it is right. */
    OptionalDouble correction() {
        return Math.abs(correctionRad) > 0.0
                ? OptionalDouble.of(correctionRad)
                : OptionalDouble.empty();
    }

    State state() {
        return state;
    }
}
