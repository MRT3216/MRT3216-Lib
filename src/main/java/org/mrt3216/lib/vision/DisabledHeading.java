// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.Arrays;
import java.util.OptionalDouble;

/**
 * Decides what the cameras may do to the heading of a robot that stands still and is disabled, so that it
 * can be placed at any angle before a match.
 *
 * <p>One camera has to see enough steady views by itself ({@link AgreedHeading}), and not one view of any
 * other camera may be far from it. If cameras disagree, nobody can tell which is right, so nothing happens.
 * If the heading came from one of them before the other saw the tags, it no longer counts, also when it
 * was the good one and the heading was right.
 * Nor does one say that a heading is right while a view of the last second is far from it. A turn that
 * the gyro notices throws away every view from before its end, however late it arrives: half a second of new
 * steady views makes a heading right again. All of those are newer than a far view from during the turn, so
 * that one does not hold them back.
 * A heading that the driver set stays, whatever the cameras see. The same goes for
 * every heading but a guess once the robot was enabled: a camera can be knocked in a match, and then agrees
 * with itself, while the gyro has kept a heading that was right.
 *
 * <p>What this can't notice: one camera whose mount is off, while no other camera sees two tags. Its
 * views are as steady as those of a good one, and a robot placed as crooked looks the same to it. The heading
 * is then off by as much as the mount, until the driver or an auto sets it. Nothing on a robot that stands
 * still could tell: its gyro does not know where it was put.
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
        /** They do so steadily, and the heading we have is from one of them. */
        DOUBTED,
        /** The cameras say how far off the heading is. */
        AGREED
    }

    private final AgreedHeading[] cameras;
    private boolean allowed = false;
    private State state = State.OFF;
    private double correctionRad = Double.NaN;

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
        this.allowed = allowed && Math.abs(yawRateRadPerSec) <= STILL_RAD_PER_SEC;
        for (AgreedHeading camera : cameras) {
            camera.update(now);
        }
        if (!this.allowed) {
            startOver();
        }
    }

    /** The robot's heading was set or turned: views from before say nothing about it. Call after {@link #update}. */
    void startOver() {
        for (AgreedHeading camera : cameras) {
            camera.startOver();
        }
    }

    /** Takes the robot yaw from one solve of two or more tags, and the robot's heading back then. */
    void addSample(int camera, double timestamp, double visionYawRad, double robotYawRad) {
        cameras[camera].addSample(timestamp, visionYawRad, robotYawRad);
    }

    /**
     * Decides, after this loop's samples.
     *
     * @param source where the robot's heading comes from
     * @param wasEnabled whether the robot was ever enabled since it booted
     */
    State decide(HeadingSource source, boolean wasEnabled) {
        boolean stays =
                source == HeadingSource.DRIVER || (wasEnabled && source != HeadingSource.GUESS);
        state = look(stays);
        // Not for a single far view, which good cameras have too.
        if (state == State.CAMERAS_DISAGREE
                && source == HeadingSource.CAMERAS
                && !wasEnabled
                && areSteadilyApart()) {
            state = State.DOUBTED;
        }
        return state;
    }

    private boolean areSteadilyApart() {
        double[] agreed =
                Arrays.stream(cameras)
                        .map(AgreedHeading::correction)
                        .filter(OptionalDouble::isPresent)
                        .mapToDouble(OptionalDouble::getAsDouble)
                        .toArray();
        for (double one : agreed) {
            for (double other : agreed) {
                if (Math.abs(Math.IEEEremainder(one - other, 2.0 * Math.PI)) > MAX_CAMERA_DIFFERENCE_RAD) {
                    return true;
                }
            }
        }
        return false;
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
