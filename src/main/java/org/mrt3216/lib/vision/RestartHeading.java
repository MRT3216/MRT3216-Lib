// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.OptionalDouble;

/**
 * Decides whether vision may correct the heading, once, because the robot code restarted during a
 * match. The heading is then zero wherever the robot faces, and only the driver could fix it.
 *
 * <p>A restart during a match is a first contact with the Driver Station, on a field, in which the
 * robot is already enabled. In any other start the robot is seen disabled first. A restart in the
 * few disabled seconds between auto and teleop looks like a normal start, so it is not corrected.
 *
 * <p>The correction needs steady views, see {@link AgreedHeading}, of all cameras together. It can come
 * until {@link #ALLOWED_SECS} after the restart, and never once the driver or the cameras have set the
 * heading. While the robot is disabled, pictures do not count if {@link DisabledHeading} decides then.
 *
 * <p>Pure: fed logged values, no clock or hardware, so it is unit tested and replays exactly.
 */
final class RestartHeading {
    /** How long after the restart a correction may still come: cameras may have to boot too. */
    static final double ALLOWED_SECS = 30.0;

    enum State {
        /** No Driver Station yet. */
        BOOTING,
        /** Restarted during a match: waiting for steady views. */
        WATCHING,
        /** Corrected, also while disabled, too late, or never needed. */
        DONE
    }

    private final AgreedHeading views = new AgreedHeading();
    private State state = State.BOOTING;
    private double restartSecs = Double.NaN;

    State state() {
        return state;
    }

    /**
     * Call once per loop, before {@link #addSample}.
     *
     * @param onlyWhileEnabled whether something else corrects the heading while the robot is disabled
     */
    void update(
            double now,
            boolean dsAttached,
            boolean fmsAttached,
            boolean enabled,
            boolean onlyWhileEnabled) {
        views.update(now);
        if (state == State.BOOTING && dsAttached) {
            state = fmsAttached && enabled ? State.WATCHING : State.DONE;
            restartSecs = now;
            views.startOver();
        }
        if (state == State.WATCHING && now - restartSecs > ALLOWED_SECS) {
            state = State.DONE;
        }
        if (onlyWhileEnabled && !enabled) {
            views.startOver();
        }
    }

    /**
     * Forgets what was seen, and every picture taken until now. Call after {@link #update}, when the
     * robot's heading was set, or while the cameras can not be trusted.
     */
    void startOver() {
        views.startOver();
    }

    /** The driver may have set the heading: it stays, whatever the cameras see. */
    void driverSetHeading() {
        state = State.DONE;
    }

    /** Takes the robot yaw from one solve of two or more tags, and the robot's heading back then. */
    void addSample(double timestamp, double visionYawRad, double robotYawRad) {
        if (state == State.WATCHING) {
            views.addSample(timestamp, visionYawRad, robotYawRad);
        }
    }

    /**
     * The cameras turned or confirmed the heading: it happens only once. Before the first contact it says
     * nothing, as an auto that starts over at that contact sets a wrong heading again.
     */
    void camerasSetHeading() {
        if (state == State.WATCHING) {
            state = State.DONE;
        }
    }

    /** How far to turn the robot's heading, radians. Empty when it must stay. */
    OptionalDouble correction() {
        return state == State.WATCHING ? views.correction() : OptionalDouble.empty();
    }
}
