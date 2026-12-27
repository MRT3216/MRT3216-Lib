// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.OptionalDouble;
import org.wpilib.math.util.MathUtil;

/**
 * Decides whether vision may correct the heading: before the robot is first enabled, or once because the
 * robot code restarted during a match. The heading is then zero wherever the robot faces, and otherwise
 * only the driver or an auto could fix it.
 *
 * <p>A restart during a match is a first contact with the Driver Station, on a field, in which the
 * robot is already enabled. In any other start the robot is seen disabled first. A restart in the
 * few disabled seconds between auto and teleop looks like a normal start.
 *
 * <p>If asked, the heading is also corrected after a normal start, until the robot is first enabled: as
 * often as the cameras find it more than {@link #RIGHT_WITHIN_RAD} off. One camera whose mount is off is
 * believed when no other sees tags. The driver's button puts that right.
 *
 * <p>The correction needs solves of two or more tags from {@link #MIN_SAMPLES} different moments
 * within {@link #WINDOW_SECS}, spread over {@link #MIN_SPAN_SECS}, that all agree with each other.
 * Several cameras seeing the same moment count once: a bad one is bad for all of them. It can come
 * until {@link #ALLOWED_SECS} after the restart, and never once the driver has set the heading. A
 * picture counts from when it was taken, however late it arrives: not when it is older than the
 * window, nor when it was taken before the first contact or before the views last started over.
 *
 * <p>Pure: fed logged values, no clock or hardware, so it is unit tested and replays exactly.
 */
final class RestartHeading {
    /** How long after the restart a correction may still come: cameras may have to boot too. */
    static final double ALLOWED_SECS = 30.0;

    static final double WINDOW_SECS = 1.0;
    static final double MIN_SPAN_SECS = 0.5;
    static final int MIN_SAMPLES = 10;
    /** Frames closer together than this are of the same moment. */
    static final double SAME_MOMENT_SECS = 0.015;
    /**
     * Farthest any solve may be from the middle one, which is the one that is used. So the outer two may be
     * twice this apart: camera mounts are not exact, and a stricter limit would stop good corrections.
     */
    static final double MAX_SPREAD_RAD = Math.toRadians(2.0);

    /** Before a match, a heading that is off by no more than this stays. */
    static final double RIGHT_WITHIN_RAD = Math.toRadians(2.0);

    /** A camera clock may be ahead by this much; a picture from later than that is an error. */
    static final double CLOCK_AHEAD_SECS = 0.02;

    enum State {
        /** No Driver Station yet. */
        BOOTING,
        /** A normal start, and not enabled yet: waiting for steady views. */
        BEFORE_MATCH,
        /** Restarted during a match: waiting for steady views. */
        WATCHING,
        /** Corrected, too late, or never needed. */
        DONE
    }

    private record Sample(double timestamp, double errorRad) {}

    private final List<Sample> samples = new ArrayList<>();
    private State state = State.BOOTING;
    private boolean beforeMatchToo = false;
    private double restartSecs = Double.NaN;
    private double now = Double.NaN;
    /** Pictures taken until then do not count. */
    private double startedOverSecs = Double.NEGATIVE_INFINITY;

    State state() {
        return state;
    }

    /** Also corrects the heading after a normal start, until the robot is first enabled. */
    void alsoBeforeMatch() {
        beforeMatchToo = true;
    }

    /** Call once per loop, before {@link #addSample}. */
    void update(double now, boolean dsAttached, boolean fmsAttached, boolean enabled) {
        this.now = now;
        if (state == State.BOOTING && dsAttached) {
            State normalStart = beforeMatchToo ? State.BEFORE_MATCH : State.DONE;
            state = fmsAttached && enabled ? State.WATCHING : normalStart;
            restartSecs = now;
            startedOverSecs = now;
        }
        if (state == State.BEFORE_MATCH && enabled
                || state == State.WATCHING && now - restartSecs > ALLOWED_SECS) {
            state = State.DONE;
        }
        samples.removeIf(sample -> !inWindow(sample.timestamp()));
    }

    private boolean inWindow(double timestamp) {
        return now - timestamp <= WINDOW_SECS;
    }

    /**
     * Forgets what was seen, and every picture taken until now. Call after {@link #update}, when the
     * robot's heading was set, or while the cameras can not be trusted.
     */
    void startOver() {
        samples.clear();
        startedOverSecs = now;
    }

    /** The driver may have set the heading: it stays, whatever the cameras see. */
    void driverSetHeading() {
        state = State.DONE;
    }

    /** Takes the robot yaw from one solve of two or more tags, and the robot's heading back then. */
    void addSample(double timestamp, double visionYawRad, double robotYawRad) {
        double taken = Math.min(timestamp, now); // what is here was taken, whatever the camera's clock says
        if (isWaiting()
                && inWindow(taken)
                && taken > startedOverSecs
                && timestamp - now <= CLOCK_AHEAD_SECS) {
            samples.add(new Sample(taken, MathUtil.angleModulus(visionYawRad - robotYawRad)));
        }
    }

    private boolean isWaiting() {
        return state == State.BEFORE_MATCH || state == State.WATCHING;
    }

    private int moments() {
        int moments = 0;
        double last = Double.NEGATIVE_INFINITY;
        for (double time : samples.stream().mapToDouble(Sample::timestamp).sorted().toArray()) {
            if (time - last >= SAME_MOMENT_SECS) {
                moments++;
                last = time;
            }
        }
        return moments;
    }

    /** Call once the heading was really turned: after a restart it happens only once. */
    void corrected() {
        startOver();
        state = state == State.WATCHING ? State.DONE : state;
    }

    /** How far to turn the robot's heading, radians. Empty when it must stay. */
    OptionalDouble correction() {
        if (!isWaiting() || moments() < MIN_SAMPLES) {
            return OptionalDouble.empty();
        }
        double first = samples.stream().mapToDouble(Sample::timestamp).min().orElseThrow();
        double last = samples.stream().mapToDouble(Sample::timestamp).max().orElseThrow();
        if (last - first < MIN_SPAN_SECS) {
            return OptionalDouble.empty();
        }
        // Measured from one of them, so that errors around 180 degrees do not split into two groups.
        double reference = samples.get(0).errorRad();
        double[] offsets =
                samples.stream()
                        .mapToDouble(sample -> MathUtil.angleModulus(sample.errorRad() - reference))
                        .sorted()
                        .toArray();
        double middle = offsets[offsets.length / 2];
        // Written so that a solve that is not a real number refuses the correction too.
        if (!(middle - offsets[0] <= MAX_SPREAD_RAD
                && offsets[offsets.length - 1] - middle <= MAX_SPREAD_RAD)) {
            return OptionalDouble.empty();
        }
        double off = MathUtil.angleModulus(reference + middle);
        return state == State.BEFORE_MATCH && Math.abs(off) <= RIGHT_WITHIN_RAD
                ? OptionalDouble.empty()
                : OptionalDouble.of(off);
    }
}
