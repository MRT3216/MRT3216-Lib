// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.OptionalDouble;
import org.wpilib.math.util.MathUtil;

/**
 * How far off the robot's heading is, once steady solves of two or more tags agree about it.
 *
 * <p>It takes solves from {@link #MIN_SAMPLES} different moments within {@link #WINDOW_SECS}, spread
 * over {@link #MIN_SPAN_SECS}, that all agree with each other. Solves of the same moment count once: a
 * bad one is bad for all of them. A picture counts from when it was taken, however late it arrives: not
 * when it is older than the window, nor when it was taken before the views last started over.
 *
 * <p>Pure: fed logged values, no clock or hardware, so it is unit tested and replays exactly.
 */
final class AgreedHeading {
    static final double WINDOW_SECS = 1.0;
    static final double MIN_SPAN_SECS = 0.5;
    static final int MIN_SAMPLES = 10;
    /** Frames closer together than this are of the same moment. */
    static final double SAME_MOMENT_SECS = 0.015;
    /** Farthest any solve may be from the middle one. */
    static final double MAX_SPREAD_RAD = Math.toRadians(2.0);

    /** A camera clock may be ahead by this much; a picture from later than that is an error. */
    static final double CLOCK_AHEAD_SECS = 0.02;

    private record Sample(double timestamp, double errorRad) {}

    private final List<Sample> samples = new ArrayList<>();
    private double now = Double.NaN;
    /** Pictures taken until then do not count. */
    private double startedOverSecs = Double.NEGATIVE_INFINITY;

    /** Call once per loop, before {@link #addSample}. */
    void update(double now) {
        this.now = now;
        samples.removeIf(sample -> !inWindow(sample.timestamp()));
    }

    private boolean inWindow(double timestamp) {
        return now - timestamp <= WINDOW_SECS;
    }

    /** Forgets what was seen, and every picture taken until now. Call after {@link #update}. */
    void startOver() {
        samples.clear();
        startedOverSecs = now;
    }

    /** Takes the robot yaw from one solve of two or more tags, and the robot's heading back then. */
    void addSample(double timestamp, double visionYawRad, double robotYawRad) {
        double taken = Math.min(timestamp, now); // what is here was taken, whatever the camera's clock says
        if (inWindow(taken) && taken > startedOverSecs && timestamp - now <= CLOCK_AHEAD_SECS) {
            samples.add(new Sample(taken, MathUtil.angleModulus(visionYawRad - robotYawRad)));
        }
    }

    /** When the newest picture that counts was taken. */
    double newestSecs() {
        return samples.stream().mapToDouble(Sample::timestamp).max().orElse(Double.NaN);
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

    /** Whether each solve in the window is at most this far from the given correction. */
    boolean allWithin(double correctionRad, double limitRad) {
        // Written so that a solve that is not a real number is not.
        return samples.stream()
                .allMatch(
                        sample -> Math.abs(MathUtil.angleModulus(sample.errorRad() - correctionRad)) <= limitRad);
    }

    /** How far to turn the robot's heading, radians. Empty while the solves are too few or disagree. */
    OptionalDouble correction() {
        if (moments() < MIN_SAMPLES) {
            return OptionalDouble.empty();
        }
        double first = samples.stream().mapToDouble(Sample::timestamp).min().orElseThrow();
        if (newestSecs() - first < MIN_SPAN_SECS) {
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
        return OptionalDouble.of(MathUtil.angleModulus(reference + middle));
    }
}
