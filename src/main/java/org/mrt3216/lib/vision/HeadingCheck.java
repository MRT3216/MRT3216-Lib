// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.ArrayDeque;
import java.util.Deque;
import org.wpilib.math.util.MathUtil;

/**
 * Watches whether the robot's heading agrees with the heading that multi-tag vision solves.
 *
 * <p>Vision never moves the heading (the gyro owns it), so if the robot boots facing the wrong way
 * or the driver never resets it, nothing else notices: field-relative driving is rotated and every
 * single-tag pose is rejected as a heading mismatch. A multi-tag solve gives a heading that does not
 * depend on the gyro, so comparing the two catches that.
 *
 * <p>Keeps the yaw errors from the last {@link #windowSecs} seconds and reports a mismatch when at
 * least {@link #minSamples} of them have a median above the limit. The median ignores the odd bad
 * solve. With too few of them it keeps the last median: a wrong heading does not become right because
 * no tags are in view. Only enough new solves or {@link #clear} end it, so the owner has to clear it
 * whenever the heading was set.
 *
 * <p>Pure math with no clock, so it is unit tested and replays exactly.
 */
public final class HeadingCheck {
    /** Sums this close are equal: they only differ by rounding. */
    private static final double SAME_SUM_RAD = 1e-9;

    private record Sample(double timestamp, double errorRad) {}

    private final double windowSecs;
    private final int minSamples;
    private final Deque<Sample> samples = new ArrayDeque<>();
    /** Solves up to this time are not counted: the heading was set since. */
    private double clearedAtSecs = Double.NEGATIVE_INFINITY;
    /** The median when there were last enough samples, NaN before that. */
    private double lastMedianRad = Double.NaN;
    /** The median of {@link #samples} once it was asked for, NaN when they changed since. */
    private double windowMedianRad = Double.NaN;

    /**
     * @param windowSecs how far back to look, seconds
     * @param minSamples fewest samples in the window before any verdict is given
     */
    public HeadingCheck(double windowSecs, int minSamples) {
        this.windowSecs = windowSecs;
        this.minSamples = minSamples;
    }

    /** A check over the last 1 s that needs at least 5 multi-tag solves. */
    public static HeadingCheck defaults() {
        return new HeadingCheck(1.0, 5);
    }

    /**
     * Records one multi-tag solve.
     *
     * @param timestamp capture time of the solve, seconds
     * @param visionYawRad robot yaw from the multi-tag solve
     * @param robotYawRad robot heading at that same time, from the pose estimator
     */
    public void addSample(double timestamp, double visionYawRad, double robotYawRad) {
        double errorRad = MathUtil.angleModulus(visionYawRad - robotYawRad);
        // One without a time would never age out. One from before clear() still arrives after it: nobody
        // knows the new heading back then, so the turn since would look like an error.
        if (Double.isFinite(errorRad) && Double.isFinite(timestamp) && timestamp > clearedAtSecs) {
            samples.addLast(new Sample(timestamp, errorRad));
            windowMedianRad = Double.NaN;
        }
    }

    /** Drops samples older than the window. Call once per loop before reading. */
    public void update(double now) {
        // Cameras report in their own order, so samples are not sorted by time: check them all.
        if (samples.removeIf(sample -> now - sample.timestamp() > windowSecs)) {
            windowMedianRad = Double.NaN;
        }
        lastMedianRad = medianErrorRad();
    }

    /**
     * Forgets every sample and the last median, when the robot's heading was changed: they say how far
     * off it was. Solves captured up to now are not counted either when they arrive later.
     *
     * @param now the current time, seconds
     */
    public void clear(double now) {
        clearedAtSecs = now;
        samples.clear();
        lastMedianRad = Double.NaN;
    }

    /** Forgets the median of earlier samples when there are too few now: no verdict then. */
    void forgetOldMedian() {
        lastMedianRad = windowMedianRad();
    }

    /** Number of samples in the window. */
    public int sampleCount() {
        return samples.size();
    }

    /**
     * Median signed yaw error (vision minus robot) over the window, radians. With too few samples, the
     * one from when there were last enough, or NaN if there never were since the last {@link #clear}.
     */
    public double medianErrorRad() {
        double median = windowMedianRad();
        return Double.isNaN(median) ? lastMedianRad : median;
    }

    /** NaN with too few samples. */
    private double windowMedianRad() {
        if (samples.size() < minSamples) {
            return Double.NaN;
        }
        if (Double.isNaN(windowMedianRad)) {
            windowMedianRad = findMedianRad();
        }
        return windowMedianRad;
    }

    /**
     * The error with the smallest sum of distances to all of them. On a line that is the median. On a
     * circle it needs no place to cut it open: sorted from -180 to 180, errors of 179 and -179 would
     * have a median of 0. It is always one of the errors, so it is within a limit only if a solve is.
     * With two as good, as with every even number, it is the one further from zero.
     *
     * <p>Compares each with each: 40,000 pairs for four cameras at 50 frames a second.
     */
    private double findMedianRad() {
        double[] errors = samples.stream().mapToDouble(Sample::errorRad).toArray();
        double median = Double.NaN;
        double smallestSum = Double.POSITIVE_INFINITY;
        for (double candidate : errors) {
            double sum = 0.0;
            for (double error : errors) {
                double apart = Math.abs(candidate - error);
                sum += Math.min(apart, 2.0 * Math.PI - apart);
            }
            boolean same = Math.abs(sum - smallestSum) <= SAME_SUM_RAD;
            if (same ? Math.abs(candidate) > Math.abs(median) : sum < smallestSum) {
                median = candidate;
                smallestSum = sum;
            }
        }
        return median;
    }

    /**
     * Capture time of the newest solve within the limit, while the median is too; negative infinity
     * when there are too few samples or their median is beyond it.
     */
    double newestAgreementSecs(double limitRad) {
        if (!(Math.abs(windowMedianRad()) <= limitRad)) {
            return Double.NEGATIVE_INFINITY;
        }
        return samples.stream()
                .filter(sample -> Math.abs(sample.errorRad()) <= limitRad)
                .mapToDouble(Sample::timestamp)
                .max()
                .orElse(Double.NEGATIVE_INFINITY);
    }

    /** True when {@link #medianErrorRad} is beyond the limit, also while there are too few samples. */
    public boolean isMismatched(double limitRad) {
        double median = medianErrorRad();
        return !Double.isNaN(median) && Math.abs(median) > limitRad;
    }
}
