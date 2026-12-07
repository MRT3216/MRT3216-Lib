// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.OptionalDouble;

/**
 * A short history of a rate (for example the robot's yaw rate), one sample per loop, that answers
 * "what was the largest magnitude between two past times?". Each sample's value holds until the
 * next sample, so a window that starts between two samples also counts the one just before it.
 *
 * <p>Pure: the caller passes the timestamps (from logged inputs and the robot clock), so a log
 * replays exactly.
 */
public final class RateHistory {
    private record Sample(double timestamp, double value) {}

    private final double retentionSecs;
    private final ArrayDeque<Sample> samples = new ArrayDeque<>();

    /** @param retentionSecs how far back to keep samples; longer than any window you will ask for */
    public RateHistory(double retentionSecs) {
        this.retentionSecs = retentionSecs;
    }

    /**
     * Adds a sample. A timestamp older than the newest sample (a clock reset) clears the history
     * first.
     */
    public void add(double timestamp, double value) {
        if (!samples.isEmpty() && timestamp < samples.peekLast().timestamp()) {
            samples.clear();
        }
        samples.addLast(new Sample(timestamp, value));
        // Keep one sample older than the retention window: its value holds into the window.
        while (samples.size() > 1) {
            Iterator<Sample> it = samples.iterator();
            it.next();
            if (it.next().timestamp() <= timestamp - retentionSecs) {
                samples.removeFirst();
            } else {
                break;
            }
        }
    }

    /**
     * The largest |value| in effect at any time from {@code start} to {@code end}: every sample
     * taken in that span plus the last one taken before it. Empty when no sample is at or before
     * {@code end}.
     */
    public OptionalDouble maxAbsBetween(double start, double end) {
        double max = Double.NEGATIVE_INFINITY;
        Sample before = null;
        for (Sample sample : samples) {
            if (sample.timestamp() > end) {
                break;
            }
            if (sample.timestamp() < start) {
                before = sample;
            } else {
                max = Math.max(max, Math.abs(sample.value()));
            }
        }
        if (before != null) {
            max = Math.max(max, Math.abs(before.value()));
        }
        return Double.isInfinite(max) ? OptionalDouble.empty() : OptionalDouble.of(max);
    }

    /** Number of samples held, for tests and logs. */
    public int size() {
        return samples.size();
    }
}
