// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

/**
 * The threshold rules behind {@link SystemLoadMonitor}, kept pure (no hardware, no logging) so they
 * can be unit tested. Call {@link #update} once per measuring window with that window's numbers.
 *
 * <p>The overrun alert turns on only after its condition has held for the hold time, and turns off
 * as soon as it clears. It counts only while the robot was enabled for the whole window (disabled
 * start-up is slow and harmless). The stall alert turns on for a single long loop while enabled,
 * with no hold time but only when the window with that loop closes (up to {@link
 * SystemLoadMonitor}'s one second later), and stays latched for a few seconds so the drive team can see it.
 */
public final class SystemLoadRules {
    /**
     * Thresholds and hold times.
     *
     * @param overrunShare share of loops (0 to 1) over the overrun limit that counts as high
     * @param overrunHoldSecs high overrun share must hold this long
     * @param stallMs a single loop at or above this while enabled is a stall
     * @param stallLatchSecs how long a stall alert stays on
     */
    public record Config(
            double overrunShare,
            double overrunHoldSecs,
            double stallMs,
            double stallLatchSecs) {
        /** Starting values: tune them once Testy runs on SystemCore. */
        public static Config defaults() {
            return new Config(0.2, 5.0, 100.0, 5.0);
        }
    }

    /** Which alerts should be on. */
    public record Status(boolean overruns, boolean stall) {}

    /** Tracks how long a condition has held. */
    private static final class Hold {
        private double since = Double.NaN;

        boolean update(boolean condition, double now, double holdSecs) {
            if (!condition) {
                since = Double.NaN;
                return false;
            }
            if (Double.isNaN(since)) {
                since = now;
            }
            return now - since >= holdSecs;
        }
    }

    private final Config config;
    private final Hold overrun = new Hold();
    private double stallUntil = Double.NEGATIVE_INFINITY;

    /** @param config the thresholds */
    public SystemLoadRules(Config config) {
        this.config = config;
    }

    /**
     * Evaluates one measuring window.
     *
     * @param now time in seconds (any steady clock)
     * @param enabled whether the robot was enabled for the whole window
     * @param overrunShare share of loops over the overrun limit (0 to 1)
     * @param longestEnabledLoopMs the longest loop in the window that ran while enabled (0 if
     *     none), so a stall right after enabling counts even if the window began disabled
     * @return which alerts should be on
     */
    public Status update(
            double now, boolean enabled, double overrunShare, double longestEnabledLoopMs) {
        if (longestEnabledLoopMs >= config.stallMs()) {
            stallUntil = now + config.stallLatchSecs();
        }
        return new Status(
                overrun.update(
                        enabled && overrunShare >= config.overrunShare(),
                        now,
                        config.overrunHoldSecs()),
                now < stallUntil);
    }
}
