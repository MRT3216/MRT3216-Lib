// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

/**
 * The threshold rule behind {@link SystemLoadMonitor}, kept pure (no hardware, no logging) so it
 * can be unit tested. Call {@link #update} once per measuring window with that window's numbers.
 *
 * <p>The overrun alert turns on only after its condition has held for the hold time, and turns off
 * as soon as it clears. It counts only while the robot was enabled for the whole window (disabled
 * start-up is slow and harmless).
 */
public final class SystemLoadRules {
    /**
     * Threshold and hold time.
     *
     * @param overrunShare share of loops (0 to 1) over the overrun limit that counts as high
     * @param overrunHoldSecs high overrun share must hold this long
     */
    public record Config(
            double overrunShare,
            double overrunHoldSecs) {
        /** Starting values: tune them once Testy runs on SystemCore. */
        public static Config defaults() {
            return new Config(0.2, 5.0);
        }
    }

    /** Whether the alert should be on. */
    public record Status(boolean overruns) {}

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

    /** @param config the threshold and hold time */
    public SystemLoadRules(Config config) {
        this.config = config;
    }

    /**
     * Evaluates one measuring window.
     *
     * @param now time in seconds (any steady clock)
     * @param enabled whether the robot was enabled for the whole window
     * @param overrunShare share of loops over the overrun limit (0 to 1)
     * @return whether the alert should be on
     */
    public Status update(double now, boolean enabled, double overrunShare) {
        return new Status(
                overrun.update(
                        enabled && overrunShare >= config.overrunShare(),
                        now,
                        config.overrunHoldSecs()));
    }
}
