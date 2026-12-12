// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

/**
 * The threshold rules behind {@link SystemLoadMonitor}, kept pure (no hardware, no logging) so they
 * can be unit tested. Call {@link #update} once per measuring window with that window's numbers.
 *
 * <p>Sustained alerts (CPU, overruns, GC, memory) turn on only after their condition has held for
 * the hold time, and turn off as soon as it clears. CPU, overrun and GC alerts count only while the
 * robot was enabled for the whole window (disabled start-up is slow and harmless). The stall alert turns on at once for a single
 * long loop while enabled and stays latched for a few seconds so the drive team can see it. A
 * {@code NaN} CPU or memory value (no {@code /proc}, as in simulation) never raises its alert.
 */
public final class SystemLoadRules {
    /**
     * Thresholds and hold times.
     *
     * @param cpuPercent CPU use at or above this counts as high
     * @param cpuHoldSecs high CPU must hold this long
     * @param overrunShare share of loops (0 to 1) over the overrun limit that counts as high
     * @param overrunHoldSecs high overrun share must hold this long
     * @param stallMs a single loop at or above this while enabled is a stall
     * @param stallLatchSecs how long a stall alert stays on
     * @param gcMsPerSec garbage-collection time per second at or above this counts as heavy
     * @param gcHoldSecs heavy GC must hold this long
     * @param lowMemoryMb available memory at or below this counts as low
     * @param lowMemoryHoldSecs low memory must hold this long
     */
    public record Config(
            double cpuPercent,
            double cpuHoldSecs,
            double overrunShare,
            double overrunHoldSecs,
            double stallMs,
            double stallLatchSecs,
            double gcMsPerSec,
            double gcHoldSecs,
            double lowMemoryMb,
            double lowMemoryHoldSecs) {
        /** Starting values: tune them once Testy runs on SystemCore. */
        public static Config defaults() {
            return new Config(85.0, 5.0, 0.2, 5.0, 100.0, 5.0, 100.0, 3.0, 100.0, 5.0);
        }
    }

    /** Which alerts should be on. */
    public record Status(
            boolean highCpu, boolean overruns, boolean stall, boolean heavyGc, boolean lowMemory) {}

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
    private final Hold cpu = new Hold();
    private final Hold overrun = new Hold();
    private final Hold gc = new Hold();
    private final Hold memory = new Hold();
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
     * @param cpuPercent CPU use in percent, or NaN when unknown
     * @param overrunShare share of loops over the overrun limit (0 to 1)
     * @param longestEnabledLoopMs the longest loop in the window that ran while enabled (0 if
     *     none), so a stall right after enabling counts even if the window began disabled
     * @param gcMsPerSec garbage-collection time per second
     * @param availableMemoryMb available memory, or NaN when unknown
     * @return which alerts should be on
     */
    public Status update(
            double now,
            boolean enabled,
            double cpuPercent,
            double overrunShare,
            double longestEnabledLoopMs,
            double gcMsPerSec,
            double availableMemoryMb) {
        if (longestEnabledLoopMs >= config.stallMs()) {
            stallUntil = now + config.stallLatchSecs();
        }
        return new Status(
                cpu.update(enabled && cpuPercent >= config.cpuPercent(), now, config.cpuHoldSecs()),
                overrun.update(
                        enabled && overrunShare >= config.overrunShare(),
                        now,
                        config.overrunHoldSecs()),
                now < stallUntil,
                gc.update(enabled && gcMsPerSec >= config.gcMsPerSec(), now, config.gcHoldSecs()),
                memory.update(
                        availableMemoryMb <= config.lowMemoryMb(), now, config.lowMemoryHoldSecs()));
    }
}
