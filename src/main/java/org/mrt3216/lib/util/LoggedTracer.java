// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on 6328's LoggedTracer (Littleton Robotics, BSD license).
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.system.Timer;

/**
 * Logs how long each stage of the robot loop takes, as 6328 does. Call {@link #reset()} at the
 * start of {@code robotPeriodic} and {@link #record(String)} after each stage; each call logs the
 * time since the previous one under {@code LoggedTracer/<stage>MS}. A slow subsystem then shows up
 * as one line in AdvantageScope instead of a vague loop overrun.
 *
 * <p>{@code SwerveDrive} and {@code Vision} record "Drive" and "Vision" at the end of their
 * periodic. Time spent in a subsystem that does not record is counted in the next one that does,
 * so give each robot subsystem a {@code record} at the end of its periodic too.
 *
 * <p>Main robot thread only: the timing state is not thread-safe, so never call it from a
 * notifier or the odometry thread.
 *
 * <p>Uses the real (monotonic) clock on purpose: these are timings of this run, not inputs, so a
 * replay logs its own timings.
 */
public final class LoggedTracer {
    private static DoubleSupplier clock = Timer::getMonotonicTimestamp;
    private static double lastTime = Double.NaN;

    private LoggedTracer() {}

    /** Starts a new loop's timing. */
    public static void reset() {
        lastTime = clock.getAsDouble();
    }

    /**
     * Logs the milliseconds since the last {@link #reset()} or {@code record} under {@code
     * LoggedTracer/<stage>MS}, and returns it. Before the first reset it starts timing and
     * returns 0.
     */
    public static double record(String stage) {
        double now = clock.getAsDouble();
        double elapsedMs = Double.isNaN(lastTime) ? 0.0 : (now - lastTime) * 1000.0;
        lastTime = now;
        Logger.recordOutput("LoggedTracer/" + stage + "MS", elapsedMs);
        return elapsedMs;
    }

    /** For tests: replaces the clock (seconds) and clears the last time. */
    static void setClockForTest(DoubleSupplier testClock) {
        clock = testClock;
        lastTime = Double.NaN;
    }
}
