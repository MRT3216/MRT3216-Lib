// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.util.Alert;

/**
 * Tells the drive team when many robot loops are late. Call {@link #update()} once per loop. Once a
 * second it logs the share of loops over {@value #OVERRUN_MS} ms as {@code SystemLoad/OverrunShare}
 * and sets the alert from {@link SystemLoadRules}.
 */
public final class SystemLoadMonitor {
    /**
     * A loop longer than this counts as an overrun. The loop runs every 20 ms, so a healthy robot
     * measures about 20 ms plus jitter: the limit is 1.5 periods, not one.
     */
    public static final double OVERRUN_MS = 30.0;

    private static final double WINDOW_SECS = 1.0;

    private final SystemLoadRules rules;

    // Static: Alert IDs are global per JVM, so a second monitor (tests) must share them.
    private static final Alert overrunAlert =
            new Alert(
                    "Robot/LoopOverruns",
                    "Many robot loops are running long. Check LoggedTracer/ for the slow stage.",
                    Alert.Level.MEDIUM);

    private long lastLoopNanos = -1;
    private long windowStartNanos = -1;
    private int loops;
    private int overruns;
    private boolean enabledAllWindow = true;
    private boolean wasEnabled;
    SystemLoadRules.Status lastStatus;

    /** Monitors this machine. */
    public SystemLoadMonitor() {
        this(SystemLoadRules.Config.defaults());
    }

    /** @param config threshold and hold time */
    public SystemLoadMonitor(SystemLoadRules.Config config) {
        this.rules = new SystemLoadRules(config);
    }

    /** Call once per robot loop. */
    public void update() {
        if (Logger.hasReplaySource()) {
            return; // alerts reflect this machine, not the logged robot
        }
        update(System.nanoTime(), RobotState.isEnabled());
    }

    /** Package-private so tests can drive the clock and the enabled state. */
    void update(long now, boolean enabled) {
        if (windowStartNanos < 0) {
            wasEnabled = enabled;
            windowStartNanos = now;
            lastLoopNanos = now;
            return;
        }
        double loopMs = (now - lastLoopNanos) / 1e6;
        lastLoopNanos = now;
        loops++;
        if (loopMs > OVERRUN_MS) {
            overruns++;
        }
        // The interval since the last update belongs to the state it started in.
        boolean intervalEnabled = wasEnabled;
        wasEnabled = enabled;
        enabledAllWindow &= intervalEnabled && enabled;

        double windowSecs = (now - windowStartNanos) / 1e9;
        if (windowSecs < WINDOW_SECS) {
            return;
        }
        double overrunShare = loops == 0 ? 0.0 : (double) overruns / loops;

        Logger.recordOutput("SystemLoad/OverrunShare", overrunShare);

        SystemLoadRules.Status status =
                rules.update(now / 1e9, enabledAllWindow, overrunShare);
        lastStatus = status;
        overrunAlert.set(status.overruns());

        windowStartNanos = now;
        loops = 0;
        overruns = 0;
        enabledAllWindow = true;
    }
}
