// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.simulation.AlertSim;
import org.wpilib.util.Alert;

/**
 * From the loop times to the dashboard: what the monitor counts in each one-second window, and when
 * that turns an alert on and off again.
 */
class SystemLoadMonitorAlertsTest {
    private static final long MS = 1_000_000L;

    /** No hold time, so every window shows its own verdict: half of the loops late, or 100 ms. */
    private static final SystemLoadRules.Config AT_ONCE =
            new SystemLoadRules.Config(0.5, 0.0, 100.0, 0.5);

    private SystemLoadMonitor monitor;
    private long now = 5 * MS;

    private void start(SystemLoadRules.Config config) {
        monitor = new SystemLoadMonitor(config);
        monitor.update(now, true);
    }

    private void loops(int count, long loopMs, boolean enabled) {
        for (int i = 0; i < count; i++) {
            now += loopMs * MS;
            monitor.update(now, enabled);
        }
    }

    /** One second of good loops. */
    private void calmWindow() {
        loops(50, 20, true);
    }

    private static List<String> alertsOn() {
        return Arrays.stream(AlertSim.getActive())
                .map(alert -> alert.id)
                .filter(id -> id.startsWith("Robot/") && !id.equals("Robot/LowBattery"))
                .sorted()
                .collect(Collectors.toList());
    }

    /** The alerts are shared by every monitor in the JVM. */
    @AfterEach
    void turnTheAlertsOff() {
        start(AT_ONCE);
        calmWindow();
        assertEquals(List.of(), alertsOn());
    }

    @Test
    void loopsOverThirtyMillisecondsAreOverruns() {
        start(AT_ONCE);
        loops(40, 30, true); // 30 ms is still allowed
        assertEquals(List.of(), alertsOn());
        loops(40, 31, true);
        assertEquals(List.of("Robot/LoopOverruns"), alertsOn());
        calmWindow();
        calmWindow();
        assertEquals(List.of(), alertsOn());
    }

    @Test
    void theOverrunAlertIsForTheShareOfLoopsNotTheirNumber() {
        start(AT_ONCE);
        // 1 s: 12 overruns in 32 loops, under one half.
        loops(12, 50, true);
        loops(20, 20, true);
        assertEquals(List.of(), alertsOn());
        // 1 s: 15 overruns in 28 loops, over one half.
        loops(15, 50, true);
        loops(13, 20, true);
        assertEquals(List.of("Robot/LoopOverruns"), alertsOn());
        // And the count starts over: 12 in 32 again.
        loops(12, 50, true);
        loops(20, 20, true);
        assertEquals(List.of(), alertsOn());
    }

    @Test
    void aWindowThatWasPartlyDisabledIsNotJudgedForOverruns() {
        start(AT_ONCE);
        loops(10, 50, false);
        loops(10, 50, true);
        assertFalse(monitor.lastStatus.overruns(), "disabled at first");
        loops(20, 50, true);
        assertTrue(monitor.lastStatus.overruns(), "enabled all through");
        loops(19, 50, true);
        loops(1, 50, false);
        assertFalse(monitor.lastStatus.overruns(), "disabled at the end");
        loops(1, 1000, true);
        assertFalse(monitor.lastStatus.overruns(), "its one loop began disabled");
    }

    @Test
    void aStallIsAHighAlertForItsOwnWindowOnly() {
        start(AT_ONCE);
        loops(1, 100, true);
        assertNull(monitor.lastStatus, "judged once a second");
        loops(45, 20, true);
        assertEquals(List.of("Robot/LoopStall"), alertsOn());
        assertEquals(
                Alert.Level.HIGH,
                Arrays.stream(AlertSim.getActive())
                        .filter(alert -> alert.id.equals("Robot/LoopStall"))
                        .findFirst()
                        .orElseThrow()
                        .level);
        calmWindow();
        assertEquals(List.of(), alertsOn());
    }

    /** One 200 ms stall a second is 1 late loop in 41: far under the share that counts as many. */
    @Test
    void aStallEverySecondStaysReportedThoughFewLoopsAreLate() {
        start(SystemLoadRules.Config.defaults());
        for (int second = 0; second < 10; second++) {
            loops(1, 200, true);
            loops(40, 20, true);
            assertEquals(List.of("Robot/LoopStall"), alertsOn());
        }
    }
}
