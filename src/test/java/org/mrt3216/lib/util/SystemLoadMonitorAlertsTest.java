// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.IOException;
import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.simulation.AlertSim;
import org.wpilib.util.Alert;

/**
 * From the readings to the dashboard: what the monitor counts in each one-second window, what it
 * reads from the two {@code /proc} files, and which alert that turns on and off again.
 */
class SystemLoadMonitorAlertsTest {
    private static final long MS = 1_000_000L;
    private static final double NEVER = Double.POSITIVE_INFINITY;

    /** No hold times, so every window shows its own verdict: 90 % CPU, 0.5 overruns, 100 ms, 60 MB. */
    private static final SystemLoadRules.Config AT_ONCE =
            new SystemLoadRules.Config(90.0, 0.0, 0.5, 0.0, 100.0, 0.5, NEVER, 0.0, 60.0, 0.0);

    @TempDir private Path proc;
    private SystemLoadMonitor monitor;
    private long now = 5 * MS;

    private void start(SystemLoadRules.Config config) {
        monitor = new SystemLoadMonitor(config, proc.resolve("stat"), proc.resolve("meminfo"));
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

    /** CPU time since the machine started, in the kernel's order: user nice system idle iowait. */
    private void cpu(long busy, long idle) throws IOException {
        Files.writeString(
                proc.resolve("stat"), "cpu  " + busy + " 0 0 " + idle + " 0 0 0 0 0 0\ncpu0 9 9 9 9 9\n");
    }

    private void availableMb(long mb) throws IOException {
        Files.writeString(
                proc.resolve("meminfo"), "MemTotal: 999999999 kB\nMemAvailable: " + mb * 1024 + " kB\n");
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
    void turnTheAlertsOff() throws IOException {
        Files.deleteIfExists(proc.resolve("stat"));
        Files.deleteIfExists(proc.resolve("meminfo"));
        start(AT_ONCE);
        calmWindow();
        assertEquals(List.of(), alertsOn());
    }

    @Test
    void highCpuIsMeasuredFromOneWindowToTheNext() throws IOException {
        cpu(1000, 1000);
        start(AT_ONCE);
        cpu(1095, 1005); // 95 of the last 100 ticks were busy
        calmWindow();
        assertEquals(List.of("Robot/HighCpu"), alertsOn());

        cpu(1100, 1100); // 5 of the last 100
        calmWindow();
        assertEquals(List.of(), alertsOn());

        cpu(1190, 1110); // 90 of the last 100, but 90 of 200 since the start
        calmWindow();
        assertEquals(List.of("Robot/HighCpu"), alertsOn());
    }

    @Test
    void lowMemoryTurnsItsOwnAlertOnAndOff() throws IOException {
        availableMb(61);
        start(AT_ONCE);
        calmWindow();
        assertEquals(List.of(), alertsOn());
        availableMb(60);
        loops(49, 20, true);
        assertEquals(List.of(), alertsOn(), "the files are read once a second, not every loop");
        loops(1, 20, true);
        assertEquals(List.of("Robot/LowMemory"), alertsOn());
        availableMb(500);
        calmWindow();
        assertEquals(List.of(), alertsOn());
    }

    @Test
    void filesThatMakeNoSenseAreLikeNoFiles() throws IOException {
        Files.writeString(proc.resolve("stat"), "cpu  busy busy busy busy busy\n");
        Files.writeString(proc.resolve("meminfo"), "MemAvailable: lots kB\n");
        start(AT_ONCE);
        calmWindow();
        assertEquals(List.of(), alertsOn());

        Files.writeString(proc.resolve("stat"), "cpu  1 2\n");
        Files.writeString(proc.resolve("meminfo"), "MemAvailable:\n");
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

    private static long gcMillis() {
        return ManagementFactory.getGarbageCollectorMXBeans().stream()
                .mapToLong(GarbageCollectorMXBean::getCollectionTime)
                .sum();
    }

    /** Keeps the garbage from being optimized away. */
    private static volatile byte[] garbage;

    /** Makes garbage until the JVM's own clock for collecting it has moved. */
    private static void collectGarbage() {
        long before = gcMillis();
        long deadline = System.nanoTime() + 60_000 * MS;
        while (gcMillis() == before) {
            if (System.nanoTime() > deadline) {
                fail("this JVM does not report its garbage collection time");
            }
            for (int i = 0; i < 1000; i++) {
                garbage = new byte[100_000];
            }
        }
    }

    @Test
    void garbageCollectionCountsPerSecondOfTheWindowItRanIn() {
        // Any collection at all, 0.001 ms in each second, is heavy here.
        SystemLoadRules.Config anyGc =
                new SystemLoadRules.Config(NEVER, 0.0, NEVER, 0.0, NEVER, 0.0, 0.001, 0.0, 0.0, 0.0);
        collectGarbage();
        // The JVM may collect at any time; look for a window in which it did not.
        boolean quietWindow = false;
        for (int i = 0; i < 1000 && !quietWindow; i++) {
            long before = gcMillis();
            start(anyGc);
            loops(1, 1000, true);
            boolean heavy = monitor.lastStatus.heavyGc();
            quietWindow = gcMillis() == before;
            assertTrue(!quietWindow || !heavy, "collections from before the window do not count");
        }
        assertTrue(quietWindow);

        collectGarbage();
        loops(1, 1000, true);
        assertEquals(List.of("Robot/HeavyGc"), alertsOn());

        quietWindow = false;
        for (int i = 0; i < 1000 && !quietWindow; i++) {
            long before = gcMillis();
            loops(1, 1000, true);
            if (gcMillis() == before) {
                // A collection between the last window and this loop's first reading can still count.
                quietWindow = !monitor.lastStatus.heavyGc();
            }
        }
        assertTrue(quietWindow, "nor do collections from an earlier window");

        // The same time spread over a million seconds is next to nothing.
        collectGarbage();
        loops(1, 1_000_000_000L, true);
        assertFalse(monitor.lastStatus.heavyGc());
    }
}
