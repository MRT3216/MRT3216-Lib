// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Threshold and hold-time rules, plus the /proc parsers, with no hardware. */
class SystemLoadRulesTest {
    private static final double NAN = Double.NaN;

    private final SystemLoadRules rules = new SystemLoadRules(SystemLoadRules.Config.defaults());

    private SystemLoadRules.Status calm(double t) {
        return rules.update(t, true, 40, 0.0, 10, 0, 500);
    }

    @Test
    void calmRobotHasNoAlerts() {
        for (int t = 0; t < 20; t++) {
            SystemLoadRules.Status s = calm(t);
            assertFalse(s.highCpu() || s.overruns() || s.stall() || s.heavyGc() || s.lowMemory());
        }
    }

    @Test
    void highCpuNeedsToHoldThenClears() {
        assertFalse(rules.update(0, true, 95, 0, 10, 0, 500).highCpu());
        assertFalse(rules.update(4, true, 95, 0, 10, 0, 500).highCpu());
        assertTrue(rules.update(5, true, 95, 0, 10, 0, 500).highCpu());
        assertFalse(rules.update(6, true, 40, 0, 10, 0, 500).highCpu());
    }

    @Test
    void aDipRestartsTheHold() {
        rules.update(0, true, 95, 0, 10, 0, 500);
        rules.update(3, true, 40, 0, 10, 0, 500);
        assertFalse(rules.update(6, true, 95, 0, 10, 0, 500).highCpu());
        assertTrue(rules.update(11, true, 95, 0, 10, 0, 500).highCpu());
    }

    @Test
    void overrunShareNeedsToHold() {
        assertFalse(rules.update(0, true, 40, 0.5, 30, 0, 500).overruns());
        assertTrue(rules.update(5, true, 40, 0.5, 30, 0, 500).overruns());
    }

    @Test
    void cpuAndOverrunsAreIgnoredWhileDisabled() {
        rules.update(0, false, 99, 0.9, 30, 0, 500);
        SystemLoadRules.Status s = rules.update(10, false, 99, 0.9, 30, 0, 500);
        assertFalse(s.highCpu());
        assertFalse(s.overruns());
    }

    @Test
    void stallLatchesThenReleases() {
        assertTrue(rules.update(10, true, 40, 0.01, 250, 0, 500).stall());
        assertTrue(calm(12).stall());
        assertFalse(calm(15.1).stall());
    }

    @Test
    void noEnabledLoopMeansNoStall() {
        // The monitor passes 0 when no loop in the window ran enabled.
        assertFalse(rules.update(0, false, 40, 0.01, 0, 0, 500).stall());
    }

    @Test
    void stallRightAfterEnablingCountsEvenIfTheWindowBeganDisabled() {
        // enabled flag is false (window crossed the enable edge) but an enabled loop stalled
        assertTrue(rules.update(0, false, 40, 0.01, 250, 0, 500).stall());
    }

    @Test
    void heavyGcOnlyWhileEnabled() {
        rules.update(0, false, 40, 0, 10, 500, 500);
        assertFalse(rules.update(10, false, 40, 0, 10, 500, 500).heavyGc());
        rules.update(20, true, 40, 0, 10, 500, 500);
        assertTrue(rules.update(23, true, 40, 0, 10, 500, 500).heavyGc());
    }

    @Test
    void lowMemoryNeedsToHold() {
        assertFalse(rules.update(0, true, 40, 0, 10, 0, 50).lowMemory());
        assertTrue(rules.update(5, true, 40, 0, 10, 0, 50).lowMemory());
    }

    @Test
    void unknownCpuAndMemoryStayQuiet() {
        for (int t = 0; t < 30; t++) {
            SystemLoadRules.Status s = rules.update(t, true, NAN, 0, 10, 0, NAN);
            assertFalse(s.highCpu());
            assertFalse(s.lowMemory());
        }
    }

    @Test
    void parsesProcStatAndComputesCpuPercent() {
        long[] a = SystemLoadMonitor.parseCpuStat("cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 1 1 1 1\n");
        long[] b = SystemLoadMonitor.parseCpuStat("cpu  200 0 200 750 150 0 0 0 0 0\n");
        assertEquals(1000, a[0]);
        assertEquals(800, a[1]);
        // 300 jiffies passed, 100 of them idle (50 idle + 50 iowait)
        assertEquals(200.0 / 3.0, SystemLoadMonitor.cpuPercent(a, b), 1e-9);
    }

    @Test
    void cpuPercentIsUnknownWithoutTwoReadings() {
        assertTrue(Double.isNaN(SystemLoadMonitor.cpuPercent(null, new long[] {1, 1})));
        assertTrue(Double.isNaN(SystemLoadMonitor.cpuPercent(new long[] {1, 1}, new long[] {1, 1})));
        assertNull(SystemLoadMonitor.parseCpuStat("garbage"));
        assertNotNull(SystemLoadMonitor.parseCpuStat("cpu 1 2 3 4 5"));
    }

    @Test
    void parsesMemAvailable() {
        String text = "MemTotal:  4096000 kB\nMemAvailable:  204800 kB\n";
        assertEquals(200.0, SystemLoadMonitor.parseMemAvailableMb(text), 1e-9);
        assertTrue(Double.isNaN(SystemLoadMonitor.parseMemAvailableMb("MemTotal: 1 kB\n")));
    }
}
