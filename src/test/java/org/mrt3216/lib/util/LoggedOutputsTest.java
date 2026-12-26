// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.NetworkTableInstance;

/** What the match summary, the load monitor, the tracer and the tunable numbers put in the log. */
class LoggedOutputsTest {
    @Test
    void theOutputsReachTheLogWithTheirOwnValues(@TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(LogProcess.class, directory, Map.of());
    }

    static final class LogProcess {
        private LogProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(LogProcess::check);
        }

        private static void check() throws Exception {
            Logger.setTunablePrefix(""); // as MrtRobot does, so the names start with /Tuning
            LogCapture log = LogCapture.startLogger();
            matchSummary(log);
            systemLoad(log);
            tracer(log);
            tunables(log);
        }
    }

    private static void matchSummary(LogCapture log) {
        MatchSummary summary = new MatchSummary(0.03);
        log.loop(() -> summary.periodic(10.0));
        assertEquals(0.0, log.number("RealOutputs/Summary/MinBatteryVolts"), "no reading yet");

        summary.recordBattery(11.5);
        summary.recordBrownedOut(true);
        for (double loopSecs : new double[] {0.04, 0.06}) {
            summary.recordLoopPeriod(loopSecs);
        }
        for (int i = 0; i < 3; i++) {
            summary.recordConnection("a", true);
            summary.recordConnection("a", false);
        }
        summary.recordConnection("b", true);
        summary.recordConnection("b", false);
        for (int i = 0; i < 5; i++) {
            summary.recordAlert("c", true);
            summary.recordAlert("c", false);
        }
        log.loop(() -> summary.periodic(10.9));
        assertEquals(0, log.integer("RealOutputs/Summary/Brownouts"), "logged once a second");
        log.loop(() -> summary.periodic(11.0));
        assertEquals(11.5, log.number("RealOutputs/Summary/MinBatteryVolts"));
        assertEquals(1, log.integer("RealOutputs/Summary/Brownouts"));
        assertEquals(2, log.integer("RealOutputs/Summary/LoopOverruns"));
        assertEquals(0.06, log.number("RealOutputs/Summary/WorstLoopSecs"));
        assertEquals(4, log.integer("RealOutputs/Summary/CanDisconnects"));
        assertEquals(5, log.integer("RealOutputs/Summary/AlertsRaised"));
        assertEquals(summary.toJson(), log.text("RealOutputs/Summary/Json"));

        // The second is counted from the last time it was logged, and a new match logs at once.
        summary.recordBrownedOut(false);
        summary.recordBrownedOut(true);
        log.loop(() -> summary.periodic(11.5));
        assertEquals(1, log.integer("RealOutputs/Summary/Brownouts"));
        summary.startMatch("next");
        log.loop(() -> summary.periodic(11.6));
        assertEquals(0, log.integer("RealOutputs/Summary/Brownouts"));
    }

    private static void systemLoad(LogCapture log) throws Exception {
        long ms = 1_000_000L;
        Path stat = Path.of("stat");
        Path meminfo = Path.of("meminfo");
        Files.writeString(stat, "cpu  100 0 0 100 0\n");
        Files.writeString(meminfo, "MemAvailable: 204800 kB\n");
        SystemLoadMonitor monitor =
                new SystemLoadMonitor(SystemLoadRules.Config.defaults(), stat, meminfo);
        monitor.update(0, false);
        Files.writeString(stat, "cpu  130 0 0 170 0\n");
        // Four loops in a second, one of them longer than 30 ms.
        for (long t : new long[] {20, 40, 60}) {
            monitor.update(t * ms, false);
        }
        log.loop(() -> monitor.update(1060 * ms, false));
        assertEquals(30.0, log.number("RealOutputs/SystemLoad/CpuPercent"), 1e-9);
        assertEquals(0.25, log.number("RealOutputs/SystemLoad/OverrunShare"), 1e-9);
        assertEquals(1000.0, log.number("RealOutputs/SystemLoad/LongestLoopMS"), 1e-9);
        assertEquals(200.0, log.number("RealOutputs/SystemLoad/AvailableMemoryMB"), 1e-9);
        assertTrue(log.number("RealOutputs/SystemLoad/GcMsPerSec") >= 0.0);

        // Off the robot there are no such files. The longest loop is this window's own.
        Files.delete(stat);
        Files.delete(meminfo);
        for (long t = 1080; t < 2060; t += 20) {
            monitor.update(t * ms, false);
        }
        log.loop(() -> monitor.update(2060 * ms, false));
        assertEquals(-1.0, log.number("RealOutputs/SystemLoad/CpuPercent"));
        assertEquals(-1.0, log.number("RealOutputs/SystemLoad/AvailableMemoryMB"));
        assertEquals(20.0, log.number("RealOutputs/SystemLoad/LongestLoopMS"), 1e-9);
        assertEquals(0.0, log.number("RealOutputs/SystemLoad/OverrunShare"), 1e-9);
    }

    private static void tracer(LogCapture log) {
        double[] time = {1.0};
        LoggedTracer.setClockForTest(() -> time[0]);
        LoggedTracer.reset();
        time[0] = 1.004;
        log.loop(() -> LoggedTracer.record("Drive"));
        assertEquals(4.0, log.number("RealOutputs/LoggedTracer/DriveMS"), 1e-9);
    }

    private static void tunables(LogCapture log) {
        LoggedTunableNumber.setTuningMode(false);
        LoggedTunableNumber fixed = new LoggedTunableNumber("Test/Fixed", 4.0);
        LoggedTunableNumber.setTuningMode(true);
        assertTrue(LoggedTunableNumber.isTuningMode());
        LoggedTunableNumber kP = new LoggedTunableNumber("Test/kP", 1.5);
        LoggedTunableNumber kD = new LoggedTunableNumber("Test/kD", 0.5);
        assertEquals(1.5, kP.get(), "the default, until somebody changes it");
        List<double[]> applied = new ArrayList<>();
        Runnable apply = () -> LoggedTunableNumber.ifChanged(1, applied::add, kP, kD);
        log.loop(apply);
        assertEquals(1, applied.size(), "a first look counts as a change");

        try (DoubleEntry dashboardP = dashboard("Test/kP", 1.5);
                DoubleEntry dashboardFixed = dashboard("Test/Fixed", 4.0)) {
            // The first of the two changes, the last one does not.
            dashboardP.set(2.5);
            dashboardFixed.set(8.0);
            log.loop(apply);
            assertEquals(2.5, kP.get());
            assertEquals(2.5, kP.getAsDouble());
            assertEquals(2, applied.size());
            assertArrayEquals(new double[] {2.5, 0.5}, applied.get(1));
            assertEquals(4.0, fixed.get(), "made while tuning was off");
            log.loop(apply);
            assertEquals(2, applied.size(), "the new value is remembered");

            // Back to the first value is a change too.
            dashboardP.set(1.5);
            log.loop(apply);
            assertEquals(3, applied.size());
            assertFalse(kP.hasChanged(1));
        }
    }

    private static DoubleEntry dashboard(String key, double value) {
        return NetworkTableInstance.getDefault().getDoubleTopic("/Tuning/" + key).getEntry(value);
    }
}
