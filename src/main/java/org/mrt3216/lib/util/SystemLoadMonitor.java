// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.io.IOException;
import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.util.Alert;

/**
 * Watches whether the robot controller is overloaded and tells the drive team. Call {@link
 * #update()} once per loop. Once a second it logs, under {@code SystemLoad/}, the CPU use (from
 * {@code /proc/stat}), the share of loops over {@value #OVERRUN_MS} ms, the longest loop, the
 * garbage-collection time per second and the available memory (from {@code /proc/meminfo}), and it
 * raises alerts from {@link SystemLoadRules}. Off the robot there is no {@code /proc}: CPU and
 * memory go quiet (logged as -1, no alert) and the rest still works.
 */
public final class SystemLoadMonitor {
    /**
     * A loop longer than this counts as an overrun. The loop runs every 20 ms, so a healthy robot
     * measures about 20 ms plus jitter: the limit is 1.5 periods, not one.
     */
    public static final double OVERRUN_MS = 30.0;

    private static final double WINDOW_SECS = 1.0;

    private final SystemLoadRules rules;
    private final Path statPath;
    private final Path meminfoPath;
    private final List<GarbageCollectorMXBean> gcBeans =
            ManagementFactory.getGarbageCollectorMXBeans();

    // Static: Alert IDs are global per JVM, so a second monitor (tests) must share them.
    private static final Alert cpuAlert =
            new Alert(
                    "Robot/HighCpu",
                    "Robot controller CPU is very high. Loops may be late.",
                    Alert.Level.MEDIUM);
    private static final Alert overrunAlert =
            new Alert(
                    "Robot/LoopOverruns",
                    "Many robot loops are running long. Check LoggedTracer/ for the slow stage.",
                    Alert.Level.MEDIUM);
    private static final Alert stallAlert =
            new Alert(
                    "Robot/LoopStall",
                    "A robot loop stalled while enabled. Check LoggedTracer/ and SystemLoad/.",
                    Alert.Level.HIGH);
    private static final Alert gcAlert =
            new Alert(
                    "Robot/HeavyGc",
                    "Heavy garbage collection while enabled. Look for code that allocates every loop.",
                    Alert.Level.MEDIUM);
    private static final Alert memoryAlert =
            new Alert(
                    "Robot/LowMemory",
                    "Robot controller memory is low.",
                    Alert.Level.MEDIUM);

    private long lastLoopNanos = -1;
    private long windowStartNanos = -1;
    private int loops;
    private int overruns;
    private double longestMs;
    private double longestEnabledMs;
    private boolean enabledAllWindow = true;
    private boolean wasEnabled;
    SystemLoadRules.Status lastStatus;
    private long[] lastCpu;
    private long lastGcMs;

    /** Monitors this machine, reading {@code /proc}. */
    public SystemLoadMonitor() {
        this(SystemLoadRules.Config.defaults(), Path.of("/proc/stat"), Path.of("/proc/meminfo"));
    }

    /**
     * @param config thresholds and hold times
     * @param statPath where to read CPU times (a missing file silences CPU)
     * @param meminfoPath where to read memory (a missing file silences memory)
     */
    public SystemLoadMonitor(SystemLoadRules.Config config, Path statPath, Path meminfoPath) {
        this.rules = new SystemLoadRules(config);
        this.statPath = statPath;
        this.meminfoPath = meminfoPath;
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
            lastCpu = readCpu();
            lastGcMs = gcMillis();
            return;
        }
        double loopMs = (now - lastLoopNanos) / 1e6;
        lastLoopNanos = now;
        loops++;
        if (loopMs > OVERRUN_MS) {
            overruns++;
        }
        longestMs = Math.max(longestMs, loopMs);
        // The interval since the last update belongs to the state it started in: a long disabled
        // loop is not a stall on the first enabled update, and a long enabled loop that ends at the
        // first disabled update still is one.
        boolean intervalEnabled = wasEnabled;
        wasEnabled = enabled;
        enabledAllWindow &= intervalEnabled && enabled;
        if (intervalEnabled) {
            longestEnabledMs = Math.max(longestEnabledMs, loopMs);
        }

        double windowSecs = (now - windowStartNanos) / 1e9;
        if (windowSecs < WINDOW_SECS) {
            return;
        }
        long[] cpu = readCpu();
        double cpuPercent = cpuPercent(lastCpu, cpu);
        lastCpu = cpu;
        long gcMs = gcMillis();
        double gcPerSec = (gcMs - lastGcMs) / windowSecs;
        lastGcMs = gcMs;
        double availMb = readAvailableMemoryMb();
        double overrunShare = loops == 0 ? 0.0 : (double) overruns / loops;

        Logger.recordOutput("SystemLoad/CpuPercent", Double.isNaN(cpuPercent) ? -1 : cpuPercent);
        Logger.recordOutput("SystemLoad/OverrunShare", overrunShare);
        Logger.recordOutput("SystemLoad/LongestLoopMS", longestMs);
        Logger.recordOutput("SystemLoad/GcMsPerSec", gcPerSec);
        Logger.recordOutput("SystemLoad/AvailableMemoryMB", Double.isNaN(availMb) ? -1 : availMb);

        SystemLoadRules.Status status =
                rules.update(
                        now / 1e9,
                        enabledAllWindow,
                        cpuPercent,
                        overrunShare,
                        longestEnabledMs,
                        gcPerSec,
                        availMb);
        lastStatus = status;
        cpuAlert.set(status.highCpu());
        overrunAlert.set(status.overruns());
        stallAlert.set(status.stall());
        gcAlert.set(status.heavyGc());
        memoryAlert.set(status.lowMemory());

        windowStartNanos = now;
        loops = 0;
        overruns = 0;
        longestMs = 0;
        longestEnabledMs = 0;
        enabledAllWindow = true;
    }

    private long gcMillis() {
        long total = 0;
        for (GarbageCollectorMXBean bean : gcBeans) {
            long ms = bean.getCollectionTime();
            if (ms > 0) {
                total += ms;
            }
        }
        return total;
    }

    private long[] readCpu() {
        try {
            return parseCpuStat(Files.readString(statPath));
        } catch (IOException | RuntimeException e) {
            return null;
        }
    }

    private double readAvailableMemoryMb() {
        try {
            return parseMemAvailableMb(Files.readString(meminfoPath));
        } catch (IOException | RuntimeException e) {
            return Double.NaN;
        }
    }

    /**
     * Reads the first ({@code cpu}) line of {@code /proc/stat}.
     *
     * @param text the file contents
     * @return {total, idle} jiffies (idle includes iowait), or null if it can't be read
     */
    static long[] parseCpuStat(String text) {
        for (String line : text.split("\n")) {
            if (line.startsWith("cpu ")) {
                String[] f = line.trim().split("\\s+");
                if (f.length < 5) {
                    return null;
                }
                long total = 0;
                // user nice system idle iowait irq softirq steal (guest is already in user)
                int fields = Math.min(f.length, 9);
                for (int i = 1; i < fields; i++) {
                    total += Long.parseLong(f[i]);
                }
                long idle = Long.parseLong(f[4]) + (f.length > 5 ? Long.parseLong(f[5]) : 0);
                return new long[] {total, idle};
            }
        }
        return null;
    }

    /**
     * CPU use between two {@link #parseCpuStat} readings.
     *
     * @return percent 0 to 100, or NaN when either reading is missing or no time has passed
     */
    static double cpuPercent(long[] before, long[] after) {
        if (before == null || after == null) {
            return Double.NaN;
        }
        long total = after[0] - before[0];
        long idle = after[1] - before[1];
        if (total <= 0) {
            return Double.NaN;
        }
        return 100.0 * (total - idle) / total;
    }

    /**
     * Reads {@code MemAvailable} from {@code /proc/meminfo}.
     *
     * @return megabytes, or NaN if the line is missing
     */
    static double parseMemAvailableMb(String text) {
        for (String line : text.split("\n")) {
            if (line.startsWith("MemAvailable:")) {
                String[] f = line.trim().split("\\s+");
                return Long.parseLong(f[1]) / 1024.0;
            }
        }
        return Double.NaN;
    }
}
