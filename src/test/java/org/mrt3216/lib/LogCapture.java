// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.fail;

import java.util.Arrays;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.mrt3216.lib.util.ActiveAlerts;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;

/** Reads back what AdvantageKit's logger wrote. Use it in a {@link SeparateJvm}. */
public final class LogCapture implements LogDataReceiver {
    private static final long TIMEOUT_NANOS = 60_000_000_000L;

    private LogTable last;
    private int received;
    private int loops;

    /** Starts AdvantageKit's logger without a robot, as a robot's start-up would. */
    public static LogCapture startLogger() {
        HAL.initialize();
        // The logger's native part reads network tables that a robot has set up by now.
        NetworkTableInstance.getDefault().startServer();
        DriverStationSim.notifyNewData();
        LogCapture capture = new LogCapture();
        Logger.AdvancedHooks.disableRobotBaseCheck();
        Logger.addDataReceiver(capture);
        Logger.start();
        return capture;
    }

    @Override
    public synchronized void putTable(LogTable table) {
        last = table;
        received++;
        notifyAll();
    }

    /** Runs one robot loop between AdvantageKit's own hooks and waits for its log table. */
    public void loop(Runnable robotLoop) {
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
        robotLoop.run();
        Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        loops++;
        await();
    }

    /** The logger hands tables over on its own thread. */
    private synchronized void await() {
        long deadline = System.nanoTime() + TIMEOUT_NANOS;
        while (received < loops) {
            long leftMillis = (deadline - System.nanoTime()) / 1_000_000L;
            if (leftMillis <= 0) {
                fail("loop " + loops + " never reached the log");
            }
            try {
                wait(leftMillis);
            } catch (InterruptedException e) {
                throw new IllegalStateException(e);
            }
        }
    }

    /** @return whether the newest table has {@code key} */
    public synchronized boolean has(String key) {
        return last != null && last.get(key) != null;
    }

    /** The newest table, for reading typed values. Fails if {@code key} is not in it. */
    public synchronized LogTable with(String key) {
        assertNotNull(last.get(key), () -> "not logged: " + key + "; logged: " + last.getAll(false).keySet());
        return last;
    }

    public String text(String key) {
        return with(key).get(key, "");
    }

    public double number(String key) {
        return with(key).get(key, Double.NaN);
    }

    public long integer(String key) {
        return with(key).get(key, Long.MIN_VALUE);
    }

    public boolean flag(String key) {
        return with(key).get(key, false);
    }

    /** Hands the alerts that are on to the shared match summary, as {@code MrtRobot} does each loop. */
    public static void countAlerts() {
        ActiveAlerts alerts = new ActiveAlerts();
        alerts.read();
        MatchSummary.shared().recordActiveAlerts(alerts.ids());
    }

    /** @return whether the alert with this id is on, as the dashboard sees it */
    public static boolean alertOn(String id) {
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.id.equals(id));
    }
}
