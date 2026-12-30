// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.mrt3216.lib.robot.MrtRobot.LowBatteryStep;

/**
 * Verifies {@link MrtRobot#updateLowBattery} reads logged {@link SummaryInputs} and elapsed
 * timestamp rather than hardware state, and that {@link SummaryInputs} no longer carries the
 * monitor output.
 */
class MrtRobotLowBatteryTest {
    private static LowBatteryMonitor monitor() {
        return new LowBatteryMonitor(11.8, 1.5, 0.5);
    }

    @Test
    void usesLoggedInputs() {
        LowBatteryMonitor monitor = monitor();
        SummaryInputs inputs = new SummaryInputs();
        inputs.batteryVolts = 11.0;
        inputs.enabled = false;

        // First loop at a non-zero timestamp anchors disabledSinceSecs instead of tripping at once.
        LowBatteryStep first = MrtRobot.updateLowBattery(monitor, inputs, Double.NaN, 10.0);
        assertFalse(first.alertOn());
        assertEquals(10.0, first.disabledSinceSecs());

        LowBatteryStep second =
                MrtRobot.updateLowBattery(monitor, inputs, first.disabledSinceSecs(), 11.0);
        assertFalse(second.alertOn());
        assertEquals(10.0, second.disabledSinceSecs());

        LowBatteryStep third =
                MrtRobot.updateLowBattery(monitor, inputs, second.disabledSinceSecs(), 12.0);
        assertTrue(third.alertOn());
        assertEquals(10.0, third.disabledSinceSecs());
    }

    @Test
    void enablingResetsDisabledTimestampAndClearsAlert() {
        LowBatteryMonitor monitor = monitor();
        SummaryInputs inputs = new SummaryInputs();
        inputs.batteryVolts = 11.0;
        inputs.enabled = false;

        LowBatteryStep step = MrtRobot.updateLowBattery(monitor, inputs, Double.NaN, 10.0);
        step = MrtRobot.updateLowBattery(monitor, inputs, step.disabledSinceSecs(), 12.0);
        assertTrue(step.alertOn());

        inputs.enabled = true;
        step = MrtRobot.updateLowBattery(monitor, inputs, step.disabledSinceSecs(), 13.0);
        assertFalse(step.alertOn());
        assertEquals(13.0, step.disabledSinceSecs());

        inputs.enabled = false;
        step = MrtRobot.updateLowBattery(monitor, inputs, step.disabledSinceSecs(), 14.0);
        assertFalse(step.alertOn());
        assertEquals(13.0, step.disabledSinceSecs());

        step = MrtRobot.updateLowBattery(monitor, inputs, step.disabledSinceSecs(), 14.6);
        assertTrue(step.alertOn());
        assertEquals(13.0, step.disabledSinceSecs());
    }

    @Test
    void summaryInputsOmitsLowBatteryAlert() {
        SummaryInputs recorded = new SummaryInputs();
        recorded.batteryVolts = 11.0;
        recorded.enabled = false;
        recorded.brownedOut = true;
        recorded.fmsAttached = true;
        recorded.dsAttached = true;
        recorded.eStopped = false;
        recorded.autonomous = true;
        recorded.matchKey = "test_QUAL1_0";

        LogTable table = new LogTable(0);
        recorded.toLog(table);

        assertFalse(table.getAll(false).containsKey("LowBatteryAlert"));
        assertFalse(table.getAll(false).containsKey("/LowBatteryAlert"));

        SummaryInputs replayed = new SummaryInputs();
        replayed.batteryVolts = 12.6;
        replayed.enabled = true;
        replayed.fromLog(table);

        assertEquals(11.0, replayed.batteryVolts);
        assertFalse(replayed.enabled);
        assertTrue(replayed.brownedOut);
        assertTrue(replayed.fmsAttached);
        assertTrue(replayed.dsAttached);
        assertFalse(replayed.eStopped);
        assertTrue(replayed.autonomous);
        assertEquals("test_QUAL1_0", replayed.matchKey);
    }

    @Test
    void anEStopIsReplayed() {
        SummaryInputs recorded = new SummaryInputs();
        recorded.eStopped = true;
        LogTable table = new LogTable(0);
        recorded.toLog(table);
        SummaryInputs replayed = new SummaryInputs();
        replayed.fromLog(table);
        assertTrue(replayed.eStopped);
        assertFalse(replayed.dsAttached);
    }
}
