// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** The alert is for a battery that sat disabled, not a sag while driving, and it clears on recovery. */
class LowBatteryMonitorTest {
    private static LowBatteryMonitor monitor() {
        return new LowBatteryMonitor(11.8, 1.5, 0.5);
    }

    @Test
    void enabledAndSaggingIsOff() {
        LowBatteryMonitor m = monitor();
        assertFalse(m.update(true, 11.0, 10.0));
    }

    @Test
    void enablingClearsAnAlertThatWasOn() {
        LowBatteryMonitor m = monitor();
        assertTrue(m.update(false, 11.0, 2.0));
        assertFalse(m.update(true, 11.0, 0.0));
    }

    @Test
    void disabledAndLowLongEnoughTurnsOn() {
        assertTrue(monitor().update(false, 11.0, 2.0));
    }

    @Test
    void disabledAndLowBrieflyStaysOff() {
        assertFalse(monitor().update(false, 11.0, 1.0));
    }

    @Test
    void recoveredVoltageClears() {
        LowBatteryMonitor m = monitor();
        assertTrue(m.update(false, 11.0, 2.0));
        assertFalse(m.update(false, 12.5, 10.0));
    }

    @Test
    void insideTheMarginKeepsThePreviousState() {
        LowBatteryMonitor on = monitor();
        on.update(false, 11.0, 2.0);
        assertTrue(on.update(false, 12.0, 10.0));
        assertFalse(monitor().update(false, 12.0, 10.0));
    }

    @Test
    void noReadingKeepsThePreviousState() {
        LowBatteryMonitor m = monitor();
        m.update(false, 11.0, 2.0);
        assertTrue(m.update(false, 0.0, 3.0));
        assertTrue(m.isOn());
    }

    @Test
    void theThresholdAndTheHoldTimeThemselvesCount() {
        assertTrue(monitor().update(false, 11.8, 1.5));
        assertFalse(monitor().update(false, 11.81, 1.5));
        assertFalse(monitor().update(false, 11.8, 1.49));
    }

    @Test
    void itClearsOnlyAboveTheThresholdPlusTheMargin() {
        LowBatteryMonitor m = new LowBatteryMonitor(12.0, 1.5, 0.5);
        assertTrue(m.update(false, 11.0, 2.0));
        assertTrue(m.update(false, 12.5, 3.0));
        assertFalse(m.update(false, 12.51, 4.0));
    }

    @Test
    void noReadingNeverTurnsItOn() {
        assertFalse(monitor().update(false, 0.0, 10.0));
    }
}
