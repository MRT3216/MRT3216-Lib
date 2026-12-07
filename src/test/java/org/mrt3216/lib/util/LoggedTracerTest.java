// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.system.Timer;

class LoggedTracerTest {
    private double time;

    @AfterEach
    void restoreClock() {
        LoggedTracer.setClockForTest(Timer::getMonotonicTimestamp);
    }

    @Test
    void eachRecordIsTheTimeSinceThePreviousCall() {
        LoggedTracer.setClockForTest(() -> time);
        time = 1.000;
        LoggedTracer.reset();
        time = 1.004;
        assertEquals(4.0, LoggedTracer.record("Drive"), 1e-9);
        time = 1.0055;
        assertEquals(1.5, LoggedTracer.record("Vision"), 1e-9);
        time = 2.0;
        LoggedTracer.reset();
        time = 2.001;
        assertEquals(1.0, LoggedTracer.record("Drive"), 1e-9);
    }

    @Test
    void recordBeforeAnyResetReturnsZero() {
        LoggedTracer.setClockForTest(() -> time);
        time = 5.0;
        assertEquals(0.0, LoggedTracer.record("Commands"), 1e-9);
        time = 5.002;
        assertEquals(2.0, LoggedTracer.record("Commands"), 1e-9);
    }
}
