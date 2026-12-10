// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class EnergyTrackerTest {
    @Test
    void energyRollsUpToParents() {
        EnergyTracker tracker = new EnergyTracker(0.02);
        tracker.setBatteryVoltage(12.0);
        tracker.reportSupplyCurrent("Drive/Module0", 10.0, -10.0); // 20 A
        tracker.reportSupplyCurrent("Drive/Module1", 5.0); // 5 A
        tracker.reportSupplyCurrent("Intake", 1.0);

        // 20 A * 12 V * 0.02 s = 4.8 J
        assertEquals(4.8, tracker.getJoules("Drive/Module0"), 1e-9);
        assertEquals(6.0, tracker.getJoules("Drive"), 1e-9);
        assertEquals(6.24, tracker.getTotalJoules(), 1e-9);
    }
}
