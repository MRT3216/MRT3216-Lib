// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.CapturedLog;

/** {@link EnergyTracker} over several loops: currents are of one loop, energy adds up. */
class EnergyTrackerLogTest {
    private static double logged(CapturedLog log, String key) {
        return log.outputs().get("Energy/" + key, Double.NaN);
    }

    @Test
    void currentsAreLoggedPerLoopAndEnergyAddsUp() {
        EnergyTracker tracker = new EnergyTracker(0.05);
        try (CapturedLog log = new CapturedLog()) {
            tracker.setBatteryVoltage(10.0);
            tracker.reportSupplyCurrent("Drive/Module0", 6.0, 2.0);
            tracker.reportSupplyCurrent("Drive/Module1", 4.0);
            tracker.reportSupplyCurrent("Intake", 8.0);
            tracker.periodic();
            assertEquals(20.0, logged(log, "TotalCurrentAmps"), 1e-9);
            assertEquals(12.0, logged(log, "Drive/CurrentAmps"), 1e-9);
            assertEquals(8.0, logged(log, "Drive/Module0/CurrentAmps"), 1e-9);
            // 20 A at 10 V for 0.05 s
            assertEquals(10.0, logged(log, "TotalEnergyJoules"), 1e-9);
            assertEquals(6.0, logged(log, "Drive/EnergyJoules"), 1e-9);

            tracker.setBatteryVoltage(8.0);
            tracker.reportSupplyCurrent("Drive/Module0", 5.0);
            tracker.periodic();
            assertEquals(5.0, logged(log, "TotalCurrentAmps"), 1e-9);
            assertEquals(5.0, logged(log, "Drive/CurrentAmps"), 1e-9);
            assertEquals(0.0, logged(log, "Intake/CurrentAmps"), 1e-9, "it reported nothing");
            // 5 A at 8 V for 0.05 s more
            assertEquals(12.0, logged(log, "TotalEnergyJoules"), 1e-9);
            assertEquals(8.0, logged(log, "Drive/EnergyJoules"), 1e-9);
            assertEquals(4.0, logged(log, "Intake/EnergyJoules"), 1e-9);
        }
        assertEquals(12.0, tracker.getTotalJoules(), 1e-9);
        assertEquals(6.0, tracker.getJoules("Drive/Module0"), 1e-9);
    }

    @Test
    void aSubsystemThatNeverReportedUsedNothing() {
        assertEquals(0.0, new EnergyTracker(0.02).getJoules("Climber"));
    }
}
