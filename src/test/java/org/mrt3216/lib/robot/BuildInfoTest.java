// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class BuildInfoTest {
    @Test
    void dirtyFlagDescriptions() {
        assertEquals("All changes committed", BuildInfo.describeDirty(0));
        assertEquals("Uncommitted changes", BuildInfo.describeDirty(1));
        assertEquals("Unknown", BuildInfo.describeDirty(-1));
    }

    @Test
    void shortSetupUsesHermitLowBatteryDefaults() {
        RobotSetup s =
                new RobotSetup("Testy", RobotMode.SIM, false, "", new BuildInfo("p", "d", "s", "g", "b", 0));
        assertEquals(11.8, s.lowBatteryVolts());
        assertEquals(1.5, s.lowBatteryDisabledSecs());
        assertEquals(0.5, s.lowBatteryHysteresisVolts());
    }
}
