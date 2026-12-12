// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.LoggedTunableNumber;
import yams.core.telemetry.enums.TelemetryVerbosity;

class MechanismTelemetryTest {
    @AfterEach
    void resetTuningMode() {
        LoggedTunableNumber.setTuningMode(false);
    }

    @Test
    void verbosityIsLowWhenNotTuning() {
        LoggedTunableNumber.setTuningMode(false);
        assertEquals(TelemetryVerbosity.LOW, MechanismTelemetry.verbosity());
    }

    @Test
    void verbosityIsHighWhileTuning() {
        LoggedTunableNumber.setTuningMode(true);
        assertEquals(TelemetryVerbosity.HIGH, MechanismTelemetry.verbosity());
    }
}
