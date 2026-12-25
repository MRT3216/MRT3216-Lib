// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

/** What replay does with {@link MotorInputs}: write every field to a log table, read it back. */
class MotorInputsReplayTest {
    @Test
    void everyFieldSurvivesALogRoundTrip() {
        MotorInputsAutoLogged recorded = new MotorInputsAutoLogged();
        recorded.positionRotations = 1.25;
        recorded.velocityRotationsPerSec = -3.5;
        recorded.setpointRotations = 2.0;
        recorded.appliedVolts = 6.5;
        recorded.statorCurrentAmps = 18.0;
        recorded.supplyCurrentAmps = 9.0;
        recorded.temperatureCelsius = 41.0;

        recorded.resetOccurred = true;
        recorded.connected = false;
        recorded.confirmedResetRotations = 0.75;
        recorded.positionFresh = true;
        recorded.positionTimed = true;

        LogTable table = new LogTable(0);
        recorded.toLog(table);
        MotorInputsAutoLogged replayed = new MotorInputsAutoLogged();
        replayed.fromLog(table);

        assertEquals(recorded.positionRotations, replayed.positionRotations);
        assertEquals(recorded.velocityRotationsPerSec, replayed.velocityRotationsPerSec);
        assertEquals(recorded.setpointRotations, replayed.setpointRotations);
        assertEquals(recorded.appliedVolts, replayed.appliedVolts);
        assertEquals(recorded.statorCurrentAmps, replayed.statorCurrentAmps);
        assertEquals(recorded.supplyCurrentAmps, replayed.supplyCurrentAmps);
        assertEquals(recorded.temperatureCelsius, replayed.temperatureCelsius);
        assertTrue(replayed.resetOccurred);
        assertFalse(replayed.connected);
        assertEquals(0.75, replayed.confirmedResetRotations);
        assertTrue(replayed.positionFresh);
        assertTrue(replayed.positionTimed);
    }

    @Test
    void anIoThatSaysNothingHasConfirmedNothing() {
        MotorInputs inputs = new MotorInputs();
        assertTrue(Double.isNaN(inputs.confirmedResetRotations));
        assertFalse(inputs.positionFresh);
        assertFalse(inputs.positionTimed);
    }

    @Test
    void noSetpointStaysNaNThroughTheLog() {
        MotorInputsAutoLogged recorded = new MotorInputsAutoLogged();
        LogTable table = new LogTable(0);
        recorded.toLog(table);
        MotorInputsAutoLogged replayed = new MotorInputsAutoLogged();
        replayed.setpointRotations = 5.0;
        replayed.fromLog(table);

        assertTrue(Double.isNaN(replayed.setpointRotations));
    }
}
