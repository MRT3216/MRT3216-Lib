// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.simulation.AlertSim;
import org.wpilib.util.Alert;

class MotorResetMonitorTest {
    @Test
    void notHomedUntilHomingFinishes() {
        var monitor = new MotorResetMonitor();
        monitor.update(false);
        assertFalse(monitor.isHomed());
        monitor.markHomed();
        assertTrue(monitor.isHomed());
        assertFalse(monitor.positionLost());
    }

    @Test
    void resetBeforeHomingDoesNotRaiseLostPosition() {
        var monitor = new MotorResetMonitor();
        monitor.update(true);
        assertFalse(monitor.isHomed());
        assertFalse(monitor.positionLost());
        assertEquals(1, monitor.resetCount());
        // Homing afterwards works as normal
        monitor.markHomed();
        assertTrue(monitor.isHomed());
    }

    @Test
    void resetAfterHomingClearsHomedUntilRehomed() {
        var monitor = new MotorResetMonitor();
        monitor.markHomed();
        monitor.update(false);
        assertTrue(monitor.isHomed());

        monitor.update(true);
        assertFalse(monitor.isHomed());
        assertTrue(monitor.positionLost());

        // Stays untrusted on later loops without a reset
        monitor.update(false);
        assertFalse(monitor.isHomed());
        assertTrue(monitor.positionLost());

        monitor.markHomed();
        assertTrue(monitor.isHomed());
        assertFalse(monitor.positionLost());
    }

    @Test
    void replayOfLoggedFlagGivesTheSameDecisions() {
        // A logged sequence: home on loop 2, reboot on loop 5, re-home on loop 8.
        boolean[] loggedReset = {false, false, false, false, true, false, false, false, false};
        int[] homeOnLoop = {2, 8};
        boolean[] first = run(loggedReset, homeOnLoop);
        boolean[] replay = run(loggedReset, homeOnLoop);
        assertEquals(java.util.Arrays.toString(first), java.util.Arrays.toString(replay));
        // Not homed, homed after loop 2, lost after the reset, trusted again after loop 8.
        assertFalse(first[1]);
        assertTrue(first[3]);
        assertFalse(first[5]);
        assertTrue(first[8]);
    }

    private static boolean[] run(boolean[] loggedReset, int[] homeOnLoop) {
        var monitor = new MotorResetMonitor();
        boolean[] homedAfter = new boolean[loggedReset.length];
        for (int loop = 0; loop < loggedReset.length; loop++) {
            monitor.update(loggedReset[loop]);
            for (int h : homeOnLoop) {
                if (h == loop) {
                    monitor.markHomed();
                }
            }
            homedAfter[loop] = monitor.isHomed();
        }
        return homedAfter;
    }

    @Test
    void ratesAreReappliedOncePerResetAndOnlyWhileDisabled() {
        var monitor = new MotorResetMonitor();
        assertFalse(monitor.takeReapplyRequest(true));

        monitor.update(true);
        // Enabled: not now (the call blocks on CAN replies)
        assertFalse(monitor.takeReapplyRequest(false));
        assertFalse(monitor.takeReapplyRequest(false));
        // Disabled: once
        assertTrue(monitor.takeReapplyRequest(true));
        assertFalse(monitor.takeReapplyRequest(true));

        // A second reset asks again
        monitor.update(true);
        assertTrue(monitor.takeReapplyRequest(true));
    }

    @Test
    void alertingMonitorBehavesTheSame() {
        var monitor = new MotorResetMonitor("Test/ResetMonitorMotor");
        monitor.markHomed();
        monitor.update(true);
        assertTrue(monitor.positionLost());
        monitor.markHomed();
        assertFalse(monitor.positionLost());
    }

    /** Also when the motor was homed before and never rebooted. */
    @Test
    void aFailedHomingLosesThePositionAndRaisesTheAlertAtOnce() {
        MotorResetMonitor monitor = new MotorResetMonitor("Test/FailedHoming");
        monitor.markHomed();
        assertFalse(isFailedHomingAlertOn());
        monitor.markLost();
        assertFalse(monitor.isHomed());
        assertTrue(monitor.positionLost());
        assertTrue(isFailedHomingAlertOn());
        monitor.markHomed();
        assertFalse(isFailedHomingAlertOn());
    }

    private static boolean isFailedHomingAlertOn() {
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.text.contains("Test/FailedHoming"));
    }

    @Test
    void motorInputsDefaultsToNoReset() {
        assertFalse(new MotorInputs().resetOccurred);
    }

    /** A reboot before homing loses nothing. One after homing must be seen, until it is homed again. */
    @Test
    void theAlertNamesTheMotorAndIsOnOnlyWhileAHomedPositionIsLost() {
        MotorResetMonitor monitor = new MotorResetMonitor("Test/RebootAlert");
        monitor.update(true);
        assertEquals(0, rebootAlerts().size(), "never homed");
        monitor.markHomed();
        monitor.update(false);
        assertEquals(0, rebootAlerts().size());

        monitor.update(true);
        assertEquals(1, rebootAlerts().size());
        assertEquals(Alert.Level.HIGH, rebootAlerts().get(0).level);
        monitor.update(false);
        assertEquals(1, rebootAlerts().size(), "still lost on the next loop");
        assertEquals(2, monitor.resetCount());

        monitor.markHomed();
        assertEquals(0, rebootAlerts().size());
    }

    private static List<AlertSim.AlertInfo> rebootAlerts() {
        return Arrays.stream(AlertSim.getActive())
                .filter(alert -> alert.text.contains("Test/RebootAlert"))
                .toList();
    }
}
