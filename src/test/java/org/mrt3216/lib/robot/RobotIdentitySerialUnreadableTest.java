// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.robot.RobotIdentity.Status;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.AlertSim.AlertInfo;
import org.wpilib.util.Alert;

/** A wrong-robot check that could not run says so, and each result raises only its own alert. */
class RobotIdentitySerialUnreadableTest {
    private static List<AlertInfo> alerts() {
        return Arrays.stream(AlertSim.getActive())
                .filter(alert -> alert.id.startsWith("RobotIdentity/"))
                .toList();
    }

    private static List<String> alertsAfter(Status expected, String expectedSerial, String serial) {
        assertEquals(expected, RobotIdentity.checkAndAlert("Bench", expectedSerial, serial));
        return alerts().stream().map(alert -> alert.id).toList();
    }

    /** The alerts are shared by the whole JVM. */
    @AfterEach
    void turnTheAlertsOff() {
        assertEquals(List.of(), alertsAfter(Status.MATCH, "AAA", "AAA"));
    }

    @Test
    void aSerialThatCannotBeReadAsksForACheckByHand() {
        for (String unreadable : new String[] {"", "  ", null}) {
            assertEquals(
                    List.of("RobotIdentity/SerialUnreadable"),
                    alertsAfter(Status.UNKNOWN_SERIAL, "AAA", unreadable));
            AlertInfo alert = alerts().get(0);
            assertEquals(Alert.Level.MEDIUM, alert.level);
            assertTrue(alert.text.contains("Check by hand that this is Bench."), alert.text);
        }
    }

    @Test
    void eachResultRaisesOnlyItsOwnAlert() {
        // In this order each one also has to turn the one before it off.
        assertEquals(
                List.of("RobotIdentity/SerialUnreadable"),
                alertsAfter(Status.UNKNOWN_SERIAL, "AAA", ""));
        assertEquals(List.of("RobotIdentity/WrongRobot"), alertsAfter(Status.MISMATCH, "AAA", "BBB"));
        assertEquals(List.of("RobotIdentity/SerialNotSet"), alertsAfter(Status.NOT_SET, "", ""));
        assertEquals(List.of(), alertsAfter(Status.MATCH, "AAA", "AAA"));
    }
}
