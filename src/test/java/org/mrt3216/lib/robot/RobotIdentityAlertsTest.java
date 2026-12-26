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

/** Which alert each comparison raises, and what it tells the drive team. */
class RobotIdentityAlertsTest {
    private static List<AlertInfo> alerts() {
        return Arrays.stream(AlertSim.getActive())
                .filter(alert -> alert.id.startsWith("RobotIdentity/"))
                .toList();
    }

    /** The alerts are shared by the whole JVM. */
    @AfterEach
    void aMatchTurnsBothAlertsOff() {
        assertEquals(Status.MATCH, RobotIdentity.checkAndAlert("Bench", " AAA", "aaa "));
        assertEquals(0, alerts().size());
    }

    @Test
    void anotherControllerRaisesTheWrongRobotAlertWithBothSerials() {
        assertEquals(Status.MISMATCH, RobotIdentity.checkAndAlert("Bench", "AAA", "BBB"));
        assertEquals(1, alerts().size());
        AlertInfo alert = alerts().get(0);
        assertEquals("RobotIdentity/WrongRobot", alert.id);
        assertEquals(Alert.Level.HIGH, alert.level);
        assertTrue(alert.text.contains("Bench's (serial AAA)"), alert.text);
        assertTrue(alert.text.contains("this controller is serial BBB."), alert.text);

        // The text is the latest check's.
        RobotIdentity.checkAndAlert("Other", "CCC", "DDD");
        assertTrue(alerts().get(0).text.contains("Other's (serial CCC)"), alerts().get(0).text);
    }

    @Test
    void anUnrecordedSerialAsksForItAndDoesNotCryWrongRobot() {
        assertEquals(Status.NOT_SET, RobotIdentity.checkAndAlert("Bench", "", "BBB"));
        assertEquals(1, alerts().size());
        AlertInfo alert = alerts().get(0);
        assertEquals("RobotIdentity/SerialNotSet", alert.id);
        assertEquals(Alert.Level.LOW, alert.level);
        assertTrue(alert.text.startsWith("Bench's serial is not recorded"), alert.text);
    }
}
