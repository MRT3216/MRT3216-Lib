// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import org.wpilib.util.Alert;

/**
 * Warns when this code runs on a controller other than the one it was written for, so one robot's
 * drive constants never quietly run on another robot. It only raises an alert, also when it could
 * not check: the robot still runs (fail open). The expected serial stays in each robot's constants.
 */
public final class RobotIdentity {
    private RobotIdentity() {}

    /** The result of comparing the controller's serial number with the expected one. */
    public enum Status {
        /** The serial matches the expected one. */
        MATCH,
        /** No expected serial is recorded yet. */
        NOT_SET,
        /** The controller reported no serial number. */
        UNKNOWN_SERIAL,
        /** The serial differs: this is probably another robot. */
        MISMATCH
    }

    // Built on first use, so unit tests of check() never load the alert system.
    private static Alert wrongRobotAlert;
    private static Alert serialNotSetAlert;
    private static Alert serialUnreadableAlert;

    /** Compares serial numbers, ignoring case and surrounding spaces. */
    public static Status check(String expected, String actual) {
        String want = expected == null ? "" : expected.trim();
        String have = actual == null ? "" : actual.trim();
        if (want.isEmpty()) {
            return Status.NOT_SET;
        }
        if (have.isEmpty()) {
            return Status.UNKNOWN_SERIAL;
        }
        return want.equalsIgnoreCase(have) ? Status.MATCH : Status.MISMATCH;
    }

    /**
     * Checks {@code actualSerial} against {@code expectedSerial} and sets the alerts.
     *
     * @param robotName the robot this code is for, used in the alert text
     * @param expectedSerial the serial recorded in the robot's constants, or empty
     * @param actualSerial this controller's serial
     * @return the comparison result
     */
    public static Status checkAndAlert(String robotName, String expectedSerial, String actualSerial) {
        Status status = check(expectedSerial, actualSerial);
        if (wrongRobotAlert == null) {
            wrongRobotAlert = new Alert("RobotIdentity/WrongRobot", "", Alert.Level.HIGH);
            serialNotSetAlert = new Alert("RobotIdentity/SerialNotSet", "", Alert.Level.LOW);
            serialUnreadableAlert =
                    new Alert("RobotIdentity/SerialUnreadable", "", Alert.Level.MEDIUM);
        }
        wrongRobotAlert.setText(
                "Wrong robot? This code is "
                        + robotName
                        + "'s (serial "
                        + expectedSerial
                        + ") but this controller is serial "
                        + actualSerial
                        + ". Drive constants may not fit this robot.");
        wrongRobotAlert.set(status == Status.MISMATCH);
        serialNotSetAlert.setText(
                robotName
                        + "'s serial is not recorded: copy RobotSerial from this run's log metadata"
                        + " into the robot's expected serial constant so the wrong-robot check can run.");
        serialNotSetAlert.set(status == Status.NOT_SET);
        serialUnreadableAlert.setText(
                "Could not read this controller's serial, so the wrong-robot check did not run. Check by"
                        + " hand that this is "
                        + robotName
                        + ".");
        serialUnreadableAlert.set(status == Status.UNKNOWN_SERIAL);
        return status;
    }
}
