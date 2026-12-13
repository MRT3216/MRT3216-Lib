// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

/**
 * Everything robot-specific that {@link MrtRobot} needs at start-up.
 *
 * @param robotName name used in alerts, for example "Testy"
 * @param mode real, sim or replay
 * @param tuningMode whether LoggedTunableNumbers publish to NetworkTables
 * @param expectedSerial this robot's controller serial; empty if not recorded yet
 * @param build the robot repo's git and build facts
 * @param lowBatteryVolts the low-battery alert turns on at or below this voltage
 * @param lowBatteryDisabledSecs ... after the robot has sat disabled this long
 * @param lowBatteryHysteresisVolts ... and clears above lowBatteryVolts plus this margin
 */
public record RobotSetup(
        String robotName,
        RobotMode mode,
        boolean tuningMode,
        String expectedSerial,
        BuildInfo build,
        double lowBatteryVolts,
        double lowBatteryDisabledSecs,
        double lowBatteryHysteresisVolts) {

    /** Default low-battery threshold (volts), as on Hermit. */
    public static final double DEFAULT_LOW_BATTERY_VOLTS = 11.8;
    /** Default time disabled before the alert can turn on (seconds). */
    public static final double DEFAULT_LOW_BATTERY_DISABLED_SECS = 1.5;
    /** Default recovery margin above the threshold (volts). */
    public static final double DEFAULT_LOW_BATTERY_HYSTERESIS_VOLTS = 0.5;

    /**
     * A setup with the default low-battery thresholds.
     *
     * @param robotName name used in alerts
     * @param mode real, sim or replay
     * @param tuningMode tuning mode on or off
     * @param expectedSerial expected controller serial, or empty
     * @param build robot repo build facts
     */
    public RobotSetup(
            String robotName,
            RobotMode mode,
            boolean tuningMode,
            String expectedSerial,
            BuildInfo build) {
        this(
                robotName,
                mode,
                tuningMode,
                expectedSerial,
                build,
                DEFAULT_LOW_BATTERY_VOLTS,
                DEFAULT_LOW_BATTERY_DISABLED_SECS,
                DEFAULT_LOW_BATTERY_HYSTERESIS_VOLTS);
    }
}
