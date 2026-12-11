// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import com.ctre.phoenix6.StatusCode;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.util.Alert;

/** Small helpers for CTRE Phoenix 6 devices. */
public final class PhoenixUtil {
    private PhoenixUtil() {}

    /**
     * One sticky alert per step name. WPILib alert IDs are global and cannot be created twice in
     * one JVM, so a second drive built in a test reuses the first one's alert.
     */
    private static final Map<String, Alert> failureAlerts = new HashMap<>();

    /**
     * Runs a Phoenix call until it returns OK or the attempts run out. Config calls can fail once on
     * a busy bus at boot, so retrying avoids a robot that silently runs with default configs.
     *
     * <p>Prefer {@link #tryUntilOk(String, int, Supplier)}, which also makes a final failure loud.
     *
     * @param maxAttempts maximum number of attempts
     * @param command the Phoenix call, returning its status code
     * @return the last status code
     */
    public static StatusCode tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
        StatusCode status = StatusCode.OK;
        for (int i = 0; i < maxAttempts; i++) {
            status = command.get();
            if (status.isOK()) {
                break;
            }
        }
        return status;
    }

    /**
     * Runs a Phoenix call until it returns OK, and if every attempt fails raises a sticky
     * high-priority alert naming the step and reports the status code to the Driver Station. It
     * never throws: the robot still starts, but nobody misses that a device is on the wrong config.
     *
     * @param step what was attempted, naming the device, for example "Drive motor CAN 3: config"
     * @param maxAttempts maximum number of attempts
     * @param command the Phoenix call, returning its status code
     * @return the last status code
     */
    public static StatusCode tryUntilOk(
            String step, int maxAttempts, Supplier<StatusCode> command) {
        StatusCode status = tryUntilOk(maxAttempts, command);
        if (!status.isOK()) {
            String message =
                    step + " failed after " + maxAttempts + " tries (" + status.getName() + ").";
            Alert alert =
                    failureAlerts.computeIfAbsent(
                            step,
                            s -> new Alert("PhoenixConfig/" + s, message, Alert.Level.HIGH));
            alert.setText(message);
            alert.set(true);
            DriverStationErrors.reportError(message, false);
        }
        return status;
    }

    /**
     * The failure alert for a step, or null if that step has never failed. For tests.
     *
     * @param step the step name passed to {@link #tryUntilOk(String, int, Supplier)}
     * @return the alert, or null
     */
    static Alert failureAlertFor(String step) {
        return failureAlerts.get(step);
    }
}
