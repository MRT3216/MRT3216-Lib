// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.TalonFX;

/** Start-up for tests that use the motors Phoenix simulates. */
public final class SimulatedMotors {
    /** Longest a simulated motor may take to answer for the first time, seconds. */
    private static final double START_LIMIT_SECS = 10.0;

    /** Give Phoenix calls this long in tests; the default 0.1 s is too short on a busy machine. */
    public static final double CALL_TIMEOUT_SECS = 2.0;

    private SimulatedMotors() {}

    /**
     * Waits until the motor really answers. The simulated CAN bus starts with the first device in
     * the JVM, and on a slow machine a call made right after the constructor times out.
     */
    public static TalonFX awaitAnswer(TalonFX motor) {
        long end = System.nanoTime() + (long) (START_LIMIT_SECS * 1e9);
        StatusCode status;
        do {
            status = motor.getVersion(false).waitForUpdate(0.25, false).getStatus();
        } while (!status.isOK() && System.nanoTime() < end);
        assertTrue(
                status.isOK(),
                "simulated Talon FX " + motor.getDeviceID() + " never answered: " + status);
        return motor;
    }
}
