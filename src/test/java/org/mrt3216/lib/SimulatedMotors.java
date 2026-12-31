// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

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

    /**
     * Sets how often a signal is sent, 0 to stop it. Repeated until it works: the simulated bus can
     * refuse to send a message ("Could not transmit CAN Frame", seen once on GitHub), as a real one
     * can, and robot code repeats its setup calls for the same reason.
     */
    public static void setRate(BaseStatusSignal signal, double rateHz) {
        long end = System.nanoTime() + (long) (START_LIMIT_SECS * 1e9);
        StatusCode status;
        do {
            status = signal.setUpdateFrequency(rateHz, CALL_TIMEOUT_SECS);
        } while (!status.isOK() && System.nanoTime() < end);
        assertTrue(status.isOK(), "could not set the rate of " + signal.getName() + ": " + status);
    }

    /**
     * Reads settings back from a device. Repeated until an answer comes: the simulated bus can lose
     * one ("CAN frame not received", seen twice on GitHub), as a real one can.
     */
    public static void readBack(Supplier<StatusCode> refresh) {
        long end = System.nanoTime() + (long) (START_LIMIT_SECS * 1e9);
        StatusCode status;
        do {
            status = refresh.get();
        } while (!status.isOK() && System.nanoTime() < end);
        assertTrue(status.isOK(), "could not read the settings: " + status);
    }

    /**
     * Writes settings to a device. Repeated until it says it took them, for the same reason as {@link
     * #setRate}.
     */
    public static void write(Supplier<StatusCode> apply) {
        long end = System.nanoTime() + (long) (START_LIMIT_SECS * 1e9);
        StatusCode status;
        do {
            status = apply.get();
        } while (!status.isOK() && System.nanoTime() < end);
        assertTrue(status.isOK(), "could not write the settings: " + status);
    }

    /**
     * Waits until {@code done} says yes, for a reading that has to arrive or a call that has to get
     * through: on a busy machine no fixed time is long enough. {@code done} may send the call again.
     */
    public static void await(String what, BooleanSupplier done) throws InterruptedException {
        long end = System.nanoTime() + (long) (START_LIMIT_SECS * 1e9);
        boolean yes = done.getAsBoolean();
        while (!yes && System.nanoTime() < end) {
            Thread.sleep(5);
            yes = done.getAsBoolean();
        }
        assertTrue(yes, "waited " + START_LIMIT_SECS + " s for " + what);
    }
}
