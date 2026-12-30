// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import org.wpilib.util.Alert;

/**
 * Tracks whether one motor's position can still be trusted after it was homed.
 *
 * <p>A TalonFX that browns out keeps its flash config but restarts its position from the boot value
 * and drops its status-signal rates back to defaults, while its {@code connected} flag comes back
 * true. Nothing else notices. The IO reads the motor's reset flag into the logged {@code
 * resetOccurred} input ({@link MotorInputs}); this class makes the decision from that logged input,
 * so a replayed log gives the same answer. It only reads and flags: it never changes motor output.
 * A mechanism that wants to act (stop trusting a position, re-home) reads {@link #isHomed()}.
 *
 * <p>Call {@link #update(boolean)} once per loop with the logged flag, {@link #markHomed()} when a
 * homing routine finishes, and {@link #takeReapplyRequest(boolean)} to learn when to re-send the
 * status-signal rates.
 */
public class MotorResetMonitor {
    private final Alert alert; // null when the caller raises its own alert
    private boolean homed = false;
    private boolean positionLost = false;
    private boolean reapplyPending = false;
    private int resetCount = 0;

    /** A monitor with no alert of its own: the caller reads {@link #positionLost()} and alerts. */
    public MotorResetMonitor() {
        alert = null;
    }

    /**
     * A monitor that raises an alert when a motor reboots after homing.
     *
     * @param name motor name for the alert group, for example {@code "Intake/Pivot"}. Alerts are
     *     global by name, so use one monitor per name.
     */
    public MotorResetMonitor(String name) {
        alert =
                new Alert(
                        name + "/Reset",
                        "Motor " + name + " rebooted after homing. Its position is no longer trusted; re-home.",
                        Alert.Level.HIGH);
    }

    /**
     * Feeds one loop's logged reset flag.
     *
     * @param resetOccurred the logged {@code resetOccurred} input for this loop
     */
    public void update(boolean resetOccurred) {
        if (resetOccurred) {
            resetCount++;
            reapplyPending = true;
            if (homed) {
                homed = false;
                positionLost = true;
            }
        }
        setAlert(positionLost);
    }

    /** Call when homing finishes. Clears the lost-position state and the alert. */
    public void markHomed() {
        homed = true;
        positionLost = false;
        setAlert(false);
    }

    /** Call when homing failed: the position is not trusted until the next {@link #markHomed()}. */
    public void markLost() {
        homed = false;
        positionLost = true;
        setAlert(true);
    }

    private void setAlert(boolean active) {
        if (alert != null) {
            alert.set(active);
        }
    }

    /** True when the motor was homed and has not reset since. False before homing or after a reset. */
    public boolean isHomed() {
        return homed;
    }

    /** True from a reset after homing, or {@link #markLost()}, until the next {@link #markHomed()}. */
    public boolean positionLost() {
        return positionLost;
    }

    /** Number of resets seen since this monitor was created. */
    public int resetCount() {
        return resetCount;
    }

    /**
     * Returns true once per reset, and only while the robot is disabled, so the caller re-sends the
     * status-signal rates then. Re-sending blocks on CAN replies, which must not happen while enabled.
     *
     * @param robotDisabled whether the robot is disabled right now
     */
    public boolean takeReapplyRequest(boolean robotDisabled) {
        if (reapplyPending && robotDisabled) {
            reapplyPending = false;
            return true;
        }
        return false;
    }
}
