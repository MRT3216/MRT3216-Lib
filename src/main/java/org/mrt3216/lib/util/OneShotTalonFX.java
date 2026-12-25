// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.TalonFX;

/**
 * A TalonFX whose commands are each sent once, by the call that gives them, instead of being repeated
 * by Phoenix in the background. Use it for every motor that changes control type (say, from a speed to
 * zero output).
 *
 * <p>Why: about 3 s after Phoenix starts, one of its own threads sends every motor's current command
 * again. If robot code changes the control type at that moment, Phoenix goes on repeating the old
 * command beside the new one for good, and the motor follows the old one while {@code setControl}
 * returns OK. Seen in simulation with Phoenix 26.3.0, 26.70.0-alpha-2 and 27.0.0-beta-1. A command that
 * is sent once is never repeated, so there is nothing to get stuck. CTRE's own swerve sends its
 * commands this way too.
 *
 * <p>The motor stops by itself about 0.1 s after its last command. So:
 *
 * <ul>
 *   <li>Call {@link #keepAlive} once per robot loop. It repeats the last command if the loop gave none,
 *       so a motor still holds a command that was given only once.
 *   <li>If the robot loop stalls for longer than 0.1 s, the motor goes to its neutral mode until the
 *       loop runs again. A normal TalonFX would blindly go on with its last command.
 * </ul>
 */
public class OneShotTalonFX extends TalonFX {
    private ControlRequest lastRequest;
    private boolean sentSinceKeepAlive = false;

    public OneShotTalonFX(int deviceId, CANBus canBus) {
        super(deviceId, canBus);
    }

    /** Every {@code setControl} ends here, also those that YAMS calls. */
    @Override
    protected synchronized StatusCode setControlPrivate(ControlRequest request) {
        lastRequest = request;
        sentSinceKeepAlive = true;
        return super.setControlPrivate(request.withUpdateFreqHz(0.0));
    }

    /** Repeats the last command if none was given since the last call. Call it once per robot loop. */
    public synchronized void keepAlive() {
        if (!sentSinceKeepAlive && lastRequest != null) {
            setControlPrivate(lastRequest);
        }
        sentSinceKeepAlive = false;
    }
}
