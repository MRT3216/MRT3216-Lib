// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.CANBus;

/**
 * Reads the status of a Phoenix {@link CANBus}. The same call serves a CANivore and a Systemcore
 * CAN port: pass the bus object the robot already builds for its drive devices ({@code
 * SwerveConfig.canBus()}).
 *
 * <p>The status call goes to the CAN stack, so it runs every {@value #REFRESH_LOOPS} loops (about
 * twice a second) and the last values are repeated in between.
 */
public class CanBusIOPhoenix implements CanBusIO {
    static final int REFRESH_LOOPS = 25;

    private final CANBus bus;
    private int loopsSinceRefresh = REFRESH_LOOPS;
    private final CanBusIOInputs last = new CanBusIOInputs();

    public CanBusIOPhoenix(CANBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(CanBusIOInputs inputs) {
        if (loopsSinceRefresh >= REFRESH_LOOPS) {
            loopsSinceRefresh = 0;
            CANBus.CANBusStatus status = bus.getStatus();
            last.available = true;
            last.state = String.valueOf(status.State);
            last.busUtilization = status.BusUtilization;
            last.busOffCount = status.BusOffCount;
            last.busErrorCount = status.BusErrorCount;
            last.txFullCount = status.TxFullCount;
            last.arbitrationLostCount = status.ArbitrationLostCount;
            last.restartCount = status.RestartCount;
            last.receiveErrorCount = status.REC;
            last.transmitErrorCount = status.TEC;
        }
        loopsSinceRefresh++;
        inputs.available = last.available;
        inputs.state = last.state;
        inputs.busUtilization = last.busUtilization;
        inputs.busOffCount = last.busOffCount;
        inputs.busErrorCount = last.busErrorCount;
        inputs.txFullCount = last.txFullCount;
        inputs.arbitrationLostCount = last.arbitrationLostCount;
        inputs.restartCount = last.restartCount;
        inputs.receiveErrorCount = last.receiveErrorCount;
        inputs.transmitErrorCount = last.transmitErrorCount;
    }
}
