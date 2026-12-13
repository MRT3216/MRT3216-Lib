// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.CANBus;
import java.util.function.Supplier;

/**
 * Reads the status of a Phoenix {@link CANBus}. The same call serves a CANivore and a Systemcore
 * CAN port: pass the bus object the robot already builds for its drive devices ({@code
 * SwerveConfig.canBus()}).
 *
 * <p>The status call goes to the CAN stack, so it runs every {@value #REFRESH_LOOPS} loops (about
 * twice a second) and the last values are repeated in between. A failed read logs {@code
 * available=false}, zeroed values and the failing status code, never the previous reading.
 */
public class CanBusIOPhoenix implements CanBusIO {
    static final int REFRESH_LOOPS = 25;

    /** One status read, independent of Phoenix types so tests can script it. */
    record Reading(
            boolean ok,
            String statusCode,
            String state,
            double busUtilization,
            long busOffCount,
            long busErrorCount,
            long txFullCount,
            long arbitrationLostCount,
            long restartCount,
            int receiveErrorCount,
            int transmitErrorCount) {}

    private final Supplier<Reading> reader;
    private int loopsSinceRefresh = REFRESH_LOOPS;
    private final CanBusIOInputs last = new CanBusIOInputs();

    public CanBusIOPhoenix(CANBus bus) {
        this(() -> fromPhoenix(bus.getStatus()));
    }

    /** Test seam: reads come from {@code reader} instead of a real bus. */
    CanBusIOPhoenix(Supplier<Reading> reader) {
        this.reader = reader;
    }

    /** Maps a Phoenix status to a {@link Reading}; {@code ok} is the status code's {@code isOK()}. */
    static Reading fromPhoenix(CANBus.CANBusStatus status) {
        return new Reading(
                status.Status != null && status.Status.isOK(),
                String.valueOf(status.Status),
                String.valueOf(status.State),
                status.BusUtilization,
                status.BusOffCount,
                status.BusErrorCount,
                status.TxFullCount,
                status.ArbitrationLostCount,
                status.RestartCount,
                status.REC,
                status.TEC);
    }

    @Override
    public void updateInputs(CanBusIOInputs inputs) {
        if (loopsSinceRefresh >= REFRESH_LOOPS) {
            loopsSinceRefresh = 0;
            store(reader.get());
        }
        loopsSinceRefresh++;
        inputs.available = last.available;
        inputs.statusCode = last.statusCode;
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

    private void store(Reading r) {
        last.statusCode = r.statusCode();
        if (!r.ok()) {
            // Don't log a failed read as a healthy bus: no values, only the failure.
            last.available = false;
            last.state = "";
            last.busUtilization = 0.0;
            last.busOffCount = 0;
            last.busErrorCount = 0;
            last.txFullCount = 0;
            last.arbitrationLostCount = 0;
            last.restartCount = 0;
            last.receiveErrorCount = 0;
            last.transmitErrorCount = 0;
            return;
        }
        last.available = true;
        last.state = r.state();
        last.busUtilization = r.busUtilization();
        last.busOffCount = r.busOffCount();
        last.busErrorCount = r.busErrorCount();
        last.txFullCount = r.txFullCount();
        last.arbitrationLostCount = r.arbitrationLostCount();
        last.restartCount = r.restartCount();
        last.receiveErrorCount = r.receiveErrorCount();
        last.transmitErrorCount = r.transmitErrorCount();
    }
}
