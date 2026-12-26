// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** {@link CanBusIOPhoenix}: refresh cadence, cached values, field mapping and failed reads. */
class CanBusIOPhoenixTest {
    /** Scripted status reads that count how often the bus is asked. */
    private static final class FakeReader implements Supplier<CanBusIOPhoenix.Reading> {
        CanBusIOPhoenix.Reading next = reading(true, 0.25, 1);
        int calls = 0;

        @Override
        public CanBusIOPhoenix.Reading get() {
            calls++;
            return next;
        }
    }

    private static CanBusIOPhoenix.Reading reading(boolean ok, double utilization, long busOff) {
        return new CanBusIOPhoenix.Reading(
                ok, ok ? "OK" : "RxTimeout", "ErrorActive", utilization, busOff, 2, 3, 4, 5, 6, 7);
    }

    @Test
    void readsOnFirstLoopThenEveryRefreshPeriod() {
        FakeReader reader = new FakeReader();
        CanBusIOPhoenix io = new CanBusIOPhoenix(reader);
        CanBusIO.CanBusIOInputs in = new CanBusIO.CanBusIOInputs();

        io.updateInputs(in);
        assertEquals(1, reader.calls, "first loop reads the bus");
        for (int i = 1; i < CanBusIOPhoenix.REFRESH_LOOPS; i++) {
            io.updateInputs(in);
        }
        assertEquals(1, reader.calls, "no read until the refresh period has passed");
        io.updateInputs(in);
        assertEquals(2, reader.calls, "second read one refresh period after the first");
    }

    @Test
    void repeatsCachedValuesBetweenRefreshes() {
        FakeReader reader = new FakeReader();
        CanBusIOPhoenix io = new CanBusIOPhoenix(reader);
        CanBusIO.CanBusIOInputs in = new CanBusIO.CanBusIOInputs();

        io.updateInputs(in);
        reader.next = reading(true, 0.9, 42);
        io.updateInputs(in);
        assertEquals(0.25, in.busUtilization, 1e-9, "cached value until the next refresh");
        assertEquals(1, in.busOffCount);

        for (int i = 2; i <= CanBusIOPhoenix.REFRESH_LOOPS; i++) {
            io.updateInputs(in);
        }
        assertEquals(0.9, in.busUtilization, 1e-9, "new value after the refresh");
        assertEquals(42, in.busOffCount);
    }

    @Test
    void mapsEveryField() {
        CanBusIOPhoenix io = new CanBusIOPhoenix(new FakeReader());
        CanBusIO.CanBusIOInputs in = new CanBusIO.CanBusIOInputs();
        io.updateInputs(in);

        assertTrue(in.available);
        assertEquals("OK", in.statusCode);
        assertEquals("ErrorActive", in.state);
        assertEquals(0.25, in.busUtilization, 1e-9);
        assertEquals(1, in.busOffCount);
        assertEquals(2, in.busErrorCount);
        assertEquals(3, in.txFullCount);
        assertEquals(4, in.arbitrationLostCount);
        assertEquals(5, in.restartCount);
        assertEquals(6, in.receiveErrorCount);
        assertEquals(7, in.transmitErrorCount);
    }

    @Test
    void failedReadIsLoggedUnavailableWithoutStaleValues() {
        FakeReader reader = new FakeReader();
        CanBusIOPhoenix io = new CanBusIOPhoenix(reader);
        CanBusIO.CanBusIOInputs in = new CanBusIO.CanBusIOInputs();
        io.updateInputs(in);
        assertTrue(in.available);

        reader.next = reading(false, 0.9, 42);
        for (int i = 1; i <= CanBusIOPhoenix.REFRESH_LOOPS; i++) {
            io.updateInputs(in);
        }
        assertFalse(in.available, "a failed read must not look like a healthy bus");
        assertEquals("RxTimeout", in.statusCode);
        assertEquals("", in.state);
        assertEquals(0.0, in.busUtilization, 1e-9);
        assertEquals(0, in.busOffCount);
        assertEquals(0, in.transmitErrorCount);
    }

    @Test
    void fromPhoenixUsesTheStatusCode() {
        CANBus.CANBusStatus status = new CANBus.CANBusStatus();
        status.Status = StatusCode.OK;
        status.BusUtilization = 0.5f;
        status.BusOffCount = 1;
        status.TxFullCount = 3;
        status.REC = 6;
        status.TEC = 7;
        CanBusIOPhoenix.Reading ok = CanBusIOPhoenix.fromPhoenix(status);
        assertTrue(ok.ok());
        assertEquals(0.5, ok.busUtilization(), 1e-6);
        assertEquals(1, ok.busOffCount());
        assertEquals(3, ok.txFullCount());
        assertEquals(6, ok.receiveErrorCount());
        assertEquals(7, ok.transmitErrorCount());

        status.Status = StatusCode.RxTimeout;
        CanBusIOPhoenix.Reading failed = CanBusIOPhoenix.fromPhoenix(status);
        assertFalse(failed.ok());
        assertEquals(String.valueOf(StatusCode.RxTimeout), failed.statusCode());
    }

    /** Every value of a failed read, not only the ones that usually matter. */
    @Test
    void nothingIsLeftFromTheReadBeforeAFailedOne() {
        FakeReader reader = new FakeReader();
        CanBusIOPhoenix io = new CanBusIOPhoenix(reader);
        CanBusIO.CanBusIOInputs in = new CanBusIO.CanBusIOInputs();
        io.updateInputs(in);
        reader.next = reading(false, 0.9, 42);
        for (int i = 1; i <= CanBusIOPhoenix.REFRESH_LOOPS; i++) {
            io.updateInputs(in);
        }
        assertEquals(0, in.busOffCount, "bus off");
        assertEquals(0, in.busErrorCount, "bus errors");
        assertEquals(0, in.txFullCount, "full transmit queue");
        assertEquals(0, in.arbitrationLostCount, "arbitration lost");
        assertEquals(0, in.restartCount, "restarts");
        assertEquals(0, in.receiveErrorCount, "receive errors");
        assertEquals(0, in.transmitErrorCount, "transmit errors");
    }

    /** Eight different numbers: two that changed places would show. */
    @Test
    void everyPhoenixFieldLandsInItsOwnPlace() {
        CANBus.CANBusStatus status = new CANBus.CANBusStatus();
        status.Status = StatusCode.OK;
        status.State = CANBus.CANState.BusOff;
        status.BusUtilization = 0.5f;
        status.BusOffCount = 1;
        status.BusErrorCount = 2;
        status.TxFullCount = 3;
        status.ArbitrationLostCount = 4;
        status.RestartCount = 5;
        status.REC = 6;
        status.TEC = 7;
        assertEquals(
                new CanBusIOPhoenix.Reading(true, "OK", "BusOff", 0.5, 1, 2, 3, 4, 5, 6, 7),
                CanBusIOPhoenix.fromPhoenix(status));
    }

    @Test
    void aStatusWithoutACodeIsAFailedRead() {
        CANBus.CANBusStatus status = new CANBus.CANBusStatus();
        status.Status = null;
        assertFalse(CanBusIOPhoenix.fromPhoenix(status).ok());
    }

    /** Often enough to see a fault begin, seldom enough not to load the CAN stack. */
    @Test
    void theBusIsReadAboutTwiceASecond() {
        double period = CanBusIOPhoenix.REFRESH_LOOPS * 0.02;
        assertTrue(period >= 0.4 && period <= 0.6, "every " + period + " s");
    }

    /** The bus that Phoenix simulates, asked the way a robot asks its own. */
    @Test
    void aRealBusObjectIsRead() {
        assertTrue(HAL.initialize());
        CanBusIO.CanBusIOInputs in = new CanBusIO.CanBusIOInputs();
        new CanBusIOPhoenix(new CANBus("")).updateInputs(in);
        assertTrue(in.available, in.statusCode);
        assertEquals("OK", in.statusCode);
    }
}
