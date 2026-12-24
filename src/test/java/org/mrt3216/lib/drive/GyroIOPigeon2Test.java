// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.SimulatedMotors.CALL_TIMEOUT_SECS;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO.GyroIOInputs;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.units.measure.AngularVelocity;

/** {@link GyroIOPigeon2} when the Pigeon goes silent. Phoenix simulates the Pigeon. */
class GyroIOPigeon2Test {
    private static final int PIGEON_ID = 30;
    private static final double RATE_HZ = 250.0;
    private static final double LIMIT_SECS = 10.0;

    /**
     * Phoenix keeps a silent signal's status OK for some tenths of a second. The yaw rate and the yaw
     * samples must stop counting before that, on age, and count again when the Pigeon is back.
     */
    @Test
    void aSilentPigeonsOldReadingsStopCountingOnAge() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        try (Pigeon2 pigeon = new Pigeon2(PIGEON_ID, bus)) {
            awaitAnswer(pigeon);
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            GyroIOPigeon2 io = new GyroIOPigeon2(config(bus), pigeon, thread);
            GyroIOInputs inputs = new GyroIOInputs();
            loopUntilFresh(io, thread, inputs);
            assertTrue(inputs.connected);

            setRates(pigeon, 0.0); // 0 stops the frames
            StatusSignal<AngularVelocity> rate = pigeon.getAngularVelocityZWorld();
            double age;
            long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
            do {
                thread.sampleOnce();
                // Read first: the age only grows, so the inputs below are at least this old.
                age = rate.refresh(false).getTimestamp().getLatency();
                io.updateInputs(inputs);
                if (age > GyroIOPigeon2.MAX_YAW_RATE_AGE_SECS) {
                    assertFalse(inputs.yawVelocityValid, "used a yaw rate " + age + " s old");
                    assertEquals(
                            0, inputs.odometryYawPositions.length, "used yaw samples " + age + " s old");
                }
            } while (age < 0.25 && System.nanoTime() < end);
            assertTrue(age >= 0.25, "the Pigeon never went silent");

            setRates(pigeon, RATE_HZ);
            loopUntilFresh(io, thread, inputs);
        }
    }

    private static void loopUntilFresh(
            GyroIOPigeon2 io, PhoenixOdometryThread thread, GyroIOInputs inputs)
            throws InterruptedException {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        do {
            thread.sampleOnce();
            io.updateInputs(inputs);
        } while (!(inputs.yawVelocityValid && inputs.odometryYawPositions.length > 0)
                && System.nanoTime() < end);
        assertTrue(inputs.yawVelocityValid, "the yaw rate never counted");
        assertTrue(inputs.odometryYawPositions.length > 0, "the yaw samples never counted");
    }

    /**
     * Every signal the IO reads, because several share one CAN frame. One at a time: a frame keeps the
     * highest rate asked of it, and one call for all of them leaves it running.
     */
    private static void setRates(Pigeon2 pigeon, double hz) {
        BaseStatusSignal[] signals = {
            pigeon.getYaw(false),
            pigeon.getAngularVelocityZWorld(false),
            pigeon.getPitch(false),
            pigeon.getRoll(false),
            pigeon.getAccelerationX(false),
            pigeon.getAccelerationY(false),
            pigeon.getAccelerationZ(false),
            pigeon.getGravityVectorX(false),
            pigeon.getGravityVectorY(false),
            pigeon.getGravityVectorZ(false)
        };
        for (BaseStatusSignal signal : signals) {
            StatusCode status = signal.setUpdateFrequency(hz, CALL_TIMEOUT_SECS);
            assertTrue(status.isOK(), signal.getName() + " rate: " + status);
        }
    }

    /** The simulated CAN bus starts with the first device, and can take a while on a slow machine. */
    private static void awaitAnswer(Pigeon2 pigeon) {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        StatusCode status;
        do {
            status = pigeon.getVersion(false).waitForUpdate(0.25, false).getStatus();
        } while (!status.isOK() && System.nanoTime() < end);
        assertTrue(status.isOK(), "simulated Pigeon never answered: " + status);
    }

    private static SwerveConfig config(CANBus bus) {
        return new SwerveConfig(
                bus, PIGEON_ID, null, null, null, null, null, 4.0, RATE_HZ, true, 50.0, 5.0, 1.5, null,
                null, null);
    }
}
