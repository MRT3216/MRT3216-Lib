// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import java.lang.reflect.Field;
import java.util.Map;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.drive.GyroIO.GyroIOInputs;
import org.wpilib.hardware.hal.HAL;

/**
 * Which Pigeon signal ends up in which gyro input, in which unit, and how often each is sent.
 * Phoenix simulates the Pigeon.
 */
class GyroIOPigeon2SignalsTest {
    private static final double RATE_HZ = 250.0;
    private static final double LIMIT_SECS = 10.0;
    private static final double G = 9.80665;

    private final CANBus bus = new CANBus("");
    private final GyroIOInputs inputs = new GyroIOInputs();
    private final PhoenixOdometryThread thread = new PhoenixOdometryThread(); // read by hand
    private Pigeon2 pigeon;
    private Pigeon2SimState sim;

    @BeforeEach
    void connect() {
        assertTrue(HAL.initialize());
        pigeon = new Pigeon2(37, bus);
        assertTrue(
                eventually(
                        () -> pigeon.getVersion(false).waitForUpdate(0.25, false).getStatus().isOK()),
                "simulated Pigeon never answered");
        sim = pigeon.getSimState();
    }

    @AfterEach
    void disconnect() {
        pigeon.close();
    }

    private GyroIOPigeon2 build() {
        return build(RATE_HZ);
    }

    private GyroIOPigeon2 build(double rateHz) {
        return new GyroIOPigeon2(
                new SwerveConfig(
                        bus, 37, null, null, null, null, null, 4.0, rateHz, true, 50.0, 5.0, 1.5,
                        null, null, null),
                pigeon,
                thread);
    }

    private static boolean eventually(BooleanSupplier condition) {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        while (!condition.getAsBoolean()) {
            if (System.nanoTime() > end) {
                return false;
            }
        }
        return true;
    }

    /** Runs robot loops, each with one odometry sample, until the inputs show it. */
    private boolean loopsUntil(GyroIOPigeon2 io, BooleanSupplier condition) {
        return eventually(
                () -> {
                    try {
                        thread.sampleOnce();
                    } catch (InterruptedException e) {
                        throw new AssertionError(e);
                    }
                    io.updateInputs(inputs);
                    return condition.getAsBoolean();
                });
    }

    private static boolean near(double value, double expected) {
        return Math.abs(value - expected) < 0.05;
    }

    /** Every signal the IO reads, and those that these tests put in the place of others. */
    private BaseStatusSignal[] signals() {
        return new BaseStatusSignal[] {
            pigeon.getYaw(false),
            pigeon.getAngularVelocityZWorld(false),
            pigeon.getPitch(false),
            pigeon.getRoll(false),
            pigeon.getAccelerationX(false),
            pigeon.getAccelerationY(false),
            pigeon.getAccelerationZ(false),
            pigeon.getGravityVectorX(false),
            pigeon.getGravityVectorY(false),
            pigeon.getGravityVectorZ(false),
            pigeon.getAngularVelocityXWorld(false),
            pigeon.getAngularVelocityYWorld(false),
            pigeon.getSupplyVoltage(false)
        };
    }

    private void setRates(double hz) {
        for (BaseStatusSignal signal : signals()) {
            SimulatedMotors.setRate(signal, hz);
        }
    }

    /** All different, so a swapped pair shows, and in degrees, so a missed conversion does too. */
    @Test
    void anglesAndTurnRateArriveInTheirOwnPlaceAndUnit() {
        GyroIOPigeon2 io = build();
        sim.setRawYaw(0.0);
        assertTrue(loopsUntil(io, () -> near(inputs.yawPosition.getDegrees(), 0.0)));
        sim.addYaw(30.0);
        sim.setPitch(10.0);
        sim.setRoll(-20.0);
        sim.setAngularVelocityX(5.0);
        sim.setAngularVelocityY(6.0);
        sim.setAngularVelocityZ(90.0);
        assertTrue(
                loopsUntil(
                        io,
                        () ->
                                near(inputs.yawPosition.getDegrees(), 30.0)
                                        && near(inputs.pitchPosition.getDegrees(), 10.0)
                                        && near(inputs.rollPosition.getDegrees(), -20.0)
                                        && near(inputs.yawVelocityRadPerSec, Math.PI / 2.0)
                                        && inputs.odometryYawPositions.length > 0
                                        && near(inputs.odometryYawPositions[0].getDegrees(), 30.0)),
                () ->
                        "yaw "
                                + inputs.yawPosition.getDegrees()
                                + ", pitch "
                                + inputs.pitchPosition.getDegrees()
                                + ", roll "
                                + inputs.rollPosition.getDegrees()
                                + ", turn rate "
                                + inputs.yawVelocityRadPerSec);
        assertTrue(inputs.connected);
        assertTrue(inputs.diagnosticsConnected);
        assertTrue(inputs.collisionSignalsValid);
    }

    /** The robot's heading starts at zero, wherever the Pigeon had counted to. */
    @Test
    void theYawIsZeroedWhenTheRobotStarts() {
        sim.setRawYaw(75.0);
        assertTrue(eventually(() -> near(Math.abs(pigeon.getYaw().getValueAsDouble()), 75.0)));
        GyroIOPigeon2 io = build();
        assertTrue(
                loopsUntil(io, () -> near(inputs.yawPosition.getDegrees(), 0.0)),
                () -> "yaw " + inputs.yawPosition.getDegrees());
    }

    /** The Pigeon sends its yaw as often as the odometry thread takes a sample. */
    @Test
    void theYawIsSentAtTheOdometryRate() {
        setRates(0.0); // a frame keeps the highest rate asked of it
        setRates(10.0);
        build(100.0); // not the thread's own default
        assertEquals(100.0, thread.getFrequencyHz(), "the thread samples at the same rate");
        assertEquals(100.0, pigeon.getYaw(false).getAppliedUpdateFrequency(), 1.0);
    }

    /** Old pitch, roll and acceleration must not count as evidence about the mount, or as a hit. */
    @Test
    void readingsThatStopArrivingAreMarkedAndThenCountAgain() {
        GyroIOPigeon2 io = build();
        assertTrue(loopsUntil(io, () -> inputs.diagnosticsConnected && inputs.collisionSignalsValid));
        setRates(0.0);
        assertTrue(loopsUntil(io, () -> !inputs.diagnosticsConnected && !inputs.collisionSignalsValid));
        setRates(RATE_HZ);
        assertTrue(loopsUntil(io, () -> inputs.diagnosticsConnected && inputs.collisionSignalsValid));
    }

    /** Phoenix does not simulate the accelerometer, so the names must do for where values come from. */
    @Test
    void accelerationAndGravityComeFromTheSignalsOfTheirOwnAxis() throws Exception {
        GyroIOPigeon2 io = build();
        Map<String, String> sources =
                Map.of(
                        "accelX", "AccelerationX",
                        "accelY", "AccelerationY",
                        "gravityX", "GravityVectorX",
                        "gravityY", "GravityVectorY",
                        "collisionAccelX", "AccelerationX",
                        "collisionAccelY", "AccelerationY",
                        "collisionAccelZ", "AccelerationZ",
                        "collisionGravityX", "GravityVectorX",
                        "collisionGravityY", "GravityVectorY",
                        "collisionGravityZ", "GravityVectorZ");
        for (Map.Entry<String, String> source : sources.entrySet()) {
            BaseStatusSignal signal = (BaseStatusSignal) field(source.getKey()).get(io);
            assertEquals(source.getValue(), signal.getName(), source.getKey());
        }
    }

    /**
     * What becomes of each of those values. Signals that Phoenix does simulate stand in for them,
     * with six different readings.
     */
    @Test
    void gravityIsTakenOutForTheMountCheckAndKeptForTheCollisionCheck() throws Exception {
        GyroIOPigeon2 io = build();
        sim.setPitch(3.0);
        sim.setRoll(1.0);
        sim.setAngularVelocityX(7.0);
        sim.setAngularVelocityY(2.0);
        sim.setAngularVelocityZ(40.0);
        sim.setSupplyVoltage(12.0);
        field("accelX").set(io, pigeon.getPitch(false));
        field("gravityX").set(io, pigeon.getRoll(false));
        field("accelY").set(io, pigeon.getAngularVelocityXWorld(false));
        field("gravityY").set(io, pigeon.getAngularVelocityYWorld(false));
        field("collisionAccelX").set(io, pigeon.getPitch(false));
        field("collisionAccelY").set(io, pigeon.getRoll(false));
        field("collisionAccelZ").set(io, pigeon.getAngularVelocityXWorld(false));
        field("collisionGravityX").set(io, pigeon.getAngularVelocityYWorld(false));
        field("collisionGravityY").set(io, pigeon.getAngularVelocityZWorld(false));
        field("collisionGravityZ").set(io, pigeon.getSupplyVoltage(false));
        setRates(RATE_HZ);
        assertTrue(
                loopsUntil(
                        io,
                        () ->
                                near(inputs.accelXMetersPerSecSq / G, 3.0 - 1.0)
                                        && near(inputs.accelYMetersPerSecSq / G, 7.0 - 2.0)),
                () -> inputs.accelXMetersPerSecSq + ", " + inputs.accelYMetersPerSecSq);
        assertTrue(
                loopsUntil(
                        io,
                        () ->
                                near(inputs.accelXG, 3.0)
                                        && near(inputs.accelYG, 1.0)
                                        && near(inputs.accelZG, 7.0)
                                        && near(inputs.gravityXG, 2.0)
                                        && near(inputs.gravityYG, 40.0)
                                        && near(inputs.gravityZG, 12.0)),
                () ->
                        String.join(
                                ", ",
                                "" + inputs.accelXG,
                                "" + inputs.accelYG,
                                "" + inputs.accelZG,
                                "" + inputs.gravityXG,
                                "" + inputs.gravityYG,
                                "" + inputs.gravityZG));
    }

    private static Field field(String name) throws NoSuchFieldException {
        Field field = GyroIOPigeon2.class.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }
}
