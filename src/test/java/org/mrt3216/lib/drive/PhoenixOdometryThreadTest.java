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
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;

/**
 * {@link PhoenixOdometryThread} when something breaks: a device that stops sending, and a read that
 * throws. Phoenix simulates the motors, so this needs no CAN hardware.
 */
class PhoenixOdometryThreadTest {
    private static final int MOTORS = 9; // as on a robot: 8 swerve motors and a gyro
    private static final double RATE_HZ = 250.0;

    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize());
    }

    @Test
    void aSilentDeviceDoesNotAgeTheSamples() {
        CANBus bus = new CANBus("");
        TalonFX[] talons = new TalonFX[MOTORS];
        BaseStatusSignal[] signals = new BaseStatusSignal[MOTORS];
        try {
            for (int i = 0; i < MOTORS; i++) {
                talons[i] = new TalonFX(40 + i, bus);
                SimulatedMotors.awaitAnswer(talons[i]);
                signals[i] = talons[i].getPosition();
                assertTrue(signals[i].setUpdateFrequency(RATE_HZ, CALL_TIMEOUT_SECS).isOK());
            }
            waitSeconds(0.3, signals);
            BaseStatusSignal silent = signals[MOTORS - 1];
            // Not judged on the last 8 ms read above, which a busy machine can miss.
            assertTrue(BaseStatusSignal.waitForAll(CALL_TIMEOUT_SECS, signals).isOK());
            assertTrue(silent.getStatus().isOK(), "every device is sending");

            StatusCode stopped = talons[MOTORS - 1].getPosition(false).setUpdateFrequency(0.0, CALL_TIMEOUT_SECS);
            assertTrue(stopped.isOK());
            waitSeconds(1.5, signals);

            double silentAge = silent.getTimestamp().getLatency();
            assertTrue(silentAge > 1.0, "the last device really went silent, age " + silentAge);
            // 0 means that no signal was fresh, which a busy machine can cause for a moment.
            double age = 0.0;
            for (long end = System.nanoTime() + 2_000_000_000L; age == 0.0 && System.nanoTime() < end; ) {
                BaseStatusSignal.waitForAll(2.0 / RATE_HZ, signals);
                age = PhoenixOdometryThread.averageFreshLatency(signals);
            }
            assertTrue(age > 0.0, "the devices that still send did not count");
            assertTrue(
                    age <= PhoenixOdometryThread.MAX_SIGNAL_AGE_SECS,
                    "samples were stamped " + age + " s in the past");
        } finally {
            for (TalonFX talon : talons) {
                if (talon != null) {
                    talon.close();
                }
            }
        }
    }

    /**
     * What the thread hands the drive when one motor goes quiet: its own samples are marked bad, the
     * other motor's stay good, and the sample times stay current. When it answers again, only the
     * samples taken from then on are good.
     */
    @Test
    void eachSampleSaysWhetherItsMotorWasAnswering() throws InterruptedException {
        CANBus bus = new CANBus("");
        try (TalonFX live = new TalonFX(50, bus);
                TalonFX faulty = new TalonFX(51, bus)) {
            StatusSignal<Angle> livePosition = SimulatedMotors.awaitAnswer(live).getPosition();
            StatusSignal<Angle> faultyPosition = SimulatedMotors.awaitAnswer(faulty).getPosition();
            assertTrue(livePosition.setUpdateFrequency(RATE_HZ, CALL_TIMEOUT_SECS).isOK());
            assertTrue(faultyPosition.setUpdateFrequency(RATE_HZ, CALL_TIMEOUT_SECS).isOK());
            assertTrue(
                    BaseStatusSignal.waitForAll(CALL_TIMEOUT_SECS, livePosition, faultyPosition).isOK());

            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            thread.registerSignal(livePosition);
            thread.registerSignal(faultyPosition);
            Queue<Boolean> liveGood = thread.makeArrivingQueue(livePosition);
            Queue<Boolean> bothGood = thread.makeArrivingQueue(livePosition, faultyPosition);
            Queue<Double> timestamps = thread.makeTimestampQueue();

            sampleUntil(thread, bothGood, true, liveGood, timestamps);

            assertTrue(faulty.getPosition(false).setUpdateFrequency(0.0, CALL_TIMEOUT_SECS).isOK());
            sampleUntil(thread, bothGood, false, liveGood, timestamps);
            int samples = 0;
            int liveSamples = 0;
            for (long end = System.nanoTime() + 1_000_000_000L; System.nanoTime() < end; ) {
                thread.sampleOnce();
                assertFalse(bothGood.remove(), "a quiet motor counted as answering");
                samples++;
                liveSamples += liveGood.remove() ? 1 : 0;
                double age = Timer.getMonotonicTimestamp() - timestamps.remove();
                assertTrue(age < 0.1, "a sample was stamped " + age + " s in the past");
            }
            assertTrue(
                    liveSamples > samples / 2,
                    "the quiet motor spoiled the other: " + liveSamples + " good of " + samples);

            // Back in the middle of a robot loop: the queue holds bad samples, then good ones.
            thread.sampleOnce();
            assertTrue(faulty.getPosition(false).setUpdateFrequency(RATE_HZ, CALL_TIMEOUT_SECS).isOK());
            assertFalse(bothGood.remove(), "the sample taken before the motor was back");
            sampleUntil(thread, bothGood, true, liveGood, timestamps);
        }
    }

    /** Takes samples until {@code queue} gives {@code wanted}; empties the other queues. */
    private static void sampleUntil(
            PhoenixOdometryThread thread, Queue<Boolean> queue, boolean wanted, Queue<?>... others)
            throws InterruptedException {
        long end = System.nanoTime() + 5_000_000_000L;
        boolean got;
        do {
            thread.sampleOnce();
            got = queue.remove();
            for (Queue<?> other : others) {
                other.clear();
            }
        } while (got != wanted && System.nanoTime() < end);
        assertEquals(wanted, got);
    }

    /** Reads the signals the way the thread does. */
    private static void waitSeconds(double seconds, BaseStatusSignal[] signals) {
        long end = System.nanoTime() + (long) (seconds * 1e9);
        while (System.nanoTime() < end) {
            BaseStatusSignal.waitForAll(2.0 / RATE_HZ, signals);
        }
    }

    @Test
    void onlyFreshSignalsCount() {
        assertTrue(PhoenixOdometryThread.isFresh(true, 0.004));
        assertFalse(PhoenixOdometryThread.isFresh(true, 0.5), "old, whatever the status says");
        assertFalse(PhoenixOdometryThread.isFresh(false, 0.004), "failed read");
        assertFalse(PhoenixOdometryThread.isFresh(true, Double.NaN));
    }

    @Test
    void theAverageLeavesOutOldAndFailedReads() {
        boolean[] statusOk = {true, true, false, true, true};
        double[] ages = {0.004, 0.5, 0.012, 0.010, Double.NaN};
        assertEquals(0.007, PhoenixOdometryThread.averageFreshLatency(statusOk, ages), 1e-12);
    }

    @Test
    void theAverageIsZeroWhenNothingIsFresh() {
        boolean[] statusOk = {true, false};
        double[] ages = {0.5, 0.004};
        assertEquals(0.0, PhoenixOdometryThread.averageFreshLatency(statusOk, ages));
        assertEquals(0.0, PhoenixOdometryThread.averageFreshLatency(new boolean[0], new double[0]));
    }

    /**
     * The first signal reads fine and the second one throws. The good value of that sample must go
     * too: kept, it would pair every later reading with one from another moment.
     */
    @Test
    void aReadThatThrowsSkipsOneSampleAndTheThreadGoesOn() throws InterruptedException {
        PhoenixOdometryThread thread = PhoenixOdometryThread.getInstance();
        AtomicInteger goodReads = new AtomicInteger();
        AtomicInteger faultyReads = new AtomicInteger();
        // Both return the number of the read, so values of one sample are equal.
        Queue<Double> goodValues = thread.registerSignal(() -> goodReads.getAndIncrement());
        Queue<Double> faultyValues =
                thread.registerSignal(
                        () -> {
                            int read = faultyReads.getAndIncrement();
                            if (read == 0) {
                                throw new IllegalStateException("simulated read error");
                            }
                            return read;
                        });
        Queue<Double> timestamps = thread.makeTimestampQueue();
        thread.start();

        long deadline = System.nanoTime() + 3_000_000_000L;
        while (faultyReads.get() < 5 && System.nanoTime() < deadline) {
            Thread.sleep(5);
        }
        assertTrue(thread.isAlive());
        PhoenixOdometryThread.ODOMETRY_LOCK.lock();
        try {
            assertFalse(timestamps.isEmpty(), "no sample after the error");
            assertEquals(List.copyOf(faultyValues), List.copyOf(goodValues), "samples do not match");
            assertEquals(timestamps.size(), goodValues.size());
            assertEquals(1.0, goodValues.peek(), "the sample with the error was kept");
        } finally {
            PhoenixOdometryThread.ODOMETRY_LOCK.unlock();
        }
    }
}
