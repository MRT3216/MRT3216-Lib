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
import java.util.ArrayList;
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
                SimulatedMotors.setRate(signals[i], RATE_HZ);
            }
            waitSeconds(0.3, signals);
            BaseStatusSignal silent = signals[MOTORS - 1];
            // Not judged on the last 8 ms read above, which a busy machine can miss.
            assertTrue(BaseStatusSignal.waitForAll(CALL_TIMEOUT_SECS, signals).isOK());
            assertTrue(silent.getStatus().isOK(), "every device is sending");

            SimulatedMotors.setRate(talons[MOTORS - 1].getPosition(false), 0.0);
            waitSeconds(1.5, signals);

            double silentAge = silent.getTimestamp().getLatency();
            assertTrue(silentAge > 1.0, "the last device really went silent, age " + silentAge);
            // NaN means that no signal was fresh, which a busy machine can cause for a moment.
            double age = Double.NaN;
            for (long end = System.nanoTime() + 2_000_000_000L; Double.isNaN(age) && System.nanoTime() < end; ) {
                BaseStatusSignal.waitForAll(2.0 / RATE_HZ, signals);
                age = averageLatency(signals);
            }
            assertFalse(Double.isNaN(age), "the devices that still send did not count");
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
            SimulatedMotors.setRate(livePosition, RATE_HZ);
            SimulatedMotors.setRate(faultyPosition, RATE_HZ);
            assertTrue(
                    BaseStatusSignal.waitForAll(CALL_TIMEOUT_SECS, livePosition, faultyPosition).isOK());

            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            thread.registerSignal(livePosition);
            thread.registerSignal(faultyPosition);
            Queue<Boolean> liveGood = thread.makeArrivingQueue(livePosition);
            Queue<Boolean> bothGood = thread.makeArrivingQueue(livePosition, faultyPosition);
            Queue<Boolean> faultyGood = thread.makeArrivingQueue(faultyPosition); // knows of no other
            Queue<Double> timestamps = thread.makeTimestampQueue();

            sampleUntil(thread, bothGood, true, liveGood, faultyGood, timestamps);

            SimulatedMotors.setRate(faulty.getPosition(false), 0.0);
            // Late while the other answers: bad at once, not only when it is too old.
            long limit = System.nanoTime() + 5_000_000_000L;
            boolean good = true;
            while (good && System.nanoTime() < limit) {
                thread.sampleOnce();
                good = bothGood.remove();
                boolean onlyOneLate =
                        faultyPosition.getStatus() == StatusCode.CanMessageStale
                                && livePosition.getStatus().isOK();
                assertFalse(good && onlyOneLate, "one late motor counted");
                assertFalse(faultyGood.remove() && onlyOneLate, "one late motor counted by itself");
                liveGood.clear();
                timestamps.clear();
            }
            assertFalse(good);
            // At least a second, and longer when a busy machine lets the live motor's frames come late.
            int liveSamples = 0;
            int answers = 0; // how often the motor itself was answering, read past the thread
            StatusSignal<Angle> direct = livePosition.clone();
            long start = System.nanoTime();
            while (System.nanoTime() - start < 1_000_000_000L
                    || (liveSamples < 50 && System.nanoTime() - start < 10_000_000_000L)) {
                direct.refresh(false);
                if (direct.getStatus().isOK()
                        && direct.getTimestamp().getLatency()
                                <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                    answers++;
                }
                // While both are late it counts as a pause of the bus, but only until it is too old
                double quietAge = faultyPosition.getTimestamp().getLatency();
                thread.sampleOnce();
                boolean pause =
                        quietAge <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS
                                && livePosition.getStatus() == StatusCode.CanMessageStale;
                assertFalse(bothGood.remove() && !pause, "a quiet motor counted as answering");
                boolean liveWasGood = liveGood.remove();
                liveSamples += liveWasGood ? 1 : 0;
                // Its age only grew since the sample, so if it is fresh now, it was then.
                double liveAge = livePosition.getTimestamp().getLatency();
                if (livePosition.getStatus().isOK()
                        && liveAge <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                    assertTrue(liveWasGood, "the quiet motor spoiled the other, " + liveAge + " s old");
                }
                double age = Timer.getMonotonicTimestamp() - timestamps.remove();
                assertTrue(age < 0.1, "a sample was stamped " + age + " s in the past");
            }
            assertTrue(liveSamples >= 50, "only " + liveSamples + " good samples of the live motor");
            assertTrue(liveSamples > answers / 2, liveSamples + " good, but it answered " + answers);

            // Back in the middle of a robot loop: the queue holds bad samples, then good ones.
            thread.sampleOnce();
            SimulatedMotors.setRate(faulty.getPosition(false), RATE_HZ);
            assertFalse(bothGood.remove(), "the sample taken before the motor was back");
            sampleUntil(thread, bothGood, true, liveGood, faultyGood, timestamps);
        }
    }

    /**
     * The bus pauses: every device is late at once. Phoenix soon calls the readings stale, but they are
     * the last true ones, so they count until they are too old. The distance would be lost otherwise.
     * One device that is late while another answers gets none of that time.
     */
    @Test
    void aPauseOfTheWholeBusCountsUntilTheReadingsAreTooOld() throws InterruptedException {
        CANBus bus = new CANBus("");
        try (TalonFX first = new TalonFX(9, bus);
                TalonFX second = new TalonFX(10, bus)) {
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            List<StatusSignal<Angle>> positions = new ArrayList<>();
            for (TalonFX talon : List.of(first, second)) {
                StatusSignal<Angle> position = SimulatedMotors.awaitAnswer(talon).getPosition();
                SimulatedMotors.setRate(position, RATE_HZ);
                thread.registerSignal(position);
                positions.add(position);
            }
            Queue<Boolean> good =
                    thread.makeArrivingQueue(positions.get(0), positions.get(1));
            int bothStaleButGood = 0;
            int oneStaleAndBad = 0;
            for (int round = 0; round < 20; round++) {
                sampleUntil(thread, good, true);
                boolean both = round % 2 == 0;
                TalonFX alone = round % 4 == 1 ? first : second; // whichever was registered first
                for (TalonFX talon : both ? List.of(first, second) : List.of(alone)) {
                    SimulatedMotors.setRate(talon.getPosition(false), 0.0);
                }
                double age;
                do {
                    double ageBefore = oldest(positions);
                    thread.sampleOnce();
                    boolean wasGood = good.remove();
                    age = oldest(positions); // only grew since the sample
                    long stale =
                            positions.stream()
                                    .filter(p -> p.getStatus() == StatusCode.CanMessageStale)
                                    .count();
                    if (stale == 1) {
                        assertFalse(wasGood, "one late motor counted, " + age + " s old");
                        oneStaleAndBad += age <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS ? 1 : 0;
                    } else if (age <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                        assertTrue(wasGood, stale + " stale, " + age + " s old");
                        bothStaleButGood += stale == 2 ? 1 : 0;
                    } else if (ageBefore > PhoenixOdometryThread.MAX_POSITION_AGE_SECS
                            && age > ageBefore) {
                        assertFalse(wasGood, age + " s old");
                    }
                } while (age < 0.15);
                for (TalonFX talon : List.of(first, second)) {
                    SimulatedMotors.setRate(talon.getPosition(false), RATE_HZ);
                }
            }
            assertTrue(bothStaleButGood > 0, "Phoenix never called a recent reading stale");
            assertTrue(oneStaleAndBad > 0, "one motor was never late for a moment only");
        }
    }

    private static double oldest(List<StatusSignal<Angle>> signals) {
        return signals.stream().mapToDouble(s -> s.getTimestamp().getLatency()).max().orElseThrow();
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

    /**
     * The whole bus drops out and comes back, on simulated motors. The estimator puts vision at the
     * wrong place when a sample is stamped before the one it follows.
     */
    @Test
    void sampleTimesNeverGoBackWhenEverythingDropsOutAndReturns() throws InterruptedException {
        CANBus bus = new CANBus("");
        try (TalonFX first = new TalonFX(52, bus);
                TalonFX second = new TalonFX(53, bus)) {
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // not started: read by hand
            thread.configure(RATE_HZ, true);
            for (TalonFX talon : List.of(first, second)) {
                var position = SimulatedMotors.awaitAnswer(talon).getPosition();
                SimulatedMotors.setRate(position, RATE_HZ);
                thread.registerSignal(position);
            }
            Queue<Double> timestamps = thread.makeTimestampQueue();
            double last = Double.NEGATIVE_INFINITY;
            for (int round = 0; round < 6; round++) {
                double rateHz = round % 2 == 0 ? RATE_HZ : 0.0; // 0 stops the frames
                for (TalonFX talon : List.of(first, second)) {
                    SimulatedMotors.setRate(talon.getPosition(false), rateHz);
                }
                for (long end = System.nanoTime() + 200_000_000L; System.nanoTime() < end; ) {
                    thread.sampleOnce();
                    double timestamp = timestamps.remove();
                    assertTrue(timestamp > last, "went back " + (last - timestamp) + " s, round " + round);
                    last = timestamp;
                }
            }
        }
    }

    private static double averageLatency(BaseStatusSignal[] signals) {
        boolean[] statusOk = new boolean[signals.length];
        double[] ages = new double[signals.length];
        for (int i = 0; i < signals.length; i++) {
            statusOk[i] = signals[i].getStatus().isOK();
            ages[i] = signals[i].getTimestamp().getLatency();
        }
        return PhoenixOdometryThread.averageFreshLatency(statusOk, ages);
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
    void thereIsNoAverageWhenNothingIsFresh() {
        boolean[] statusOk = {true, false};
        double[] ages = {0.5, 0.004};
        assertEquals(Double.NaN, PhoenixOdometryThread.averageFreshLatency(statusOk, ages));
        assertEquals(
                Double.NaN, PhoenixOdometryThread.averageFreshLatency(new boolean[0], new double[0]));
    }

    /** The same in plain numbers, with a delay the simulated bus does not have. */
    @Test
    void losingAndRegainingEverySignalKeepsTheSampleTimesInOrder() {
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
        boolean[] ok = {true, true};
        double[] fresh = {0.010, 0.010};
        double[] stale = {0.5, 0.5};

        assertEquals(0.990, thread.sampleTime(1.000, ok, fresh), 1e-9);
        // Everything is silent: the last known delay still applies, so the times run on evenly.
        assertEquals(0.994, thread.sampleTime(1.004, ok, stale), 1e-9);
        assertEquals(0.998, thread.sampleTime(1.008, ok, stale), 1e-9);
        assertEquals(1.002, thread.sampleTime(1.012, ok, fresh), 1e-9);
    }

    @Test
    void aSampleIsNeverStampedBeforeTheOneItFollows() {
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
        boolean[] ok = {true};
        double first = thread.sampleTime(1.000, ok, new double[] {0.001});
        double second = thread.sampleTime(1.004, ok, new double[] {0.015}); // would be 10 ms earlier
        assertTrue(second > first);
        assertEquals(first, second, 1e-5);
        assertEquals(1.018, thread.sampleTime(1.020, ok, new double[] {0.002}), 1e-9, "and recovers");
    }

    @Test
    void withNoSignalEverFreshTheSampleTimeIsNow() {
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
        assertEquals(1.0, thread.sampleTime(1.0, new boolean[0], new double[0]));
    }

    /**
     * The first signal reads fine and the second one throws. The good value of that sample must go
     * too: kept, it would pair every later reading with one from another moment.
     */
    @Test
    void aReadThatThrowsSkipsOneSampleAndTheThreadGoesOn() throws InterruptedException {
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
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
        try {
            long deadline = System.nanoTime() + 3_000_000_000L;
            while (faultyReads.get() < 5 && System.nanoTime() < deadline) {
                Thread.sleep(5);
            }
            assertTrue(thread.isAlive());
            assertTrue(PhoenixOdometryThread.ERROR_ALERT.get());
        } finally {
            thread.interrupt();
            thread.join(3000);
            PhoenixOdometryThread.ERROR_ALERT.set(false);
        }
        assertFalse(thread.isAlive(), "left running for the tests after this one");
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
