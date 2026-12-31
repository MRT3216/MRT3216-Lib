// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.SimulatedMotors.CALL_TIMEOUT_SECS;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.locks.ReentrantLock;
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
            Queue<Double> timestamps = thread.makeTimestampQueue();

            sampleUntil(thread, bothGood, true, liveGood, timestamps);

            SimulatedMotors.setRate(faulty.getPosition(false), 0.0);
            sampleUntil(thread, bothGood, false, liveGood, timestamps);
            // At least a second, and longer when a busy machine lets the live motor's frames come late.
            int liveSamples = 0;
            int answers = 0; // how often the motor itself was answering, read past the thread
            StatusSignal<Angle> direct = livePosition.clone();
            long start = System.nanoTime();
            while (System.nanoTime() - start < 1_000_000_000L
                    || (liveSamples < 50 && System.nanoTime() - start < 10_000_000_000L)) {
                double before = Timer.getMonotonicTimestamp();
                direct.refresh(false);
                if (direct.getStatus().isOK()
                        && direct.getTimestamp().getLatency()
                                <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                    answers++;
                }
                thread.sampleOnce();
                assertFalse(bothGood.remove(), "a quiet motor counted as answering");
                boolean liveWasGood = liveGood.remove();
                liveSamples += liveWasGood ? 1 : 0;
                // Its age only grew since the sample, so if it is fresh now, it was then.
                double liveAge = livePosition.getTimestamp().getLatency();
                if (livePosition.getStatus().isOK()
                        && liveAge <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                    assertTrue(liveWasGood, "the quiet motor spoiled the other, " + liveAge + " s old");
                }
                // From before the sample: a stall of this computer after it does not make it older.
                double age = before - timestamps.remove();
                assertTrue(age < 0.1, "a sample was stamped " + age + " s in the past");
            }
            assertTrue(liveSamples >= 50, "only " + liveSamples + " good samples of the live motor");
            assertTrue(liveSamples > answers / 2, liveSamples + " good, but it answered " + answers);

            // Back in the middle of a robot loop: the queue holds bad samples, then good ones.
            thread.sampleOnce();
            SimulatedMotors.setRate(faulty.getPosition(false), RATE_HZ);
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

    /**
     * The thread stands still between its wait and its read, here because the main loop holds the lock.
     * Its readings are then old, and the drive would drop them with the distance driven meanwhile. The
     * wheel turns during each stall, so a new time with the old position does not pass.
     */
    @Test
    void afterAStallTheReadingsAreNewOnes() throws InterruptedException {
        CANBus bus = new CANBus("");
        try (TalonFX talon = new TalonFX(56, bus)) {
            StatusSignal<Angle> position = SimulatedMotors.awaitAnswer(talon).getPosition();
            // The simulator keeps settings on disk by motor number: another test's gear ratio, say.
            SimulatedMotors.readBack(
                    () -> talon.getConfigurator().apply(new TalonFXConfiguration(), CALL_TIMEOUT_SECS));
            SimulatedMotors.setRate(position, RATE_HZ);
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            Queue<Double> positions = thread.registerSignal(position);
            Queue<Boolean> good = thread.makeArrivingQueue(position);
            Queue<Double> frameTimes = thread.makeFrameTimeQueue(position);
            Queue<Double> times = thread.makeTimestampQueue();
            sampleUntil(thread, good, true, frameTimes, positions, times);

            double before = Timer.getMonotonicTimestamp();
            double age = ageAfterStall(thread, frameTimes, 200, () -> turnTo(talon, 5.0));
            assertTrue(
                    times.remove() >= before + 0.2 - PhoenixOdometryThread.MAX_POSITION_AGE_SECS,
                    "the sample is stamped with a time from before the stall");
            assertTrue(good.remove(), "the motor never stopped sending");
            assertTrue(age <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS, "read " + age + " s old");
            assertEquals(5.0, positions.remove(), 0.01, "the position from before the stall");

            // A short stall leaves readings that still count, but stamped as if they were new
            sampleUntil(thread, good, true, frameTimes, positions);
            age = ageAfterStall(thread, frameTimes, 30, () -> turnTo(talon, 9.0));
            assertEquals(9.0, positions.remove(), 0.01, "the position from before the short stall");
            assertTrue(age <= PhoenixOdometryThread.MAX_SIGNAL_AGE_SECS, "read " + age + " s old");
        }
    }

    /** Turns the simulated wheel, and waits until its motor sends the new position. */
    private static void turnTo(TalonFX talon, double rotations) throws InterruptedException {
        talon.getSimState().setRawRotorPosition(rotations);
        StatusSignal<Angle> sent = talon.getPosition(false).clone();
        long end = System.nanoTime() + 5_000_000_000L;
        while (Math.abs(sent.refresh(false).getValueAsDouble() - rotations) > 0.01) {
            assertTrue(System.nanoTime() < end, "the simulated wheel did not turn");
            Thread.sleep(1);
        }
    }

    /**
     * Readings that are all fresh belong together and are kept, although a newer one is there. A
     * signal that failed beside them changes nothing: reading again could split the pair.
     */
    @Test
    void aFreshReadingIsKeptAlsoBesideAFailedSignal() throws InterruptedException {
        CANBus bus = new CANBus("");
        try (TalonFX talon = new TalonFX(57, bus);
                TalonFX other = new TalonFX(58, bus)) {
            StatusSignal<Angle> position = SimulatedMotors.awaitAnswer(talon).getPosition();
            StatusSignal<Angle> otherPosition = SimulatedMotors.awaitAnswer(other).getPosition();
            SimulatedMotors.setRate(position, RATE_HZ);
            SimulatedMotors.setRate(otherPosition, RATE_HZ);
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            thread.registerSignal(position);
            thread.registerSignal(otherPosition);
            Queue<Boolean> otherGood = thread.makeArrivingQueue(otherPosition);
            Queue<Double> frameTimes = thread.makeFrameTimeQueue(position);

            sampleUntil(thread, otherGood, true, frameTimes);
            assertTrue(
                    keptWhen(thread, position, otherPosition, true, frameTimes),
                    "fresh readings were replaced");

            SimulatedMotors.setRate(other.getPosition(false), 0.0);
            otherGood.clear();
            sampleUntil(thread, otherGood, false, frameTimes);
            assertTrue(
                    keptWhen(thread, position, otherPosition, false, frameTimes),
                    "a failed signal made the fresh one be read again");
            assertFalse(otherPosition.getStatus().isOK(), "test setup: the silent signal has not failed");
        }
    }

    /**
     * Whether a sample keeps the frame of {@code signal} from its wait although a newer one came in
     * before its read. Only a sample counts for which it is sure that, at its read, {@code signal} was
     * fresh and {@code other} was fresh or not, as {@code otherFresh} says. A busy machine can make a
     * frame late, so it tries again.
     */
    private static boolean keptWhen(
            PhoenixOdometryThread thread,
            StatusSignal<Angle> signal,
            StatusSignal<Angle> other,
            boolean otherFresh,
            Queue<Double> frameTimes)
            throws InterruptedException {
        StatusSignal<Angle> newest = signal.clone();
        double[] waited = new double[2];
        // Read while the sample waits for the lock: nothing changes the thread's signals until its read.
        boolean[] statusOk = new boolean[2];
        boolean[] otherWasFresh = new boolean[1];
        long end = System.nanoTime() + 5_000_000_000L;
        while (System.nanoTime() < end) {
            sampleAfterStall(
                    thread,
                    () -> {
                        waited[0] = PhoenixOdometryThread.frameTime(signal);
                        waited[1] = PhoenixOdometryThread.frameTime(other);
                        do {
                            Thread.sleep(1);
                            newest.refresh(false);
                        } while (PhoenixOdometryThread.frameTime(newest) <= waited[0]
                                && System.nanoTime() < end);
                        statusOk[0] = signal.getStatus().isOK();
                        statusOk[1] = other.getStatus().isOK();
                        otherWasFresh[0] = isFreshNow(statusOk[1], waited[1]);
                    });
            boolean kept = frameTimes.remove() == waited[0];
            boolean newerCame = PhoenixOdometryThread.frameTime(newest) > waited[0];
            // Ages only grow: one that is fresh now was fresh at the read, and one that was not fresh
            // before the read was not fresh at it.
            boolean otherAsWanted =
                    otherFresh ? isFreshNow(statusOk[1], waited[1]) : !otherWasFresh[0];
            if (newerCame && isFreshNow(statusOk[0], waited[0]) && otherAsWanted) {
                return kept;
            }
        }
        throw new AssertionError("no try was quick enough to tell");
    }

    private static boolean isFreshNow(boolean statusOk, double frameTime) {
        return PhoenixOdometryThread.isFresh(statusOk, Utils.getCurrentTimeSeconds() - frameTime);
    }

    /**
     * Takes one sample that stands still before its read, while {@code meanwhile} happens; how old its
     * value was when that ended.
     */
    private static double ageAfterStall(
            PhoenixOdometryThread thread, Queue<Double> frameTimes, long ms, Stall meanwhile)
            throws InterruptedException {
        double[] released = new double[1];
        sampleAfterStall(thread, () -> {
            meanwhile.run();
            Thread.sleep(ms);
            released[0] = Utils.getCurrentTimeSeconds();
        });
        return released[0] - frameTimes.remove();
    }

    private interface Stall {
        void run() throws InterruptedException;
    }

    /** Takes one sample; {@code stall} runs between its wait and its read. */
    private static void sampleAfterStall(PhoenixOdometryThread thread, Stall stall)
            throws InterruptedException {
        Thread reader = new Thread(() -> {
            try {
                thread.sampleOnce();
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        });
        reader.setDaemon(true); // one that hangs fails the test, not the whole run
        long end = System.nanoTime() + 5_000_000_000L;
        PhoenixOdometryThread.ODOMETRY_LOCK.lock();
        try {
            reader.start();
            while (!((ReentrantLock) PhoenixOdometryThread.ODOMETRY_LOCK).hasQueuedThread(reader)) {
                assertTrue(reader.isAlive(), "it did not wait for the lock");
                assertTrue(System.nanoTime() < end, "it never got to the lock");
                Thread.sleep(1);
            }
            stall.run();
        } finally {
            PhoenixOdometryThread.ODOMETRY_LOCK.unlock();
        }
        reader.join(5000);
        assertFalse(reader.isAlive(), "the sample never finished");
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
    void readsAgainOnlyWhenAWorkingSignalIsOldOrNoneWorks() {
        assertFalse(readAgain(new boolean[] {true, true}, new double[] {0.004, 0.019}));
        assertTrue(readAgain(new boolean[] {true, true}, new double[] {0.004, 0.03}), "one is old");
        assertFalse(
                readAgain(new boolean[] {true, false}, new double[] {0.004, 0.5}),
                "a failed signal must not split a fresh pair");
        assertTrue(readAgain(new boolean[] {true, false}, new double[] {0.03, 0.5}), "the working one is old");
        assertTrue(readAgain(new boolean[] {false, false}, new double[] {0.004, 0.004}), "none works");
        assertFalse(readAgain(new boolean[0], new double[0]), "nothing to read");
    }

    private static boolean readAgain(boolean[] statusOk, double[] latencySecs) {
        return PhoenixOdometryThread.readAgain(statusOk, latencySecs);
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

    /** After a very long loop the newest sample must be there: it says whether the wheels answer now. */
    @Test
    void aFullQueueDropsTheOldestSamples() throws InterruptedException {
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
        thread.configure(1000.0, false);
        AtomicInteger reads = new AtomicInteger();
        Queue<Double> values = thread.registerSignal(() -> reads.getAndIncrement());
        Queue<Double> timestamps = thread.makeTimestampQueue();
        for (int i = 0; i < PhoenixOdometryThread.QUEUE_SAMPLES + 3; i++) {
            thread.sampleOnce();
        }
        List<Double> kept = List.copyOf(values);
        assertEquals(PhoenixOdometryThread.QUEUE_SAMPLES, kept.size());
        assertEquals(kept.size(), timestamps.size());
        assertEquals(3.0, kept.get(0));
        assertEquals(reads.get() - 1.0, kept.get(kept.size() - 1));
    }
}
