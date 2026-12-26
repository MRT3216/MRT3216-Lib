// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.SimulatedMotors.CALL_TIMEOUT_SECS;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;

/**
 * What {@link PhoenixOdometryThread} puts in which queue, how fast, and when it runs at all, on both
 * kinds of CAN bus. Two motors that Phoenix simulates stand in for a module: they report different
 * positions, and either can go silent.
 */
class PhoenixOdometryThreadSamplingTest {
    private static final double RATE_HZ = 250.0;
    private static final double LIMIT_SECS = 10.0;

    private TalonFX first;
    private TalonFX second;
    private StatusSignal<Angle> firstPosition;
    private StatusSignal<Angle> secondPosition;
    private final PhoenixOdometryThread thread = new PhoenixOdometryThread();

    @BeforeEach
    void connect() {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        first = SimulatedMotors.awaitAnswer(new TalonFX(35, bus));
        second = SimulatedMotors.awaitAnswer(new TalonFX(36, bus));
        useOwnEncoder(first);
        useOwnEncoder(second);
        firstPosition = first.getPosition();
        secondPosition = second.getPosition();
        SimulatedMotors.setRate(firstPosition, RATE_HZ);
        SimulatedMotors.setRate(secondPosition, RATE_HZ);
        assertTrue(
                BaseStatusSignal.waitForAll(CALL_TIMEOUT_SECS, firstPosition, secondPosition).isOK());
    }

    @AfterEach
    void disconnect() throws InterruptedException {
        // On CAN FD it waits for frames, which an interrupt does not end.
        thread.configure(RATE_HZ, false);
        thread.interrupt();
        thread.join(5000);
        PhoenixOdometryThread.ERROR_ALERT.set(false);
        first.close();
        second.close();
        assertFalse(thread.isAlive(), "left running for the tests after this one");
    }

    /** A simulated motor keeps the settings of an earlier test that used its ID, on any bus. */
    private static void useOwnEncoder(TalonFX motor) {
        SimulatedMotors.readBack(
                () -> motor.getConfigurator().apply(new TalonFXConfiguration(), CALL_TIMEOUT_SECS));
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

    /** Takes one sample, by hand: the thread itself does not run. Returns how long it took. */
    private double sample() {
        long start = System.nanoTime();
        try {
            thread.sampleOnce();
        } catch (InterruptedException e) {
            throw new AssertionError(e);
        }
        return (System.nanoTime() - start) / 1e9;
    }

    /** The shortest of a few samples, so one pause of a busy machine does not count. */
    private double shortestSample() {
        return Math.min(sample(), Math.min(sample(), sample()));
    }

    /** Whether all of these signals were still arriving, for each sample. */
    private Queue<Boolean> goodQueue(BaseStatusSignal... signals) {
        return thread.makeArrivingQueue(signals);
    }

    /** The newest entry; empties the queue. */
    private static <T> T last(Queue<T> queue) {
        T newest = null;
        while (!queue.isEmpty()) {
            newest = queue.remove();
        }
        return newest;
    }

    // --- Which value goes where ---------------------------------------------------------------

    @Test
    void everyQueueGetsItsOwnSignalOnBothKindsOfBus() {
        Queue<Double> firstQueue = thread.registerSignal(firstPosition);
        Queue<Double> secondQueue = thread.registerSignal(secondPosition);
        Queue<Double> firstGeneric = thread.registerSignal(() -> 7.0);
        Queue<Double> secondGeneric = thread.registerSignal(() -> 8.0);
        for (boolean canFd : new boolean[] {true, false}) {
            thread.configure(RATE_HZ, canFd);
            // Moves between the two, so a signal that is never read again shows.
            double start = canFd ? 2.0 : 20.0;
            first.getSimState().setRawRotorPosition(start);
            second.getSimState().setRawRotorPosition(start + 3.0);
            assertTrue(
                    eventually(
                            () -> {
                                sample();
                                return Math.abs(last(firstQueue) - start) < 0.01
                                        && Math.abs(last(secondQueue) - start - 3.0) < 0.01;
                            }),
                    "CAN FD " + canFd + ": " + firstPosition + ", " + secondPosition);
            assertEquals(7.0, last(firstGeneric));
            assertEquals(8.0, last(secondGeneric));
        }
    }

    /** One silent motor must be blamed on its own module, on both kinds of bus. */
    @Test
    void everyModuleHearsAboutItsOwnMotorsOnly() {
        thread.registerSignal(firstPosition);
        thread.registerSignal(secondPosition);
        Queue<Boolean> firstGood = goodQueue(firstPosition);
        Queue<Boolean> secondGood = goodQueue(secondPosition);
        for (boolean canFd : new boolean[] {true, false}) {
            thread.configure(RATE_HZ, canFd);
            assertTrue(samplesBecome(firstGood, true, secondGood, true), "CAN FD " + canFd);
            SimulatedMotors.setRate(second.getPosition(false), 0.0);
            assertTrue(samplesBecome(firstGood, true, secondGood, false), "CAN FD " + canFd);
            SimulatedMotors.setRate(second.getPosition(false), RATE_HZ);
            SimulatedMotors.setRate(first.getPosition(false), 0.0);
            assertTrue(samplesBecome(firstGood, false, secondGood, true), "CAN FD " + canFd);
            SimulatedMotors.setRate(first.getPosition(false), RATE_HZ);
        }
    }

    private boolean samplesBecome(
            Queue<Boolean> a, boolean wantedA, Queue<Boolean> b, boolean wantedB) {
        return eventually(
                () -> {
                    sample();
                    return last(a) == wantedA & last(b) == wantedB;
                });
    }

    /** One device goes silent: only its own frame time stands still. */
    @Test
    void everyDeviceGetsTheFrameTimesOfItsOwnSignal() {
        thread.configure(RATE_HZ, false);
        thread.registerSignal(firstPosition);
        thread.registerSignal(secondPosition);
        Queue<Double> firstFrames = thread.makeFrameTimeQueue(firstPosition);
        Queue<Double> secondFrames = thread.makeFrameTimeQueue(secondPosition);
        SimulatedMotors.setRate(second.getPosition(false), 0.0);
        assertTrue(
                eventually(
                        () -> {
                            sample();
                            return last(firstFrames) - last(secondFrames) > 0.1;
                        }),
                "the silent motor's frames never got older than the other's");
    }

    /** The caller may use its array again; the thread goes on with the signals it was given. */
    @Test
    void theSignalsToWatchAreFixedWhenTheQueueIsMade() {
        thread.configure(RATE_HZ, true);
        thread.registerSignal(firstPosition);
        BaseStatusSignal[] watched = {firstPosition};
        Queue<Boolean> good = goodQueue(watched);
        watched[0] = secondPosition; // not registered, so never read again
        assertTrue(
                eventually(
                        () -> {
                            sample();
                            return last(good);
                        }));
        assertTrue(eventually(() -> !PhoenixOdometryThread.isArriving(secondPosition)));
        assertTrue(
                eventually(
                        () -> {
                            sample();
                            return last(good);
                        }));
    }

    /**
     * The robot loop stalls and the queues fill up. They must all lose the same samples: the drive
     * pairs them by place, so a queue that keeps more would pair a position with another moment.
     */
    @Test
    void queuesThatOverflowAllKeepTheSameSamples() {
        thread.configure(RATE_HZ, false);
        AtomicInteger count = new AtomicInteger();
        Queue<Double> numbers = thread.registerSignal(() -> count.incrementAndGet());
        List<Queue<?>> queues =
                List.of(
                        numbers,
                        thread.registerSignal(firstPosition),
                        thread.registerSignal(secondPosition),
                        goodQueue(firstPosition),
                        thread.makeFrameTimeQueue(secondPosition),
                        thread.makeTimestampQueue(),
                        thread.makeTimestampQueue());
        for (int i = 0; i < 40; i++) {
            sample();
        }
        assertEquals(1.0, numbers.peek(), "the oldest samples stay");
        assertTrue(numbers.size() >= 15, "room for a loop three times too long: " + numbers.size());
        assertTrue(numbers.size() < 40, "it did overflow");
        for (Queue<?> queue : queues) {
            assertEquals(numbers.size(), queue.size());
        }
    }

    @Test
    void everyDeviceGetsTheSameSampleTimes() {
        thread.configure(RATE_HZ, true);
        thread.registerSignal(firstPosition);
        Queue<Double> one = thread.makeTimestampQueue();
        Queue<Double> other = thread.makeTimestampQueue();
        for (int i = 0; i < 5; i++) {
            sample();
        }
        assertEquals(5, one.size());
        assertEquals(List.copyOf(one), List.copyOf(other));
    }

    /**
     * A sample is stamped with the time its signals were measured, not with the time it was read.
     * The motors send slowly here, so that the two differ enough to see.
     */
    @Test
    void aSampleIsAsOldAsItsSignals() {
        thread.configure(RATE_HZ, false);
        thread.registerSignal(firstPosition);
        thread.registerSignal(secondPosition);
        SimulatedMotors.setRate(first.getPosition(false), 50.0);
        SimulatedMotors.setRate(second.getPosition(false), 50.0);
        Queue<Double> timestamps = thread.makeTimestampQueue();
        AtomicInteger wrong = new AtomicInteger();
        assertTrue(
                eventually(
                        () -> {
                            sample();
                            double stamp = last(timestamps);
                            // Both sides grow with the time since the sample was taken.
                            double before = Timer.getMonotonicTimestamp() - averageAge();
                            double after = Timer.getMonotonicTimestamp() - averageAge();
                            double age = averageAge();
                            boolean calm = Math.abs(after - before) < 0.0005;
                            // The thread leaves out a signal older than 20 ms, this average does not.
                            boolean bothCount =
                                    firstPosition.getTimestamp().getLatency() < 0.019
                                            && secondPosition.getTimestamp().getLatency() < 0.019;
                            if (!calm || !bothCount || age < 0.005 || age > 0.015) {
                                return false; // a pause between two lines, or not a telling moment
                            }
                            if (Math.abs(before - stamp) <= 0.002) {
                                return true;
                            }
                            // The thread itself can be paused while it works out the time, but not always.
                            assertTrue(
                                    wrong.incrementAndGet() < 3, "stamped " + stamp + ", measured at " + before);
                            return false;
                        }),
                "never saw a sample between 5 and 15 ms old");
    }

    private double averageAge() {
        return (firstPosition.getTimestamp().getLatency()
                        + secondPosition.getTimestamp().getLatency())
                / 2.0;
    }

    // --- How old is too old -------------------------------------------------------------------

    /** Frames come every 4 ms, or every 10 ms on a slow bus: one lost frame is normal. */
    @Test
    void aSignalCountsForTheSampleTimeUntilTwoFramesAreMissing() {
        assertTrue(PhoenixOdometryThread.isFresh(true, 0.0));
        assertTrue(PhoenixOdometryThread.isFresh(true, 0.019));
        assertFalse(PhoenixOdometryThread.isFresh(true, 0.021));
        assertFalse(PhoenixOdometryThread.isFresh(true, -0.001), "from another clock");
    }

    /** A position may be older than that, 40 ms, but no more. Here one ages without being read. */
    @Test
    void aPositionIsGoodForFortyMilliseconds() {
        for (double[] ages : new double[][] {{0.022, 0.038}, {0.042, 0.1}}) {
            boolean stillGood = ages[1] < 0.04;
            assertTrue(
                    eventually(
                            () -> {
                                firstPosition.waitForUpdate(CALL_TIMEOUT_SECS);
                                double from = 0.0;
                                while (from < ages[0]) {
                                    from = firstPosition.getTimestamp().getLatency();
                                }
                                boolean good = PhoenixOdometryThread.isArriving(firstPosition);
                                double to = firstPosition.getTimestamp().getLatency();
                                if (to > ages[1] || !firstPosition.getStatus().isOK()) {
                                    return false; // a pause of the machine: try again
                                }
                                assertEquals(stillGood, good, "between " + from + " and " + to + " s old");
                                return true;
                            }));
        }
    }

    // --- How fast -----------------------------------------------------------------------------

    /** On CAN FD a sample is taken when the frames come in; otherwise at the rate asked for. */
    @Test
    void theBusTypeDecidesWhatSetsThePace() {
        thread.registerSignal(firstPosition);
        thread.registerSignal(secondPosition);
        thread.configure(5.0, true);
        assertEquals(5.0, thread.getFrequencyHz());
        double withFrames = shortestSample();
        assertTrue(withFrames < 0.1, "frames come every 4 ms, a sample took " + withFrames);
        thread.configure(5.0, false);
        double polled = shortestSample();
        assertTrue(polled > 0.19, "5 Hz is one every 0.2 s, not " + polled);
        assertTrue(polled < 1.5, "5 Hz is one every 0.2 s, not " + polled);
    }

    /** With nothing to wait for, a CAN FD bus must not make the thread run at full speed. */
    @Test
    void withoutPhoenixSignalsTheRateSetsThePace() {
        thread.registerSignal(() -> 1.0);
        thread.configure(5.0, true);
        double seconds = shortestSample();
        assertTrue(seconds > 0.19, "5 Hz is one every 0.2 s, not " + seconds);
    }

    /** Long enough for a frame that is late, but the other modules still get their samples. */
    @Test
    void aSilentMotorHoldsUpASampleForTwoPeriods() {
        thread.registerSignal(firstPosition);
        thread.registerSignal(secondPosition);
        SimulatedMotors.setRate(second.getPosition(false), 0.0);
        thread.configure(10.0, true);
        sample(); // may still find a frame that came before
        double seconds = shortestSample();
        assertTrue(seconds > 0.11, "gave up after " + seconds + " s, a period is 0.1 s");
        assertTrue(seconds < 1.0, "waited " + seconds + " s");
    }

    // --- Running ------------------------------------------------------------------------------

    @Test
    void thereIsOneThreadForTheWholeRobotAndItEndsWithTheProgram() {
        assertSame(PhoenixOdometryThread.getInstance(), PhoenixOdometryThread.getInstance());
        assertTrue(PhoenixOdometryThread.getInstance().isDaemon());
    }

    /** Sim and replay register nothing. Every drive that is built calls start. */
    @Test
    void itRunsOnlyWhenADeviceAskedForSamplesAndStartsOnce() {
        thread.configure(RATE_HZ, true);
        thread.start();
        assertFalse(thread.isAlive());
        thread.registerSignal(firstPosition);
        Queue<Double> timestamps = thread.makeTimestampQueue();
        thread.start();
        assertTrue(thread.isAlive());
        thread.start();
        assertTrue(eventually(() -> timestamps.size() >= 3), "it takes no samples");
    }

    /** Not only before the start: a lock that is never given back would hang the robot program. */
    @Test
    void aSignalCanBeRegisteredWhileTheThreadRuns() throws InterruptedException {
        thread.configure(RATE_HZ, true);
        thread.registerSignal(firstPosition);
        Queue<Double> timestamps = thread.makeTimestampQueue();
        thread.start();
        assertTrue(eventually(() -> !timestamps.isEmpty()));
        AtomicInteger reads = new AtomicInteger();
        Thread robot = new Thread(() -> thread.registerSignal(() -> reads.incrementAndGet()));
        robot.setDaemon(true);
        robot.start();
        robot.join((long) (LIMIT_SECS * 1000));
        assertFalse(robot.isAlive(), "still waiting for the thread's lock");
        assertTrue(eventually(() -> reads.get() >= 3));
    }

    /** A read that fails every time: the frames of the motors must not make it fail 250 times a second. */
    @Test
    void readsThatKeepFailingAreTriedAtTheRateAskedForAndTheAlertSaysWhy()
            throws InterruptedException {
        AtomicInteger tries = new AtomicInteger();
        thread.configure(5.0, true);
        thread.registerSignal(firstPosition);
        thread.registerSignal(
                () -> {
                    tries.incrementAndGet();
                    throw new IllegalStateException("simulated read error");
                });
        Queue<Double> timestamps = thread.makeTimestampQueue();
        long start = System.nanoTime();
        thread.start();
        assertTrue(eventually(() -> tries.get() >= 2), "gave up after one error");
        Thread.sleep(1000);
        double seconds = (System.nanoTime() - start) / 1e9;
        int count = tries.get();
        assertTrue(count <= seconds * 5.0 + 2, count + " tries in " + seconds + " s");
        assertTrue(timestamps.isEmpty(), "a sample with a failed read");
        assertTrue(PhoenixOdometryThread.ERROR_ALERT.get());
        String text = PhoenixOdometryThread.ERROR_ALERT.getText();
        assertTrue(text.contains("simulated read error"), text);
    }
}
