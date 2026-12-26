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
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.mechanisms.ProLicense;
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
     * A motor goes silent: its samples, and those of a pair with it, are late until its last message is
     * too old, and then bad. The motor that still sends is never late for that.
     */
    @Test
    void aSilentMotorIsLateFirstAndThenBad() throws InterruptedException {
        CANBus bus = new CANBus("");
        try (TalonFX live = new TalonFX(52, bus);
                TalonFX faulty = new TalonFX(53, bus)) {
            StatusSignal<Angle> livePosition = SimulatedMotors.awaitAnswer(live).getPosition();
            StatusSignal<Angle> faultyPosition = SimulatedMotors.awaitAnswer(faulty).getPosition();
            SimulatedMotors.setRate(livePosition, RATE_HZ);
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            thread.registerSignal(livePosition);
            thread.registerSignal(faultyPosition);
            Queue<Boolean> good = thread.makeArrivingQueue(faultyPosition, livePosition);
            Queue<Boolean> late = thread.makeLateQueue(faultyPosition, livePosition);
            Queue<Boolean> faultyLate = thread.makeLateQueue(faultyPosition);
            Queue<Boolean> liveLate = thread.makeLateQueue(livePosition);
            int seenLate = 0;
            // Again until it was seen: on a busy machine the first late sample can be too old already
            long deadline = System.nanoTime() + 20_000_000_000L;
            while (seenLate < 5) {
                assertTrue(System.nanoTime() < deadline, "seen late only " + seenLate + " times");
                SimulatedMotors.setRate(faulty.getPosition(false), RATE_HZ);
                sampleUntil(thread, good, true, late, faultyLate, liveLate);
                SimulatedMotors.setRate(faulty.getPosition(false), 0.0);
                double age;
                do {
                    double agedBefore = System.nanoTime() / 1e9;
                    thread.sampleOnce();
                    boolean isLate = faultyLate.remove();
                    boolean pairIsGood = good.remove();
                    boolean pairIsLate = late.remove();
                    age = faultyPosition.getTimestamp().getLatency(); // only grew since the sample
                    double ageAtLeast = age - (System.nanoTime() / 1e9 - agedBefore);
                    boolean stale = faultyPosition.getStatus() == StatusCode.CanMessageStale;
                    boolean liveIsStale = livePosition.getStatus() == StatusCode.CanMessageStale;
                    assertFalse(pairIsGood && pairIsLate);
                    if (age <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                        assertEquals(stale, isLate, age + " s old");
                    }
                    if (ageAtLeast > PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                        assertFalse(isLate || pairIsLate, "too old to be only late, " + age);
                    }
                    if (livePosition.getStatus().isOK()) {
                        assertFalse(liveLate.peek(), "the other motor's silence is not its own");
                        double liveAge = livePosition.getTimestamp().getLatency();
                        if (isLate && liveAge <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                            assertTrue(pairIsLate, "one late motor makes the pair late");
                        }
                    }
                    liveLate.remove();
                    seenLate += isLate && !liveIsStale ? 1 : 0;
                } while (age < 0.1);
                assertFalse(PhoenixOdometryThread.onlyLate(faultyPosition));
            }
        }
    }

    /** What a module's hardware code logs of a pause: good, late, bad. */
    @Test
    void theModuleLogsLateAndBadApart() throws Exception {
        CANBus bus = new CANBus("");
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.WheelRadius = 0.05;
        m.DriveMotorId = 19;
        m.SteerMotorId = 20;
        m.EncoderId = 19;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 12.8;
        m.SlipCurrent = 60.0;
        m.FeedbackSource = SwerveModuleConstants.SteerFeedbackType.FusedCANcoder;
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        SwerveConfig config =
                new SwerveConfig(
                        bus, 0, null, m, m, m, m, 4.0, RATE_HZ, true, 50.0, 5.0, 1.5, null, null, null);
        // A thread of its own: any other test in this JVM may have started the shared one
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
        try (TalonFX drive = new TalonFX(19, bus);
                TalonFX steer = new TalonFX(20, bus);
                CANcoder cancoder = new CANcoder(19, bus)) {
            SimulatedMotors.awaitAnswer(drive);
            SimulatedMotors.awaitAnswer(steer);
            cancoder.getSimState().setSupplyVoltage(12.0);
            ModuleIO io = new ModuleIOTalonFX(config, m, thread);
            // All of these are in one message with the position, sent as often as any of them asks for
            for (TalonFX motor : List.of(drive, steer)) {
                for (BaseStatusSignal signal :
                        List.of(
                                motor.getVelocity(false),
                                motor.getMotorVoltage(false),
                                motor.getStatorCurrent(false),
                                motor.getSupplyCurrent(false),
                                motor.getDeviceTemp(false),
                                motor.getFaultField(false),
                                new ProLicense(motor).signal())) {
                    SimulatedMotors.setRate(signal, 0.0);
                }
                SimulatedMotors.setRate(motor.getPosition(false), RATE_HZ);
            }
            for (TalonFX silent : List.of(drive, steer)) {
                StatusSignal<Angle> position = silent.getPosition(false);
                StatusSignal<Angle> other = (silent == drive ? steer : drive).getPosition(false);
                ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
                int good = 0;
                int late = 0;
                int bad = 0;
                long deadline = System.nanoTime() + 20_000_000_000L;
                while (good < 20 || late < 5 || bad < 5) {
                    assertTrue(
                            System.nanoTime() < deadline, good + " good, " + late + " late, " + bad + " bad");
                    SimulatedMotors.setRate(position, RATE_HZ);
                    for (int i = 0; i < 40; i++) {
                        if (i == 20) {
                            SimulatedMotors.setRate(position, 0.0);
                        }
                        BaseStatusSignal.refreshAll(position, other);
                        thread.sampleOnce();
                        io.updateInputs(inputs);
                        assertEquals(1, inputs.odometryValid.length);
                        assertEquals(1, inputs.odometryLate.length);
                        assertFalse(inputs.odometryValid[0] && inputs.odometryLate[0]);
                        good += inputs.odometryValid[0] ? 1 : 0;
                        late += inputs.odometryLate[0] ? 1 : 0;
                        bad += !inputs.odometryValid[0] && !inputs.odometryLate[0] ? 1 : 0;
                        // The sample saw these messages or newer ones, and they only got older since
                        double age =
                                Math.max(
                                        position.getTimestamp().getLatency(),
                                        other.getTimestamp().getLatency());
                        if (i > 20 && age <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                            assertTrue(
                                    inputs.odometryValid[0] || inputs.odometryLate[0],
                                    "not too old yet: " + age);
                        }
                    }
                    assertFalse(inputs.odometryValid[0] || inputs.odometryLate[0], "silent for long");
                }
                SimulatedMotors.setRate(position, RATE_HZ);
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
