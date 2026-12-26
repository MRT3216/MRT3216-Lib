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
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.LockSupport;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.drive.PhoenixOdometryThread.Arrival;
import org.wpilib.hardware.hal.HAL;
import org.mrt3216.lib.mechanisms.ProLicense;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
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
            Queue<Arrival> liveGood = thread.makeArrivalQueue(livePosition);
            Queue<Arrival> bothGood = thread.makeArrivalQueue(livePosition, faultyPosition);
            Queue<Arrival> faultyGood = thread.makeArrivalQueue(faultyPosition); // knows of no other
            Queue<Double> timestamps = thread.makeTimestampQueue();

            sampleUntil(thread, bothGood, true, liveGood, faultyGood, timestamps);

            SimulatedMotors.setRate(faulty.getPosition(false), 0.0);
            // Late while the other answers: bad at once, not only when it is too old.
            long limit = System.nanoTime() + 5_000_000_000L;
            boolean good = true;
            while (good && System.nanoTime() < limit) {
                thread.sampleOnce();
                good = bothGood.remove() == Arrival.GOOD;
                boolean onlyOneLate =
                        faultyPosition.getStatus() == StatusCode.CanMessageStale
                                && livePosition.getStatus().isOK();
                assertFalse(good && onlyOneLate, "one late motor counted");
                assertFalse(faultyGood.remove() == Arrival.GOOD && onlyOneLate, "one late motor counted by itself");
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
                double before = Timer.getMonotonicTimestamp();
                direct.refresh(false);
                if (direct.getStatus().isOK()
                        && direct.getTimestamp().getLatency()
                                <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                    answers++;
                }
                thread.sampleOnce();
                assertFalse(bothGood.remove() == Arrival.GOOD, "a quiet motor counted as answering");
                boolean liveWasGood = liveGood.remove() == Arrival.GOOD;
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
            assertFalse(bothGood.remove() == Arrival.GOOD, "the sample taken before the motor was back");
            sampleUntil(thread, bothGood, true, liveGood, faultyGood, timestamps);
        }
    }

    /**
     * One module's two motors go silent and come back, not always together. What the thread says of them
     * goes to the guard, as on a robot; all four modules get the same. Whatever the order, a late
     * reading is called late until it is too old, and no distance is lost.
     */
    @Test
    void aPauseThatIsNotTheSameForBothMotorsLosesNoDistance() throws Exception {
        CANBus bus = new CANBus("");
        try (TalonFX drive = new TalonFX(9, bus);
                TalonFX steer = new TalonFX(10, bus)) {
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            List<StatusSignal<Angle>> positions = new ArrayList<>();
            List<Queue<Double>> values = new ArrayList<>();
            for (TalonFX talon : List.of(drive, steer)) {
                StatusSignal<Angle> position = SimulatedMotors.awaitAnswer(talon).getPosition();
                SimulatedMotors.setRate(position, RATE_HZ);
                values.add(thread.registerSignal(position));
                positions.add(position);
            }
            Queue<Arrival> arrivals =
                    thread.makeArrivalQueue(positions.get(0), positions.get(1));
            Queue<Boolean> driveIsNew = thread.makeIsNewQueue(positions.get(0));
            Queue<Double> times = thread.makeTimestampQueue();
            Translation2d[] corners = {
                new Translation2d(0.3, 0.3),
                new Translation2d(0.3, -0.3),
                new Translation2d(-0.3, 0.3),
                new Translation2d(-0.3, -0.3)
            };
            OdometryGuard guard = new OdometryGuard(corners, 4.0);
            double startSecs = System.nanoTime() / 1e9;
            double reading = Double.NaN;
            double lastGoodTime = Double.NaN;
            double lastGood = Double.NaN; // where the wheel was in the last sample that counted
            int whole = 0; // pauses that ended before the readings were too old
            int uneven = 0; // samples of them in which one motor was late and the other not
            for (int round = 0; round < 60; round++) {
                boolean tooOld = false;
                int unevenNow = 0;
                double countedBefore = guard.positions()[0].distance;
                double readBefore = lastGood;
                TalonFX first = round % 2 == 0 ? drive : steer;
                TalonFX second = round % 2 == 0 ? steer : drive;
                boolean same = round % 4 < 2; // back in the same order, or the other way round
                CompletableFuture<Void> pause = null;
                // Until ten samples after the pause
                long deadline = System.nanoTime() + 5_000_000_000L;
                for (int sample = 0, after = 0; after < 10; sample++) {
                    assertTrue(System.nanoTime() < deadline, "the pause never ended, round " + round);
                    if (sample == 10) {
                        // Beside the samples, so that slow calls to the motors do not make it longer
                        pause =
                                CompletableFuture.runAsync(
                                        () -> pause(first, second, same ? first : second, same ? second : first));
                    }
                    after += pause != null && pause.isDone() ? 1 : 0;
                    // 3 m/s, with one meter for each rotation
                    drive.getSimState().setRawRotorPosition(3.0 * (System.nanoTime() / 1e9 - startSecs));
                    thread.sampleOnce();
                    Arrival arrival = arrivals.remove();
                    reading = values.get(0).remove();
                    values.get(1).clear();
                    long late =
                            positions.stream()
                                    .filter(p -> p.getStatus() == StatusCode.CanMessageStale)
                                    .count();
                    double age = oldest(positions); // only grew since the sample
                    if (age <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                        assertEquals(late > 0 ? Arrival.LATE : Arrival.GOOD, arrival, age + " s old");
                    }
                    assertTrue(arrival != Arrival.GOOD || late == 0, "a late one is not good");
                    tooOld |= arrival == Arrival.BAD;
                    unevenNow += arrival == Arrival.LATE && late == 1 ? 1 : 0;

                    boolean[] good = new boolean[4];
                    boolean[] driveNew = new boolean[4];
                    Arrays.fill(driveNew, driveIsNew.remove());
                    boolean[] isLate = new boolean[4];
                    SwerveModulePosition[] raw = new SwerveModulePosition[4];
                    for (int i = 0; i < 4; i++) {
                        good[i] = arrival == Arrival.GOOD;
                        isLate[i] = arrival == Arrival.LATE;
                        raw[i] = new SwerveModulePosition(reading, Rotation2d.ZERO);
                    }
                    double time = times.remove();
                    guard.update(time, good, isLate, driveNew, raw);
                    if (arrival == Arrival.GOOD) {
                        lastGood = reading;
                        // Just under the guard's longest pause
                        tooOld |= time - lastGoodTime > OdometryGuard.MAX_PAUSE_SECS - 0.01;
                        lastGoodTime = time;
                    }
                }
                pause.get(5, TimeUnit.SECONDS); // fails here if it failed there
                if (round > 0 && !tooOld && oldest(positions) < 0.02) {
                    whole++;
                    uneven += unevenNow;
                    assertEquals(
                            lastGood - readBefore,
                            guard.positions()[0].distance - countedBefore,
                            1e-6,
                            "round " + round);
                }
            }
            assertTrue(whole >= 5, "only " + whole + " pauses were short enough on this machine");
            assertTrue(uneven > 0, "the two motors were never late apart");
        }
    }

    /** Two motors go silent one after the other, and come back one after the other. */
    private static void pause(TalonFX silentFirst, TalonFX silentNext, TalonFX backFirst, TalonFX backNext) {
        long start = System.nanoTime();
        SimulatedMotors.setRate(silentFirst.getPosition(false), 0.0);
        LockSupport.parkNanos(4_000_000);
        SimulatedMotors.setRate(silentNext.getPosition(false), 0.0);
        LockSupport.parkNanos(14_000_000 - (System.nanoTime() - start));
        SimulatedMotors.setRate(backFirst.getPosition(false), RATE_HZ);
        LockSupport.parkNanos(18_000_000 - (System.nanoTime() - start));
        SimulatedMotors.setRate(backNext.getPosition(false), RATE_HZ);
    }

    /** The same through a whole module's hardware code: what it logs of each sample. */
    @Test
    void theModuleLogsLateAndBadApart() throws InterruptedException {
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
        TalonFX drive = SimulatedMotors.awaitAnswer(new TalonFX(19, bus));
        SimulatedMotors.awaitAnswer(new TalonFX(20, bus));
        SwerveConfig config =
                new SwerveConfig(
                        bus, 0, null, m, m, m, m, 4.0, RATE_HZ, true, 50.0, 5.0, 1.5, null, null, null);
        // A thread of its own: any other test in this JVM may have started the shared one
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
        ModuleIO io = new ModuleIOTalonFX(config, m, thread);
        // All of these are in one message with the position, which comes as often as any of them asks for
        for (BaseStatusSignal signal :
                List.of(
                        drive.getVelocity(false),
                        drive.getMotorVoltage(false),
                        drive.getStatorCurrent(false),
                        drive.getSupplyCurrent(false),
                        drive.getDeviceTemp(false),
                        drive.getFaultField(false),
                        new ProLicense(drive).signal())) {
            SimulatedMotors.setRate(signal, 0.0);
        }
        ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
        int good = 0;
        int late = 0;
        int bad = 0;
        int newsWhileHeard = 0;
        int newsWhileSilent = 0;
        for (int round = 0; round < 10; round++) {
            SimulatedMotors.setRate(drive.getPosition(false), RATE_HZ);
            for (int i = 0; i < 40; i++) {
                if (i == 20) {
                    SimulatedMotors.setRate(drive.getPosition(false), 0.0);
                }
                thread.sampleOnce();
                io.updateInputs(inputs);
                assertEquals(1, inputs.odometryValid.length);
                assertEquals(1, inputs.odometryLate.length);
                assertEquals(1, inputs.odometryDriveIsNew.length);
                // Nothing turns here: the same position again is still a new message
                newsWhileHeard += i < 20 && inputs.odometryDriveIsNew[0] ? 1 : 0;
                newsWhileSilent += i >= 30 && inputs.odometryDriveIsNew[0] ? 1 : 0;
                assertFalse(inputs.odometryValid[0] && inputs.odometryLate[0]);
                good += inputs.odometryValid[0] ? 1 : 0;
                late += inputs.odometryLate[0] ? 1 : 0;
                bad += !inputs.odometryValid[0] && !inputs.odometryLate[0] ? 1 : 0;
                if (i == 39) {
                    assertFalse(inputs.odometryValid[0], "silent for long");
                    assertFalse(inputs.odometryLate[0], "too long to be only late");
                }
            }
        }
        assertTrue(newsWhileHeard > 150, "of 200 samples it was heard in " + newsWhileHeard);
        assertEquals(0, newsWhileSilent, "messages of a silent motor");
        assertTrue(good > 0 && late > 0 && bad > 0, good + " good, " + late + " late, " + bad + " bad");
        assertTrue(late < bad, late + " late, " + bad + " bad");
    }

    /** Silent for longer: late first, then bad for good. */
    @Test
    void aMotorThatStaysSilentIsLateAndThenBad() throws InterruptedException {
        CANBus bus = new CANBus("");
        try (TalonFX talon = new TalonFX(12, bus)) {
            StatusSignal<Angle> position = SimulatedMotors.awaitAnswer(talon).getPosition();
            SimulatedMotors.setRate(position, RATE_HZ);
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            thread.configure(RATE_HZ, true);
            thread.registerSignal(position);
            Queue<Arrival> arrivals = thread.makeArrivalQueue(position);
            int late = 0;
            for (int round = 0; round < 10; round++) {
                sampleUntil(thread, arrivals, true);
                SimulatedMotors.setRate(talon.getPosition(false), 0.0);
                double age;
                long end = System.nanoTime() + 5_000_000_000L;
                do {
                    assertTrue(System.nanoTime() < end, "the motor never fell silent");
                    double ageBefore = position.getTimestamp().getLatency();
                    thread.sampleOnce();
                    Arrival arrival = arrivals.remove();
                    age = position.getTimestamp().getLatency(); // only grew since the sample
                    if (ageBefore > PhoenixOdometryThread.MAX_POSITION_AGE_SECS && age > ageBefore) {
                        assertEquals(Arrival.BAD, arrival, age + " s old");
                    } else if (age <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS) {
                        assertTrue(arrival != Arrival.BAD, age + " s old");
                    }
                    late += arrival == Arrival.LATE ? 1 : 0;
                } while (age < 0.15);
                SimulatedMotors.setRate(talon.getPosition(false), RATE_HZ);
            }
            assertTrue(late > 0, "Phoenix never called a recent reading stale");
        }
    }

    private static double oldest(List<StatusSignal<Angle>> signals) {
        return signals.stream().mapToDouble(s -> s.getTimestamp().getLatency()).max().orElseThrow();
    }

    /** Takes samples until {@code queue} gives {@code wanted}; empties the other queues. */
    private static void sampleUntil(
            PhoenixOdometryThread thread, Queue<Arrival> queue, boolean wanted, Queue<?>... others)
            throws InterruptedException {
        long end = System.nanoTime() + 5_000_000_000L;
        boolean got;
        do {
            thread.sampleOnce();
            got = queue.remove() == Arrival.GOOD;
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
