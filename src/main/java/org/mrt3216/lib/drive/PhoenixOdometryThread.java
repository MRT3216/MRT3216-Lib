// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.LockSupport;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.DoubleSupplier;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.util.Alert;

/**
 * Reads high-frequency drive measurements on a background thread and hands them to the main loop
 * through queues.
 *
 * <p>On a CAN FD bus the thread blocks on {@code waitForAll} so every module is sampled at the same
 * instant (time-synchronized with Phoenix Pro). The main loop drains the queues once per cycle and
 * replays every sample through the pose estimator, which is why odometry stays accurate at speed.
 */
public final class PhoenixOdometryThread extends Thread {
    /** Held while the main loop reads the queues so the thread does not write mid-read. */
    public static final Lock ODOMETRY_LOCK = new ReentrantLock();

    /**
     * A signal older than this has stopped arriving. Signals come every 4 ms at 250 Hz (10 ms at 100
     * Hz), so this allows a lost frame or two.
     */
    static final double MAX_SIGNAL_AGE_SECS = 0.02;

    /**
     * A position older than this is too old for odometry. Looser than {@link #MAX_SIGNAL_AGE_SECS},
     * so a short hiccup of the whole bus does not throw away the distance driven during it: see {@link
     * OdometryGuard}.
     */
    static final double MAX_POSITION_AGE_SECS = 0.04;

    /** Each sample is stamped at least this long after the one before it, seconds. */
    private static final double MIN_SAMPLE_STEP_SECS = 1e-6;

    private final Lock signalsLock = new ReentrantLock();
    private BaseStatusSignal[] phoenixSignals = new BaseStatusSignal[0];
    private final List<DoubleSupplier> genericSignals = new ArrayList<>();
    private final List<Queue<Double>> phoenixQueues = new ArrayList<>();
    private final List<Queue<Double>> genericQueues = new ArrayList<>();
    private final List<Queue<Double>> timestampQueues = new ArrayList<>();

    /** Delay of the last sample that had a fresh signal, seconds. */
    private double lastLatencySecs = 0.0;

    private double lastSampleTime = Double.NEGATIVE_INFINITY;

    private double frequencyHz = 250.0;
    private boolean canFd = true;

    private final List<BaseStatusSignal[]> arrivalSignals = new ArrayList<>();
    private final List<Queue<Arrival>> arrivalQueues = new ArrayList<>();

    private final List<BaseStatusSignal> frameTimeSignals = new ArrayList<>();
    private final List<Queue<Double>> frameTimeQueues = new ArrayList<>();

    private final List<BaseStatusSignal> isNewSignals = new ArrayList<>();
    private final List<Queue<Boolean>> isNewQueues = new ArrayList<>();
    /** For each of those, the {@link #frameTime} in the last sample. */
    private final List<Double> lastFrameTimes = new ArrayList<>();

    private static PhoenixOdometryThread instance = null;

    /** Static because an alert name can be used once per program, and tests build several threads. */
    static final Alert ERROR_ALERT =
            new Alert("Drive/OdometryThreadError", "Odometry thread error.", Alert.Level.HIGH);
    private boolean errorReported = false;

    /** Returns the single odometry thread. */
    public static synchronized PhoenixOdometryThread getInstance() {
        if (instance == null) {
            instance = new PhoenixOdometryThread();
        }
        return instance;
    }

    /** For tests. A robot uses {@link #getInstance()}. */
    PhoenixOdometryThread() {
        setName("PhoenixOdometryThread");
        setDaemon(true);
    }

    /** Sets the sample rate and bus type. Call before {@link #start()}. */
    public void configure(double frequencyHz, boolean canFd) {
        this.frequencyHz = frequencyHz;
        this.canFd = canFd;
    }

    /** Sample rate in Hz. */
    public double getFrequencyHz() {
        return frequencyHz;
    }

    @Override
    public synchronized void start() {
        // Only start if something registered (e.g. not in sim or replay) and not already running.
        if (!timestampQueues.isEmpty() && !isAlive()) {
            super.start();
        }
    }

    /** Registers a Phoenix signal to be read from the thread. */
    public Queue<Double> registerSignal(StatusSignal<Angle> signal) {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        signalsLock.lock();
        ODOMETRY_LOCK.lock();
        try {
            BaseStatusSignal[] newSignals = new BaseStatusSignal[phoenixSignals.length + 1];
            System.arraycopy(phoenixSignals, 0, newSignals, 0, phoenixSignals.length);
            newSignals[phoenixSignals.length] = signal;
            phoenixSignals = newSignals;
            phoenixQueues.add(queue);
        } finally {
            signalsLock.unlock();
            ODOMETRY_LOCK.unlock();
        }
        return queue;
    }

    /** Registers a generic (non-Phoenix) signal to be read from the thread. */
    public Queue<Double> registerSignal(DoubleSupplier signal) {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        signalsLock.lock();
        ODOMETRY_LOCK.lock();
        try {
            genericSignals.add(signal);
            genericQueues.add(queue);
        } finally {
            signalsLock.unlock();
            ODOMETRY_LOCK.unlock();
        }
        return queue;
    }

    /** Returns a new queue that receives the timestamp of each sample. */
    public Queue<Double> makeTimestampQueue() {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        ODOMETRY_LOCK.lock();
        try {
            timestampQueues.add(queue);
        } finally {
            ODOMETRY_LOCK.unlock();
        }
        return queue;
    }

    /**
     * Returns a new queue that receives, for each sample, what these signals are worth. Pass the
     * same objects given to {@link #registerSignal(StatusSignal)}: the thread refreshes those.
     */
    Queue<Arrival> makeArrivalQueue(BaseStatusSignal... signals) {
        Queue<Arrival> queue = new ArrayBlockingQueue<>(20);
        ODOMETRY_LOCK.lock();
        try {
            arrivalSignals.add(signals.clone());
            arrivalQueues.add(queue);
        } finally {
            ODOMETRY_LOCK.unlock();
        }
        return queue;
    }

    /**
     * Returns a new queue that receives, for each sample, the {@link #frameTime} of this signal. Pass
     * the same object given to {@link #registerSignal(StatusSignal)}.
     */
    public Queue<Double> makeFrameTimeQueue(BaseStatusSignal signal) {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        ODOMETRY_LOCK.lock();
        try {
            frameTimeSignals.add(signal);
            frameTimeQueues.add(queue);
        } finally {
            ODOMETRY_LOCK.unlock();
        }
        return queue;
    }

    /**
     * Returns a new queue that receives, for each sample, whether a new message of this signal came
     * since the sample before, also one with the same value. Pass the same object given to {@link
     * #registerSignal(StatusSignal)}.
     */
    Queue<Boolean> makeIsNewQueue(BaseStatusSignal signal) {
        Queue<Boolean> queue = new ArrayBlockingQueue<>(20);
        ODOMETRY_LOCK.lock();
        try {
            isNewSignals.add(signal);
            isNewQueues.add(queue);
            lastFrameTimes.add(Double.NaN);
        } finally {
            ODOMETRY_LOCK.unlock();
        }
        return queue;
    }

    /**
     * When the frame with this value reached the robot, seconds on Phoenix's clock. The same for every
     * copy of the signal that holds that frame, so it tells which of two values came first.
     */
    static double frameTime(BaseStatusSignal signal) {
        return signal.getAllTimestamps().getSystemTimestamp().getTime();
    }

    /** Whether a signal's last read worked and is recent. A dead device's value just freezes. */
    static boolean isArriving(BaseStatusSignal signal) {
        return isArriving(signal, MAX_POSITION_AGE_SECS);
    }

    /**
     * The same with another age limit. The status alone is not enough: Phoenix keeps it OK for some
     * tenths of a second after the last frame.
     */
    static boolean isArriving(BaseStatusSignal signal, double maxAgeSecs) {
        return signal.getStatus().isOK() && signal.getTimestamp().getLatency() <= maxAgeSecs;
    }

    /** What one sample of some signals is worth. */
    enum Arrival {
        /** All of them were arriving. */
        GOOD,
        /**
         * For at least one no frame came in time, but none is older than {@link #MAX_POSITION_AGE_SECS}.
         * The values are the last true ones. Phoenix calls a signal stale within two sample periods.
         */
        LATE,
        /** At least one is too old, or its read failed for another reason. */
        BAD
    }

    static Arrival arrival(BaseStatusSignal... signals) {
        Arrival worst = Arrival.GOOD;
        for (BaseStatusSignal signal : signals) {
            if (isArriving(signal)) {
                continue;
            }
            boolean justLate =
                    signal.getStatus() == StatusCode.CanMessageStale
                            && signal.getTimestamp().getLatency() <= MAX_POSITION_AGE_SECS;
            if (!justLate) {
                return Arrival.BAD;
            }
            worst = Arrival.LATE;
        }
        return worst;
    }

    /**
     * When a sample was taken: now minus the average delay of the signals. While nothing arrives the
     * last known delay stays, so the times run on evenly. The result is always after the previous
     * sample: the pose estimator needs samples in order, or it puts vision at the wrong place.
     */
    double sampleTime(double now, boolean[] statusOk, double[] latencySecs) {
        double latency = averageFreshLatency(statusOk, latencySecs);
        if (!Double.isNaN(latency)) {
            lastLatencySecs = latency;
        }
        lastSampleTime = Math.max(now - lastLatencySecs, lastSampleTime + MIN_SAMPLE_STEP_SECS);
        return lastSampleTime;
    }

    private double sampleTime(double now, BaseStatusSignal[] signals) {
        boolean[] statusOk = new boolean[signals.length];
        double[] latencySecs = new double[signals.length];
        for (int i = 0; i < signals.length; i++) {
            statusOk[i] = signals[i].getStatus().isOK();
            latencySecs[i] = signals[i].getTimestamp().getLatency();
        }
        return sampleTime(now, statusOk, latencySecs);
    }

    /**
     * Mean age of the signals that are still arriving, seconds. A device that dropped off the bus
     * keeps its last timestamp, so its age grows without limit: counting it would push the time of
     * every sample further into the past, and vision would then be fused at the wrong place.
     *
     * @param statusOk for each signal, whether its last read worked
     * @param latencySecs for each signal, its age
     * @return NaN when no signal is fresh
     */
    static double averageFreshLatency(boolean[] statusOk, double[] latencySecs) {
        double total = 0.0;
        int fresh = 0;
        for (int i = 0; i < latencySecs.length; i++) {
            if (isFresh(statusOk[i], latencySecs[i])) {
                total += latencySecs[i];
                fresh++;
            }
        }
        return fresh > 0 ? total / fresh : Double.NaN;
    }

    /** Whether a signal's age may count: its last read worked and it is not older than the limit. */
    static boolean isFresh(boolean statusOk, double latencySecs) {
        return statusOk && latencySecs >= 0.0 && latencySecs <= MAX_SIGNAL_AGE_SECS;
    }

    @Override
    public void run() {
        while (true) {
            try {
                sampleOnce();
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return;
            } catch (RuntimeException e) {
                // Without this the thread would end and the robot would lose odometry with no sign of
                // why. One bad read skips one sample instead.
                reportError(e);
                // A read that fails at once must not spin this thread at full speed.
                LockSupport.parkNanos((long) (1e9 / frequencyHz));
            }
        }
    }

    /** Waits for the next set of signals and queues one sample of each. */
    void sampleOnce() throws InterruptedException {
        // Wait for updates from all signals
        signalsLock.lock();
        try {
            if (canFd && phoenixSignals.length > 0) {
                BaseStatusSignal.waitForAll(2.0 / frequencyHz, phoenixSignals);
            } else {
                // waitForAll cannot block on several signals on a non-FD bus, so poll instead.
                Thread.sleep((long) (1000.0 / frequencyHz));
                if (phoenixSignals.length > 0) {
                    BaseStatusSignal.refreshAll(phoenixSignals);
                }
            }
        } finally {
            signalsLock.unlock();
        }

        // Save new data to queues
        ODOMETRY_LOCK.lock();
        try {
            // Sample time is now minus the average CAN latency. Phoenix timestamps use a
            // different clock from the robot's, so this is close but not exact.
            double timestamp = sampleTime(Timer.getMonotonicTimestamp(), phoenixSignals);

            // Read everything before queueing anything, so an error cannot leave the queues uneven.
            double[] phoenixValues = new double[phoenixSignals.length];
            for (int i = 0; i < phoenixValues.length; i++) {
                phoenixValues[i] = phoenixSignals[i].getValueAsDouble();
            }
            double[] genericValues = new double[genericSignals.size()];
            for (int i = 0; i < genericValues.length; i++) {
                genericValues[i] = genericSignals.get(i).getAsDouble();
            }
            Arrival[] arrivals = new Arrival[arrivalSignals.size()];
            for (int i = 0; i < arrivals.length; i++) {
                arrivals[i] = arrival(arrivalSignals.get(i));
            }
            double[] frameTimes = new double[frameTimeSignals.size()];
            for (int i = 0; i < frameTimes.length; i++) {
                frameTimes[i] = frameTime(frameTimeSignals.get(i));
            }
            double[] isNewFrameTimes = new double[isNewSignals.size()];
            for (int i = 0; i < isNewFrameTimes.length; i++) {
                isNewFrameTimes[i] = frameTime(isNewSignals.get(i));
            }

            for (int i = 0; i < phoenixValues.length; i++) {
                phoenixQueues.get(i).offer(phoenixValues[i]);
            }
            for (int i = 0; i < genericValues.length; i++) {
                genericQueues.get(i).offer(genericValues[i]);
            }
            for (int i = 0; i < arrivals.length; i++) {
                arrivalQueues.get(i).offer(arrivals[i]);
            }
            for (int i = 0; i < frameTimes.length; i++) {
                frameTimeQueues.get(i).offer(frameTimes[i]);
            }
            for (int i = 0; i < isNewFrameTimes.length; i++) {
                isNewQueues.get(i).offer(isNewFrameTimes[i] != lastFrameTimes.get(i));
                lastFrameTimes.set(i, isNewFrameTimes[i]);
            }
            for (Queue<Double> timestampQueue : timestampQueues) {
                timestampQueue.offer(timestamp);
            }
        } finally {
            ODOMETRY_LOCK.unlock();
        }
    }

    /** Raises a sticky alert, and prints the first error to the Driver Station. */
    private void reportError(RuntimeException e) {
        ERROR_ALERT.setText("Odometry thread error, samples were lost: " + e);
        ERROR_ALERT.set(true);
        if (!errorReported) {
            errorReported = true;
            DriverStationErrors.reportError("Odometry thread error: " + e, e.getStackTrace());
        }
    }
}
