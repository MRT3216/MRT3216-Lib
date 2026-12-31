// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.BaseStatusSignal;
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
     * so a short hiccup of the whole bus does not throw away the distance driven during it.
     */
    static final double MAX_POSITION_AGE_SECS = 0.04;

    /**
     * Samples kept for a loop that comes late: one second at 250 Hz. A full queue drops the oldest ones, so
     * the newest always tells whether the wheels answer now.
     */
    static final int QUEUE_SAMPLES = 250;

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

    private final List<BaseStatusSignal[]> arrivingSignals = new ArrayList<>();
    private final List<Queue<Boolean>> arrivingQueues = new ArrayList<>();

    private final List<BaseStatusSignal> frameTimeSignals = new ArrayList<>();
    private final List<Queue<Double>> frameTimeQueues = new ArrayList<>();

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
        Queue<Double> queue = new ArrayBlockingQueue<>(QUEUE_SAMPLES);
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
        Queue<Double> queue = new ArrayBlockingQueue<>(QUEUE_SAMPLES);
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
        Queue<Double> queue = new ArrayBlockingQueue<>(QUEUE_SAMPLES);
        ODOMETRY_LOCK.lock();
        try {
            timestampQueues.add(queue);
        } finally {
            ODOMETRY_LOCK.unlock();
        }
        return queue;
    }

    /**
     * Returns a new queue that receives, for each sample, whether all of these signals were still
     * arriving. Pass the same objects given to {@link #registerSignal(StatusSignal)}: the thread
     * refreshes those.
     */
    public Queue<Boolean> makeArrivingQueue(BaseStatusSignal... signals) {
        Queue<Boolean> queue = new ArrayBlockingQueue<>(QUEUE_SAMPLES);
        ODOMETRY_LOCK.lock();
        try {
            arrivingSignals.add(signals.clone());
            arrivingQueues.add(queue);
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
        Queue<Double> queue = new ArrayBlockingQueue<>(QUEUE_SAMPLES);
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

    private static boolean allArriving(BaseStatusSignal[] signals, double maxAgeSecs) {
        for (BaseStatusSignal signal : signals) {
            if (!isArriving(signal, maxAgeSecs)) {
                return false;
            }
        }
        return true;
    }

    private static boolean readAgain(BaseStatusSignal[] signals) {
        boolean[] statusOk = new boolean[signals.length];
        double[] latencySecs = new double[signals.length];
        for (int i = 0; i < signals.length; i++) {
            statusOk[i] = signals[i].getStatus().isOK();
            latencySecs[i] = signals[i].getTimestamp().getLatency();
        }
        return readAgain(statusOk, latencySecs);
    }

    /**
     * Whether the waited values are too old to keep: a signal that works is old, or none works. One
     * that failed, beside fresh ones, is no reason: it stays failed, and reading the others again could
     * split a pair that belongs together.
     *
     * <p>A working signal that is old reads every signal again, on purpose: the thread stood still, or a
     * device has just gone silent, and a whole new set keeps the distance. The rare mixed pair is accepted.
     */
    static boolean readAgain(boolean[] statusOk, double[] latencySecs) {
        boolean anyOk = false;
        for (int i = 0; i < statusOk.length; i++) {
            if (statusOk[i]) {
                if (!isFresh(true, latencySecs[i])) {
                    return true;
                }
                anyOk = true;
            }
        }
        return statusOk.length > 0 && !anyOk;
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
            // This thread can stand still between the wait and here: Java stops every thread to clean up
            // memory, or the main loop holds the lock. The values are then from before that, and the
            // drive would throw them away with the distance driven since. So read again, which does not
            // wait. Otherwise the values are kept: they belong together, and a new read could pair a new
            // wheel position with an older wheel angle.
            if (readAgain(phoenixSignals)) {
                BaseStatusSignal.refreshAll(phoenixSignals);
            }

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
            boolean[] arriving = new boolean[arrivingSignals.size()];
            for (int i = 0; i < arriving.length; i++) {
                arriving[i] = allArriving(arrivingSignals.get(i), MAX_POSITION_AGE_SECS);
            }
            double[] frameTimes = new double[frameTimeSignals.size()];
            for (int i = 0; i < frameTimes.length; i++) {
                frameTimes[i] = frameTime(frameTimeSignals.get(i));
            }

            for (int i = 0; i < phoenixValues.length; i++) {
                add(phoenixQueues.get(i), phoenixValues[i]);
            }
            for (int i = 0; i < genericValues.length; i++) {
                add(genericQueues.get(i), genericValues[i]);
            }
            for (int i = 0; i < arriving.length; i++) {
                add(arrivingQueues.get(i), arriving[i]);
            }
            for (int i = 0; i < frameTimes.length; i++) {
                add(frameTimeQueues.get(i), frameTimes[i]);
            }
            for (Queue<Double> timestampQueue : timestampQueues) {
                add(timestampQueue, timestamp);
            }
        } finally {
            ODOMETRY_LOCK.unlock();
        }
    }

    /** Every queue gets one entry per sample, so they all drop the same samples. */
    private static <T> void add(Queue<T> queue, T value) {
        if (!queue.offer(value)) {
            queue.poll();
            queue.offer(value);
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
