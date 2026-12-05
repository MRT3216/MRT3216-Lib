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
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.DoubleSupplier;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;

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

    private final Lock signalsLock = new ReentrantLock();
    private BaseStatusSignal[] phoenixSignals = new BaseStatusSignal[0];
    private final List<DoubleSupplier> genericSignals = new ArrayList<>();
    private final List<Queue<Double>> phoenixQueues = new ArrayList<>();
    private final List<Queue<Double>> genericQueues = new ArrayList<>();
    private final List<Queue<Double>> timestampQueues = new ArrayList<>();

    private double frequencyHz = 250.0;
    private boolean canFd = true;

    private static PhoenixOdometryThread instance = null;

    /** Returns the single odometry thread. */
    public static synchronized PhoenixOdometryThread getInstance() {
        if (instance == null) {
            instance = new PhoenixOdometryThread();
        }
        return instance;
    }

    private PhoenixOdometryThread() {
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

    @Override
    public void run() {
        while (true) {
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
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return;
            } finally {
                signalsLock.unlock();
            }

            // Save new data to queues
            ODOMETRY_LOCK.lock();
            try {
                // Sample time is now minus the average CAN latency. Phoenix timestamps use a
                // different clock from the robot's, so this is close but not exact.
                double timestamp = Timer.getMonotonicTimestamp();
                double totalLatency = 0.0;
                for (BaseStatusSignal signal : phoenixSignals) {
                    totalLatency += signal.getTimestamp().getLatency();
                }
                if (phoenixSignals.length > 0) {
                    timestamp -= totalLatency / phoenixSignals.length;
                }

                for (int i = 0; i < phoenixSignals.length; i++) {
                    phoenixQueues.get(i).offer(phoenixSignals[i].getValueAsDouble());
                }
                for (int i = 0; i < genericSignals.size(); i++) {
                    genericQueues.get(i).offer(genericSignals.get(i).getAsDouble());
                }
                for (Queue<Double> timestampQueue : timestampQueues) {
                    timestampQueue.offer(timestamp);
                }
            } finally {
                ODOMETRY_LOCK.unlock();
            }
        }
    }
}
