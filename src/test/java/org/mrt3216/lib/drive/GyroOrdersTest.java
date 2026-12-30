// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO.GyroIOInputs;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Every order in which, over seven loops, a gyro can drop out, come back, drop out again, reboot and
 * report it, with the odometry thread queueing an old yaw late in any one loop. {@link
 * GyroStatusFilter} and {@link GyroHeading} run as in {@link SwerveDrive}, on a scripted Pigeon. The
 * wheels are right, so the heading must always be the robot's.
 */
class GyroOrdersTest {
    private static final int SCRIPTED_LOOPS = 7;
    private static final int NEVER = 1000;
    private static final int[] LOOPS_OR_NEVER = {0, 1, 2, 3, 4, 5, 6, NEVER};

    /** A heading may be off by the turn of an unnoticed gap of 40 ms, at 1 degree per loop. */
    private static final double TURNING_LIMIT_DEGREES = 4.0;

    @Test
    void noOrderMovesTheHeadingBeyondWhatIsAccepted() {
        int runs = 0;
        int accepted = 0;
        for (double facing : new double[] {90.0, 6.0}) {
            for (double turnPerLoop : new double[] {0.0, 1.0}) {
                for (int frames = 0; frames < 1 << SCRIPTED_LOOPS; frames++) {
                    for (int lateSample : LOOPS_OR_NEVER) {
                        for (int reboot : LOOPS_OR_NEVER) {
                            for (int reportAfter : new int[] {0, 1, 2, 18}) {
                                Order order = new Order(facing, turnPerLoop, frames, lateSample, reboot, reportAfter);
                                double off = new Bench(order).play();
                                double limit = 1e-6 + (turnPerLoop > 0.0 ? TURNING_LIMIT_DEGREES : 0.0);
                                if (order.isAcceptedGap()) {
                                    limit += turnPerLoop > 0.0 ? GyroHeading.JUMP_DEGREES : facing;
                                    accepted++;
                                }
                                assertTrue(off <= limit, () -> off + " degrees off: " + order);
                                runs++;
                            }
                        }
                    }
                }
            }
        }
        assertTrue(accepted > 0 && accepted < runs / 4, accepted + " of " + runs);
    }

    /**
     * @param facing the robot's heading, and the gyro's yaw, at first, degrees
     * @param frames bit i: whether a yaw frame comes in in loop i
     * @param lateSample the loop in which the thread reads the yaw just before the new frame, and
     *     queues it just after the main loop emptied the queue
     * @param reboot the loop from which the gyro counts from zero
     * @param reportAfter how many loops later the main loop sees the report
     */
    private record Order(
            double facing, double turnPerLoop, int frames, int lateSample, int reboot, int reportAfter) {
        boolean frameIn(int loop) {
            return loop < 0 || loop >= SCRIPTED_LOOPS || (frames >> loop & 1) == 1;
        }

        /**
         * The gap in GyroHeading's comment: a jump of 10 degrees or less, with no loop in which the gyro
         * was seen to be gone, before the report.
         */
        boolean isAcceptedGap() {
            if (reboot == NEVER || facing > GyroHeading.JUMP_DEGREES) {
                return false;
            }
            int lastOld = reboot - 1;
            while (!frameIn(lastOld)) {
                lastOld--;
            }
            int firstNew = reboot;
            while (!frameIn(firstNew)) {
                firstNew++;
            }
            boolean seenGone = firstNew - lastOld > 2;
            return !seenGone && reboot + reportAfter > firstNew;
        }
    }

    private record Frame(double yawDegrees, double timeSecs) {}

    private record Sample(Frame frame, double wheelDegrees, double truthDegrees) {}

    private static final class Bench {
        private final Order order;
        private final GyroStatusFilter filter = new GyroStatusFilter();
        private final GyroIOInputs inputs = new GyroIOInputs();
        private final GyroHeading heading = new GyroHeading();
        private final Queue<Double> times = new ArrayDeque<>();
        private final Queue<Double> yaws = new ArrayDeque<>();
        private final Queue<Double> frameTimes = new ArrayDeque<>();
        private final List<Sample> queued = new ArrayList<>();
        private double truth;
        private double yawAtZero = 0.0;
        private double turnedSinceSample = 0.0;
        private Frame newest;

        Bench(Order order) {
            this.order = order;
            truth = order.facing();
            newest = new Frame(truth, -0.105);
        }

        private Sample read() {
            Sample sample = new Sample(newest, turnedSinceSample, truth);
            turnedSinceSample = 0.0;
            return sample;
        }

        /** Returns how far the heading was off at worst, degrees. */
        double play() {
            double worst = 0.0;
            for (int loop = -4; loop < SCRIPTED_LOOPS + 48; loop++) {
                double now = loop * 0.02;
                queued.add(read());
                if (loop == order.reboot()) {
                    yawAtZero = truth;
                }
                // The robot turns only once the gyro's yaw is used.
                double turn = loop > -3 ? order.turnPerLoop() : 0.0;
                truth += turn;
                turnedSinceSample += turn;
                Sample late = loop == order.lateSample() ? read() : null;
                if (order.frameIn(loop)) {
                    newest = new Frame(truth - yawAtZero, now - 0.005);
                }
                if (late == null) {
                    queued.add(read());
                }
                boolean reported =
                        order.reboot() != NEVER && loop == order.reboot() + order.reportAfter();
                worst = Math.max(worst, mainLoop(now, reported));
                queued.clear();
                if (late != null) {
                    queued.add(late);
                }
            }
            return worst;
        }

        private double mainLoop(double now, boolean reported) {
            for (Sample sample : queued) {
                times.add(now);
                yaws.add(sample.frame().yawDegrees());
                frameTimes.add(sample.frame().timeSecs());
            }
            boolean yawOk = now - newest.timeSecs() <= PhoenixOdometryThread.MAX_POSITION_AGE_SECS;
            inputs.resetOccurred = reported;
            filter.update(inputs, yawOk, yawOk, yawOk, times, yaws, frameTimes, newest.timeSecs());
            Rotation2d[] yawSamples = inputs.odometryYawPositions;
            heading.startLoop(inputs.connected && yawSamples.length > 0, reported);
            double worst = 0.0;
            for (int i = 0; i < queued.size(); i++) {
                Rotation2d yaw =
                        i < yawSamples.length && inputs.odometryYawIsNew[i] ? yawSamples[i] : null;
                Sample sample = queued.get(i);
                Rotation2d is = heading.sample(yaw, Math.toRadians(sample.wheelDegrees()));
                Rotation2d shouldBe = Rotation2d.fromDegrees(sample.truthDegrees());
                worst = Math.max(worst, Math.abs(is.minus(shouldBe).getDegrees()));
            }
            return worst;
        }
    }
}
