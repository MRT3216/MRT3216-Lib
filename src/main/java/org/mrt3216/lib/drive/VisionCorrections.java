// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * Gives vision measurements to a pose estimator so that the order they arrive in does not matter.
 *
 * <p>WPILib's estimator drops every correction newer than the measurement it is given. With two
 * cameras, a frame from the slower one then erases what the faster one just corrected. This keeps
 * the recent measurements and, after a late one, gives the newer ones again, which leaves the
 * estimator exactly as if all had arrived in order of capture.
 *
 * <p>Pure: no clock or hardware, so it is unit tested and replays exactly.
 */
final class VisionCorrections {
    /** The estimator to correct, normally {@code SwerveDrivePoseEstimator::addVisionMeasurement}. */
    interface Estimator {
        void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs);
    }

    /**
     * How long measurements are kept, seconds. Shorter than the estimator's own 1.5 s history, so a
     * measurement given again is never one the estimator would ignore.
     */
    static final double KEEP_SECS = 1.0;

    private record Measurement(double timestamp, Pose2d pose, Matrix<N3, N1> stdDevs) {}

    private final Estimator estimator;
    /** Oldest first; equal timestamps in order of arrival. */
    private final List<Measurement> recent = new ArrayList<>();

    private double newestOdometry = Double.NaN;

    VisionCorrections(Estimator estimator) {
        this.estimator = estimator;
    }

    /** Call for every odometry sample given to the estimator. */
    void odometryUpdated(double timestamp) {
        newestOdometry = timestamp;
        recent.removeIf(measurement -> timestamp - measurement.timestamp() > KEEP_SECS);
    }

    /** Call when the estimator's pose is reset: corrections to the old pose must not come back. */
    void reset() {
        newestOdometry = Double.NaN;
        recent.clear();
    }

    /** Measurements kept now. For tests. */
    int keptCount() {
        return recent.size();
    }

    /** Applies one measurement, then again those captured after it. */
    void add(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
        if (!(newestOdometry - timestamp <= KEEP_SECS)) {
            // No odometry since a reset (the estimator ignores it), or older than what is kept: it
            // could only take newer corrections away.
            return;
        }
        estimator.addVisionMeasurement(pose, timestamp, stdDevs);
        for (Measurement measurement : recent) {
            if (measurement.timestamp() > timestamp) {
                estimator.addVisionMeasurement(
                        measurement.pose(), measurement.timestamp(), measurement.stdDevs());
            }
        }
        recent.add(new Measurement(timestamp, pose, stdDevs));
        recent.sort(Comparator.comparingDouble(Measurement::timestamp)); // stable
    }
}
