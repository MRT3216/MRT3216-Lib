// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** {@link VisionCorrections} on WPILib's real estimator: order of arrival must not matter. */
class VisionCorrectionsTest {
    private record Seen(double timestamp, Pose2d pose, Matrix<N3, N1> stdDevs) {}

    private final SwerveDrivePoseEstimator estimator =
            new SwerveDrivePoseEstimator(
                    new SwerveDriveKinematics(
                            new Translation2d(0.3, 0.3),
                            new Translation2d(0.3, -0.3),
                            new Translation2d(-0.3, 0.3),
                            new Translation2d(-0.3, -0.3)),
                    Rotation2d.ZERO,
                    wheels(0.0),
                    Pose2d.ZERO);
    private final VisionCorrections corrections =
            new VisionCorrections(estimator::addVisionMeasurement);

    private static SwerveModulePosition[] wheels(double meters) {
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            positions[i] = new SwerveModulePosition(meters, Rotation2d.ZERO);
        }
        return positions;
    }

    /** Two seconds of odometry, driving forward at 1 m/s. */
    private void drive() {
        for (int i = 0; i <= 100; i++) {
            odometry(i * 0.02);
        }
    }

    private void odometry(double t) {
        estimator.updateWithTime(t, Rotation2d.ZERO, wheels(t));
        corrections.odometryUpdated(t);
    }

    private static Seen seen(double timestamp, double x, double y, double stdDev) {
        return new Seen(
                timestamp,
                new Pose2d(x, y, Rotation2d.ZERO),
                VecBuilder.fill(stdDev, stdDev, Double.POSITIVE_INFINITY));
    }

    private Pose2d apply(List<Seen> measurements) {
        estimator.resetPosition(Rotation2d.ZERO, wheels(0.0), Pose2d.ZERO);
        corrections.reset();
        drive();
        measurements.forEach(m -> corrections.add(m.pose(), m.timestamp(), m.stdDevs()));
        return estimator.getEstimatedPosition();
    }

    private static void assertSame(Pose2d expected, Pose2d actual) {
        assertEquals(expected.getX(), actual.getX(), 1e-9);
        assertEquals(expected.getY(), actual.getY(), 1e-9);
    }

    @Test
    void anyOrderOfArrivalGivesTheSamePose() {
        Random random = new Random(3216);
        List<Seen> inOrder = new ArrayList<>();
        for (int i = 0; i < 20; i++) {
            double t = 1.1 + random.nextDouble() * 0.9;
            inOrder.add(
                    seen(t, t + 0.3 + 0.1 * random.nextGaussian(), 0.5, 0.02 + 0.2 * random.nextDouble()));
        }
        inOrder.sort(Comparator.comparingDouble(Seen::timestamp));
        // What WPILib's estimator gives by itself when nothing is late.
        drive();
        inOrder.forEach(m -> estimator.addVisionMeasurement(m.pose(), m.timestamp(), m.stdDevs()));
        Pose2d expected = estimator.getEstimatedPosition();

        assertSame(expected, apply(inOrder));
        for (int i = 0; i < 10; i++) {
            List<Seen> shuffled = new ArrayList<>(inOrder);
            Collections.shuffle(shuffled, random);
            assertSame(expected, apply(shuffled));
        }
    }

    @Test
    void aMeasurementOlderThanWhatIsKeptChangesNothing() {
        Pose2d corrected = apply(List.of(seen(1.9, 2.4, 0.5, 0.05)));
        corrections.add(Pose2d.ZERO, 2.0 - VisionCorrections.KEEP_SECS - 0.1, seen(0, 0, 0, 0.05).stdDevs());
        assertSame(corrected, estimator.getEstimatedPosition());
    }

    /** One second, written out: past the estimator's own 1.5 s of history it would ignore them. */
    @Test
    void measurementsAreKeptForOneSecond() {
        List<Double> given = new ArrayList<>();
        VisionCorrections kept = new VisionCorrections((pose, timestamp, stdDevs) -> given.add(timestamp));
        kept.odometryUpdated(10.0);
        kept.add(Pose2d.ZERO, 8.9, seen(0, 0, 0, 0.05).stdDevs());
        assertEquals(List.of(), given, "older than a second: not used");
        kept.add(Pose2d.ZERO, 9.1, seen(0, 0, 0, 0.05).stdDevs());
        assertEquals(List.of(9.1), given);
        assertEquals(1, kept.keptCount());
        kept.odometryUpdated(10.0);
        assertEquals(1, kept.keptCount());
        kept.odometryUpdated(10.2);
        assertEquals(0, kept.keptCount(), "forgotten, or a whole match of them would pile up");
    }

    /** The estimator has no history to correct yet, and must not be given it later either. */
    @Test
    void aMeasurementBeforeAnyOdometryIsDropped() {
        List<Double> given = new ArrayList<>();
        VisionCorrections fresh = new VisionCorrections((pose, timestamp, stdDevs) -> given.add(timestamp));
        fresh.add(Pose2d.ZERO, 1.0, seen(0, 0, 0, 0.05).stdDevs());
        fresh.odometryUpdated(2.0);
        fresh.add(Pose2d.ZERO, 1.9, seen(0, 0, 0, 0.05).stdDevs());
        fresh.reset();
        fresh.add(Pose2d.ZERO, 1.95, seen(0, 0, 0, 0.05).stdDevs());
        assertEquals(List.of(1.9), given);
        assertEquals(0, fresh.keptCount());
    }

    @Test
    void correctionsFromBeforeAResetDoNotComeBack() {
        apply(List.of(seen(1.9, 5.0, 3.0, 0.02)));
        estimator.resetPosition(Rotation2d.ZERO, wheels(2.0), Pose2d.ZERO);
        corrections.reset();
        for (int i = 101; i <= 110; i++) {
            estimator.updateWithTime(i * 0.02, Rotation2d.ZERO, wheels(2.0));
            corrections.odometryUpdated(i * 0.02);
        }
        corrections.add(Pose2d.ZERO, 2.1, seen(0, 0, 0, 0.02).stdDevs());
        assertSame(Pose2d.ZERO, estimator.getEstimatedPosition());
    }
}
