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
        corrections.odometryUpdated(t, new double[] {t});
    }

    private static Seen seen(double timestamp, double x, double y, double stdDev) {
        return new Seen(
                timestamp,
                new Pose2d(x, y, Rotation2d.ZERO),
                VecBuilder.fill(stdDev, stdDev, Double.POSITIVE_INFINITY));
    }

    private Pose2d apply(List<Seen> measurements) {
        estimator.resetPosition(Rotation2d.ZERO, wheels(0.0), Pose2d.ZERO);
        corrections.reset(-0.02);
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
        kept.odometryUpdated(10.0, new double[] {10.0});
        kept.add(Pose2d.ZERO, 8.9, seen(0, 0, 0, 0.05).stdDevs());
        assertEquals(List.of(), given, "older than a second: not used");
        kept.add(Pose2d.ZERO, 9.1, seen(0, 0, 0, 0.05).stdDevs());
        assertEquals(List.of(9.1), given);
        assertEquals(1, kept.keptCount());
        kept.odometryUpdated(10.0, new double[] {10.0});
        assertEquals(1, kept.keptCount());
        kept.odometryUpdated(10.2, new double[] {10.0, 10.2});
        assertEquals(0, kept.keptCount(), "forgotten, or a whole match of them would pile up");
    }

    /** The estimator has no history to correct yet, and must not be given it later either. */
    @Test
    void aMeasurementBeforeAnyOdometryIsDropped() {
        List<Double> given = new ArrayList<>();
        VisionCorrections fresh = new VisionCorrections((pose, timestamp, stdDevs) -> given.add(timestamp));
        fresh.add(Pose2d.ZERO, 1.0, seen(0, 0, 0, 0.05).stdDevs());
        fresh.odometryUpdated(2.0, new double[] {2.0});
        fresh.add(Pose2d.ZERO, 1.9, seen(0, 0, 0, 0.05).stdDevs());
        fresh.reset(2.0);
        fresh.add(Pose2d.ZERO, 1.95, seen(0, 0, 0, 0.05).stdDevs());
        assertEquals(List.of(1.9), given);
        assertEquals(0, fresh.keptCount());
    }

    @Test
    void correctionsFromBeforeAResetDoNotComeBack() {
        apply(List.of(seen(1.9, 5.0, 3.0, 0.02)));
        estimator.resetPosition(Rotation2d.ZERO, wheels(2.0), Pose2d.ZERO);
        corrections.reset(2.0);
        for (int i = 101; i <= 110; i++) {
            estimator.updateWithTime(i * 0.02, Rotation2d.ZERO, wheels(2.0));
            corrections.odometryUpdated(i * 0.02, new double[] {i * 0.02});
        }
        corrections.add(Pose2d.ZERO, 2.1, seen(0, 0, 0, 0.02).stdDevs());
        assertSame(Pose2d.ZERO, estimator.getEstimatedPosition());
    }

    /** On WPILib's estimator, which gives such a frame to its first sample after the reset. */
    @Test
    void aFrameFromBeforeAResetThatArrivesLateChangesNothing() {
        apply(List.of());
        estimator.resetPosition(Rotation2d.ZERO, wheels(2.0), Pose2d.ZERO);
        corrections.reset(2.0);
        estimator.updateWithTime(2.02, Rotation2d.ZERO, wheels(2.0));
        corrections.odometryUpdated(2.02, new double[] {2.02});
        Seen late = seen(1.99, 5.0, 3.0, 0.02);
        corrections.add(late.pose(), late.timestamp(), late.stdDevs());
        assertSame(Pose2d.ZERO, estimator.getEstimatedPosition());

        // Nor when a later frame makes the kept ones be given again.
        estimator.updateWithTime(2.04, Rotation2d.ZERO, wheels(2.0));
        corrections.odometryUpdated(2.04, new double[] {2.04});
        corrections.add(Pose2d.ZERO, 2.03, late.stdDevs());
        assertSame(Pose2d.ZERO, estimator.getEstimatedPosition());
        assertEquals(1, corrections.keptCount());
    }

    /** The reset is at 5.01, in the loop that began at 5.00. */
    @Test
    void framesCountFromTheBeginningOfTheLoopAfterAReset() {
        List<Double> given = new ArrayList<>();
        VisionCorrections kept = new VisionCorrections((pose, timestamp, stdDevs) -> given.add(timestamp));
        Matrix<N3, N1> stdDevs = seen(0, 0, 0, 0.05).stdDevs();
        kept.odometryUpdated(5.0, new double[] {4.98, 4.99});
        kept.add(Pose2d.ZERO, 4.9, stdDevs);
        assertEquals(List.of(4.9), given, "no reset yet");

        kept.reset(5.0);
        // The rest of the same loop can still bring odometry, if the reset came before it.
        kept.odometryUpdated(5.0, new double[] {4.995});
        kept.add(Pose2d.ZERO, 4.999, stdDevs);
        kept.add(Pose2d.ZERO, 5.2, stdDevs);
        // A long loop later, with every sample from before the reset.
        kept.odometryUpdated(5.1, new double[] {4.996, 5.0});
        for (double before : new double[] {4.9, 5.005, 5.03, 5.0999}) {
            kept.add(Pose2d.ZERO, before, stdDevs);
        }
        assertEquals(List.of(4.9), given);
        kept.add(Pose2d.ZERO, 5.1, stdDevs);
        kept.odometryUpdated(5.12, new double[] {5.11, 5.12}); // later loops move nothing
        kept.add(Pose2d.ZERO, 5.105, stdDevs);
        kept.odometryUpdated(5.6, new double[] {5.59, 5.6});
        kept.add(Pose2d.ZERO, 5.5, stdDevs);
        assertEquals(List.of(4.9, 5.1, 5.105, 5.5), given);
    }

    @Test
    void aLoopWithoutSamplesAfterAResetStillSaysWhenItWas() {
        List<Double> given = new ArrayList<>();
        VisionCorrections kept = new VisionCorrections((pose, timestamp, stdDevs) -> given.add(timestamp));
        Matrix<N3, N1> stdDevs = seen(0, 0, 0, 0.05).stdDevs();
        kept.reset(5.0);
        kept.odometryUpdated(5.02, new double[] {});
        kept.add(Pose2d.ZERO, 5.02, stdDevs);
        assertEquals(List.of(), given, "the estimator has no odometry yet");
        kept.odometryUpdated(5.04, new double[] {5.03});
        kept.add(Pose2d.ZERO, 5.01, stdDevs);
        kept.add(Pose2d.ZERO, 5.03, stdDevs);
        assertEquals(List.of(5.03), given);
    }

    /** At exactly a second old a measurement is still used, kept and given again. */
    @Test
    void theSecondIsCountedFromTheNewestSample() {
        List<Double> given = new ArrayList<>();
        VisionCorrections kept = new VisionCorrections((pose, timestamp, stdDevs) -> given.add(timestamp));
        Matrix<N3, N1> stdDevs = seen(0, 0, 0, 0.05).stdDevs();
        kept.odometryUpdated(10.0, new double[] {9.5, 9.75, 10.0});
        kept.add(Pose2d.ZERO, 8.98, stdDevs);
        assertEquals(List.of(), given);
        kept.add(Pose2d.ZERO, 9.0, stdDevs);
        kept.add(Pose2d.ZERO, 9.02, stdDevs);
        assertEquals(List.of(9.0, 9.02), given);
        kept.odometryUpdated(10.0, new double[] {10.0});
        assertEquals(2, kept.keptCount());
        kept.odometryUpdated(10.01, new double[] {10.01});
        assertEquals(1, kept.keptCount(), "9.0 is forgotten");
        kept.odometryUpdated(10.03, new double[] {10.03});
        assertEquals(0, kept.keptCount());
    }

    /** Two cameras can take a frame at the same moment: the first is not given twice. */
    @Test
    void onlyNewerMeasurementsAreGivenAgainEachWithItsOwnStdDevs() {
        List<Seen> given = new ArrayList<>();
        VisionCorrections kept =
                new VisionCorrections(
                        (pose, timestamp, stdDevs) -> given.add(new Seen(timestamp, pose, stdDevs)));
        kept.odometryUpdated(10.0, new double[] {10.0});
        Seen newest = seen(9.9, 1.0, 1.0, 0.1);
        Seen first = seen(9.5, 2.0, 2.0, 0.2);
        Seen second = seen(9.5, 3.0, 3.0, 0.3);
        for (Seen m : List.of(newest, first, second)) {
            kept.add(m.pose(), m.timestamp(), m.stdDevs());
        }
        assertEquals(List.of(newest, first, newest, second, newest), given);
    }

    /** The estimator forgets its odometry in a reset, and must not be corrected before it has some. */
    @Test
    void odometryFromBeforeAResetDoesNotCount() {
        List<Double> given = new ArrayList<>();
        VisionCorrections kept = new VisionCorrections((pose, timestamp, stdDevs) -> given.add(timestamp));
        Matrix<N3, N1> stdDevs = seen(0, 0, 0, 0.05).stdDevs();
        kept.odometryUpdated(5.0, new double[] {5.0});
        kept.reset(5.0);
        kept.odometryUpdated(5.02, new double[] {});
        kept.add(Pose2d.ZERO, 5.03, stdDevs);
        assertEquals(List.of(), given);
        kept.odometryUpdated(5.04, new double[] {5.04});
        kept.add(Pose2d.ZERO, 5.03, stdDevs);
        assertEquals(List.of(5.03), given);
    }
}
