// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.Units;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedDoubleArray;
import org.wpilib.system.RobotController;

/**
 * Camera IO for a Limelight, read straight from NetworkTables (no LimelightLib needed). Reports
 * both MegaTag 1 and MegaTag 2 poses; {@link VisionFilter} trusts MegaTag 2 for position only.
 *
 * <p>Run it alongside PhotonVision cameras to compare them: each camera's accepted poses are logged
 * separately under {@code Vision/CameraN}.
 */
public class VisionIOLimelight implements VisionIO {
    private static final long CONNECTED_TIMEOUT_NANOS = 250_000_000L;

    private final Supplier<Rotation2d> rotationSupplier;
    private final DoubleArrayPublisher orientationPublisher;
    private final DoubleSubscriber latencySubscriber;
    private final DoubleSubscriber txSubscriber;
    private final DoubleSubscriber tySubscriber;
    private final DoubleArraySubscriber megatag1Subscriber;
    private final DoubleArraySubscriber megatag2Subscriber;

    /**
     * @param name the Limelight's hostname, e.g. {@code "limelight"}
     * @param rotationSupplier robot heading, sent to the Limelight for MegaTag 2
     */
    public VisionIOLimelight(String name, Supplier<Rotation2d> rotationSupplier) {
        NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
        this.rotationSupplier = rotationSupplier;
        orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
        latencySubscriber = table.getDoubleTopic("tl").subscribe(0.0);
        txSubscriber = table.getDoubleTopic("tx").subscribe(0.0);
        tySubscriber = table.getDoubleTopic("ty").subscribe(0.0);
        megatag1Subscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[] {});
        megatag2Subscriber =
                table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[] {});
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        // Connected if the latency value changed in the last 250 ms (NT times are nanoseconds)
        inputs.connected =
                RobotController.getMonotonicTime() - latencySubscriber.getLastChange()
                        < CONNECTED_TIMEOUT_NANOS;

        inputs.latestTargetObservation =
                new TargetObservation(
                        Rotation2d.fromDegrees(txSubscriber.get()), Rotation2d.fromDegrees(tySubscriber.get()));

        // MegaTag 2 needs the robot heading every loop
        orientationPublisher.accept(
                new double[] {rotationSupplier.get().getDegrees(), 0.0, 0.0, 0.0, 0.0, 0.0});

        Set<Integer> tagIds = new HashSet<>();
        List<PoseObservation> poseObservations = new ArrayList<>();
        readSamples(megatag1Subscriber, PoseObservationType.MEGATAG_1, tagIds, poseObservations);
        readSamples(megatag2Subscriber, PoseObservationType.MEGATAG_2, tagIds, poseObservations);

        inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
        inputs.tagIds = tagIds.stream().mapToInt(Integer::intValue).toArray();
    }

    private static void readSamples(
            DoubleArraySubscriber subscriber,
            PoseObservationType type,
            Set<Integer> tagIds,
            List<PoseObservation> poseObservations) {
        for (TimestampedDoubleArray sample : subscriber.readQueue()) {
            double[] value = sample.value;
            if (value.length < 11) {
                continue;
            }
            for (int i = 11; i < value.length; i += 7) {
                tagIds.add((int) value[i]);
            }
            // Ambiguity of the first tag applies to MegaTag 1 single-tag poses; MegaTag 2 is already
            // disambiguated by the heading.
            double ambiguity =
                    type == PoseObservationType.MEGATAG_1 && value.length >= 18 ? value[17] : 0.0;
            poseObservations.add(
                    new PoseObservation(
                            // Publish time (ns) minus pipeline latency (ms)
                            sample.timestamp * 1.0e-9 - value[6] * 1.0e-3,
                            parsePose(value),
                            ambiguity,
                            (int) value[7],
                            value[9],
                            type));
        }
    }

    /** Parses the 3D pose from a Limelight botpose array. */
    private static Pose3d parsePose(double[] raw) {
        return new Pose3d(
                raw[0],
                raw[1],
                raw[2],
                new Rotation3d(
                        Units.degreesToRadians(raw[3]),
                        Units.degreesToRadians(raw[4]),
                        Units.degreesToRadians(raw[5])));
    }
}
