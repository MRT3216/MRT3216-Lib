// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedDoubleArray;
import org.wpilib.system.RobotController;

/**
 * Camera IO for a Limelight, read straight from NetworkTables (no LimelightLib needed).
 *
 * <p>Every loop it sends the robot heading and turn rate (needed for MegaTag 2), and on startup it
 * pushes the camera mount from {@link CameraConfig#robotToCamera()}, so the code is the one place
 * the mount is set. It reports MegaTag 1 and MegaTag 2 robot poses; {@link VisionProcessor} logs
 * MegaTag 1 only and treats MegaTag 2 like any other pose source.
 *
 * <p>Field frame: {@code botpose} and {@code botpose_orb} start at the center of the field like
 * WPILib 2027, but their X points away from the blue wall, the opposite way. This class turns poses
 * and the heading half a turn in each direction. <b>Not checked on a Limelight</b>: check it again
 * when Limelight releases 2027 firmware, which may switch these topics to WPILib's new axes.
 */
public class VisionIOLimelight implements VisionIO {
    private static final long CONNECTED_TIMEOUT_NANOS = 250_000_000L;
    /** Values per tag in the raw-fiducial part of a botpose array. */
    private static final int VALUES_PER_TAG = 7;

    private final DoubleArrayPublisher orientationPublisher;
    private final DoubleArrayPublisher cameraPosePublisher;
    private final double[] cameraPose;
    private final DoubleSubscriber latencySubscriber;
    private final DoubleSubscriber hasTargetSubscriber;
    private final DoubleSubscriber txSubscriber;
    private final DoubleSubscriber tySubscriber;
    private final DoubleArraySubscriber megatag1Subscriber;
    private final DoubleArraySubscriber megatag2Subscriber;

    /** @param camera the Limelight; {@code name} is its hostname, e.g. {@code "limelight"} */
    public VisionIOLimelight(CameraConfig camera) {
        NetworkTable table = NetworkTableInstance.getDefault().getTable(camera.name());
        orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
        cameraPosePublisher = table.getDoubleArrayTopic("camerapose_robotspace_set").publish();
        cameraPose = limelightCameraPose(camera.robotToCamera());
        latencySubscriber = table.getDoubleTopic("tl").subscribe(0.0);
        hasTargetSubscriber = table.getDoubleTopic("tv").subscribe(0.0);
        txSubscriber = table.getDoubleTopic("tx").subscribe(0.0);
        tySubscriber = table.getDoubleTopic("ty").subscribe(0.0);
        megatag1Subscriber = table.getDoubleArrayTopic("botpose").subscribe(new double[] {});
        megatag2Subscriber =
                table.getDoubleArrayTopic("botpose_orb").subscribe(new double[] {});
    }

    /**
     * Converts a WPILib robot-to-camera transform to the Limelight's {@code [forward, side, up,
     * roll, pitch, yaw]} (meters and degrees).
     *
     * <p>Signs: WPILib robot space is X forward, Y left, Z up; the Limelight's is X forward, Y
     * <em>right</em>, Z up (<a
     * href="https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems">Limelight
     * docs</a>). So the side offset flips (left-positive to right-positive). Pitch flips because
     * the Limelight's positive pitch is "tilted up" while WPILib's is pointing down. Roll and yaw
     * are passed through as before: their Limelight directions are <b>unverified</b>, and the Y
     * reflection alone does not decide them. Check them on the bench by sending a clearly yawed
     * and rolled mount and watching the Limelight's 3D view (Lib issue #33).
     */
    static double[] limelightCameraPose(Transform3d robotToCamera) {
        Rotation3d rotation = robotToCamera.getRotation();
        return new double[] {
            robotToCamera.getX(),
            -robotToCamera.getY(),
            robotToCamera.getZ(),
            UnitConversions.radiansToDegrees(rotation.getX()),
            -UnitConversions.radiansToDegrees(rotation.getY()),
            UnitConversions.radiansToDegrees(rotation.getZ())
        };
    }

    /** The robot heading in the Limelight's field frame, in the layout it reads. */
    static double[] limelightOrientation(Rotation2d heading, double yawRateRadPerSec) {
        return new double[] {
            heading.plus(Rotation2d.PI).getDegrees(),
            UnitConversions.radiansToDegrees(yawRateRadPerSec),
            0.0,
            0.0,
            0.0,
            0.0
        };
    }

    @Override
    public void setRobotOrientation(Rotation2d heading, double yawRateRadPerSec) {
        // [yaw, yawRate, pitch, pitchRate, roll, rollRate] in degrees and degrees per second
        orientationPublisher.accept(limelightOrientation(heading, yawRateRadPerSec));
        // Re-sent every loop so a rebooted Limelight picks the mount up again.
        cameraPosePublisher.accept(cameraPose);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        // Connected if the latency value changed in the last 250 ms (NT times are nanoseconds)
        inputs.connected =
                RobotController.getMonotonicTime() - latencySubscriber.getLastChange()
                        < CONNECTED_TIMEOUT_NANOS;

        // NetworkTables keeps the last angle after the camera dies, so only believe a live camera.
        inputs.hasTarget = inputs.connected && hasTargetSubscriber.get() > 0.5;
        inputs.latestTargetObservation =
                inputs.hasTarget
                        ? new TargetObservation(
                                Rotation2d.fromDegrees(txSubscriber.get()),
                                Rotation2d.fromDegrees(tySubscriber.get()))
                        : new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);

        List<RobotPoseObservation> poses = new ArrayList<>();
        List<Integer> tagIds = new ArrayList<>();
        readSamples(megatag1Subscriber, RobotPoseType.MEGATAG_1, poses, tagIds);
        readSamples(megatag2Subscriber, RobotPoseType.MEGATAG_2, poses, tagIds);

        inputs.frames = new FrameObservation[0];
        inputs.tags = new TagObservation[0];
        inputs.robotPoses = poses.toArray(new RobotPoseObservation[0]);
        inputs.robotPoseTagIds = tagIds.stream().mapToInt(Integer::intValue).toArray();
    }

    private static void readSamples(
            DoubleArraySubscriber subscriber,
            RobotPoseType type,
            List<RobotPoseObservation> poses,
            List<Integer> tagIds) {
        for (TimestampedDoubleArray sample : subscriber.readQueue()) {
            parseSample(sample.value, sample.timestamp, type, poses, tagIds);
        }
    }

    /**
     * Parses one botpose array into a pose observation plus its tag IDs. Package-private so a test
     * can drive it without a NetworkTables subscriber. Arrays shorter than the 11-field header are
     * dropped.
     */
    static void parseSample(
            double[] value,
            long timestampNanos,
            RobotPoseType type,
            List<RobotPoseObservation> poses,
            List<Integer> tagIds) {
        if (value.length < 11) {
            return;
        }
        int firstTagIndex = tagIds.size();
        int tagCount = 0;
        for (int i = 11; i + VALUES_PER_TAG <= value.length; i += VALUES_PER_TAG) {
            tagIds.add((int) value[i]);
            tagCount++;
        }
        poses.add(
                new RobotPoseObservation(
                        // Publish time (ns) minus pipeline latency (ms)
                        timestampNanos * 1.0e-9 - value[6] * 1.0e-3,
                        parsePose(value),
                        tagCount,
                        value[9],
                        type,
                        firstTagIndex));
    }

    /** Parses the 3D pose from a Limelight botpose array, turned into WPILib's field frame. */
    private static Pose3d parsePose(double[] raw) {
        return new Pose3d(
                        raw[0],
                        raw[1],
                        raw[2],
                        new Rotation3d(
                                UnitConversions.degreesToRadians(raw[3]),
                                UnitConversions.degreesToRadians(raw[4]),
                                UnitConversions.degreesToRadians(raw[5])))
                .rotateBy(new Rotation3d(0.0, 0.0, Math.PI));
    }
}
