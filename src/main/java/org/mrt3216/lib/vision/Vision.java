// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.vision.VisionIO.PoseObservation;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.util.Alert;

/**
 * AprilTag vision: reads every camera, filters the pose estimates with a {@link VisionFilter}, and
 * sends the good ones to a {@link VisionConsumer} (the drive's pose estimator).
 */
public class Vision extends SubsystemBase {
    private final VisionConsumer consumer;
    private final Field field;
    private final VisionFilter filter;
    private final double[] cameraStdDevFactors;
    private final VisionIO[] io;
    private final VisionIOInputsAutoLogged[] inputs;
    private final Alert[] disconnectedAlerts;

    /**
     * @param consumer where accepted poses go, usually the drive
     * @param field AprilTag field layout
     * @param filter acceptance and trust rules
     * @param cameras one config per IO, in the same order (for names and trust factors)
     * @param io one IO per camera
     */
    public Vision(
            VisionConsumer consumer,
            Field field,
            VisionFilter filter,
            CameraConfig[] cameras,
            VisionIO... io) {
        if (cameras.length != io.length) {
            throw new IllegalArgumentException("Vision needs one CameraConfig per VisionIO");
        }
        this.consumer = consumer;
        this.field = field;
        this.filter = filter;
        this.io = io;

        cameraStdDevFactors = new double[cameras.length];
        inputs = new VisionIOInputsAutoLogged[io.length];
        disconnectedAlerts = new Alert[io.length];
        for (int i = 0; i < io.length; i++) {
            cameraStdDevFactors[i] = cameras[i].stdDevFactor();
            inputs[i] = new VisionIOInputsAutoLogged();
            disconnectedAlerts[i] =
                    new Alert(
                            "Vision/" + cameras[i].name() + "/Disconnected",
                            "Vision camera " + cameras[i].name() + " is disconnected.",
                            Alert.Level.MEDIUM);
        }
    }

    /** Horizontal angle to the best target seen by a camera, for simple aiming. */
    public Rotation2d getTargetX(int cameraIndex) {
        return inputs[cameraIndex].latestTargetObservation.tx();
    }

    /** True if the given camera saw the given tag this cycle. */
    public boolean cameraSeesTag(int cameraIndex, int tagId) {
        for (int id : inputs[cameraIndex].tagIds) {
            if (id == tagId) {
                return true;
            }
        }
        return false;
    }

    /** Field pose of a tag, if it is in the layout. */
    public Optional<Pose3d> getTagPose(int tagId) {
        return field.getTagPose(tagId);
    }

    @Override
    public void periodic() {
        for (int i = 0; i < io.length; i++) {
            io[i].updateInputs(inputs[i]);
            Logger.processInputs("Vision/Camera" + i, inputs[i]);
        }

        List<Pose3d> allTagPoses = new ArrayList<>();
        List<Pose3d> allAccepted = new ArrayList<>();
        List<Pose3d> allRejected = new ArrayList<>();

        for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
            disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

            List<Pose3d> tagPoses = new ArrayList<>();
            for (int tagId : inputs[cameraIndex].tagIds) {
                field.getTagPose(tagId).ifPresent(tagPoses::add);
            }

            List<Pose3d> accepted = new ArrayList<>();
            List<Pose3d> rejected = new ArrayList<>();
            for (PoseObservation observation : inputs[cameraIndex].poseObservations) {
                if (!filter.accept(observation, field.getFieldLength(), field.getFieldWidth())) {
                    rejected.add(observation.pose());
                    continue;
                }
                accepted.add(observation.pose());
                double[] stdDevs = filter.stdDevs(observation, cameraStdDevFactors[cameraIndex]);
                consumer.addVisionMeasurement(
                        observation.pose().toPose2d(),
                        observation.timestamp(),
                        VecBuilder.fill(stdDevs[0], stdDevs[1], stdDevs[2]));
            }

            String prefix = "Vision/Camera" + cameraIndex;
            Logger.recordOutput(prefix + "/TagPoses", tagPoses.toArray(new Pose3d[0]));
            Logger.recordOutput(prefix + "/RobotPosesAccepted", accepted.toArray(new Pose3d[0]));
            Logger.recordOutput(prefix + "/RobotPosesRejected", rejected.toArray(new Pose3d[0]));
            allTagPoses.addAll(tagPoses);
            allAccepted.addAll(accepted);
            allRejected.addAll(rejected);
        }

        Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/RobotPosesAccepted", allAccepted.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/RobotPosesRejected", allRejected.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/HasTarget", !allAccepted.isEmpty());
    }
}
