// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

/** Camera IO for a PhotonVision coprocessor. Uses multi-tag results when available. */
public class VisionIOPhotonVision implements VisionIO {
    protected final PhotonCamera camera;
    protected final Transform3d robotToCamera;
    protected final Field field;

    /**
     * @param camera camera name and mounting
     * @param field AprilTag layout, used to solve single-tag poses
     */
    public VisionIOPhotonVision(CameraConfig camera, Field field) {
        this.camera = new PhotonCamera(camera.name());
        this.robotToCamera = camera.robotToCamera();
        this.field = field;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        Set<Short> tagIds = new HashSet<>();
        List<PoseObservation> poseObservations = new ArrayList<>();
        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
            if (result.hasTargets()) {
                PhotonTrackedTarget best = result.getBestTarget();
                inputs.latestTargetObservation =
                        new TargetObservation(
                                Rotation2d.fromDegrees(best.getYaw()), Rotation2d.fromDegrees(best.getPitch()));
            } else {
                inputs.latestTargetObservation = new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
            }

            if (result.multitagResult.isPresent()) {
                // Multi-tag: PhotonVision already solved the camera pose on the coprocessor
                var multitag = result.multitagResult.get();
                Transform3d fieldToRobot = multitag.estimatedPose.best.plus(robotToCamera.inverse());
                Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

                double totalTagDistance = 0.0;
                for (PhotonTrackedTarget target : result.targets) {
                    totalTagDistance += target.bestCameraToTarget.getTranslation().getNorm();
                }
                tagIds.addAll(multitag.fiducialIDsUsed);
                poseObservations.add(
                        new PoseObservation(
                                result.getTimestampSeconds(),
                                robotPose,
                                multitag.estimatedPose.ambiguity,
                                multitag.fiducialIDsUsed.size(),
                                totalTagDistance / result.targets.size(),
                                PoseObservationType.PHOTONVISION));
            } else if (!result.targets.isEmpty()) {
                // Single tag: solve from the tag's known field pose
                PhotonTrackedTarget target = result.targets.get(0);
                Optional<Pose3d> tagPose = field.getTagPose(target.fiducialId);
                if (tagPose.isPresent()) {
                    Transform3d fieldToTarget =
                            new Transform3d(tagPose.get().getTranslation(), tagPose.get().getRotation());
                    Transform3d cameraToTarget = target.bestCameraToTarget;
                    Transform3d fieldToCamera = fieldToTarget.plus(cameraToTarget.inverse());
                    Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
                    Pose3d robotPose =
                            new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

                    tagIds.add((short) target.fiducialId);
                    poseObservations.add(
                            new PoseObservation(
                                    result.getTimestampSeconds(),
                                    robotPose,
                                    target.poseAmbiguity,
                                    1,
                                    cameraToTarget.getTranslation().getNorm(),
                                    PoseObservationType.PHOTONVISION));
                }
            }
        }

        inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
        inputs.tagIds = tagIds.stream().mapToInt(Short::intValue).toArray();
    }
}
