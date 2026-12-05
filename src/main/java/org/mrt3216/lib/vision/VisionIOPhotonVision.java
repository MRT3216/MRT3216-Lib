// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Camera IO for a PhotonVision coprocessor. Reports every unread frame's multi-tag camera pose
 * (when the coprocessor solved one) and each tag's camera-relative solves. No transforms, no
 * filtering.
 */
public class VisionIOPhotonVision implements VisionIO {
    protected final PhotonCamera camera;

    /** @param camera the camera; only its name is used here */
    public VisionIOPhotonVision(CameraConfig camera) {
        this.camera = new PhotonCamera(camera.name());
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        List<FrameObservation> frames = new ArrayList<>();
        List<TagObservation> tags = new ArrayList<>();
        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
            if (result.hasTargets()) {
                PhotonTrackedTarget best = result.getBestTarget();
                inputs.latestTargetObservation =
                        new TargetObservation(
                                Rotation2d.fromDegrees(best.getYaw()), Rotation2d.fromDegrees(best.getPitch()));
            } else {
                inputs.latestTargetObservation = new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
            }

            int frameIndex = frames.size();
            List<Short> usedIds = List.of();
            if (result.multitagResult.isPresent()) {
                var multitag = result.multitagResult.get();
                usedIds = multitag.fiducialIDsUsed;
                frames.add(
                        new FrameObservation(
                                result.getTimestampSeconds(),
                                true,
                                multitag.estimatedPose.best,
                                multitag.estimatedPose.bestReprojErr));
            } else {
                frames.add(
                        new FrameObservation(result.getTimestampSeconds(), false, Transform3d.ZERO, 0.0));
            }

            for (PhotonTrackedTarget target : result.targets) {
                if (target.fiducialId < 0) {
                    continue; // object-detection result, not an AprilTag
                }
                tags.add(
                        new TagObservation(
                                frameIndex,
                                target.fiducialId,
                                target.bestCameraToTarget,
                                target.altCameraToTarget,
                                target.poseAmbiguity,
                                usedIds.contains((short) target.fiducialId)));
            }
        }

        inputs.frames = frames.toArray(new FrameObservation[0]);
        inputs.tags = tags.toArray(new TagObservation[0]);
        inputs.robotPoses = new RobotPoseObservation[0];
    }
}
