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
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Timer;

/**
 * Camera IO for a PhotonVision coprocessor. Reports every unread frame's multi-tag camera pose
 * (when the coprocessor solved one) and each tag's camera-relative solves. No transforms, no
 * filtering.
 *
 * <p>PhotonLib throws when the coprocessor runs a PhotonVision version whose messages it cannot
 * read. That must not stop the robot program, so an exception here only turns this camera off: it
 * reports not connected, with the reason in {@code error}, until it reads cleanly again.
 */
public class VisionIOPhotonVision implements VisionIO {
    /**
     * How long a camera stays off after its last error, seconds. PhotonLib checks the version only
     * every 5 s and hands out whatever it decoded in between, so this must be longer than that.
     */
    static final double ERROR_HOLD_SECS = 6.0;

    /** With no new frame for this long the last target angle is too old to aim with, seconds. */
    static final double TARGET_TIMEOUT_SECS = 0.25;

    protected final PhotonCamera camera;

    /** Time of the last error, negative infinity before the first. */
    private double lastErrorTime = Double.NEGATIVE_INFINITY;

    private String lastError = "";
    private double lastFrameTime = Double.NEGATIVE_INFINITY;

    /** @param camera the camera; only its name is used here */
    public VisionIOPhotonVision(CameraConfig camera) {
        this.camera = new PhotonCamera(camera.name());
    }

    /** Reads the frames since the last call. Throws what PhotonLib throws; a test can override it. */
    List<PhotonPipelineResult> readFrames() {
        return camera.getAllUnreadResults();
    }

    /** The clock PhotonLib times its version check with, seconds; a test can override it. */
    double now() {
        return Timer.getMonotonicTimestamp();
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        double now = now();
        try {
            // Read even during the hold: only reading makes PhotonLib check the version again.
            List<PhotonPipelineResult> results = readFrames();
            if (now - lastErrorTime >= ERROR_HOLD_SECS) {
                lastError = "";
                readResults(inputs, results, now);
                return;
            }
        } catch (RuntimeException e) {
            lastErrorTime = now;
            keepError(e);
        }
        inputs.connected = false;
        inputs.error = lastError;
        clearTarget(inputs);
        inputs.frames = new FrameObservation[0];
        inputs.tags = new TagObservation[0];
        inputs.robotPoses = new RobotPoseObservation[0];
    }

    /**
     * Keeps the error that says what is wrong, and reports it once. A coprocessor on another version
     * also causes decode errors between PhotonLib's version checks. Their text can change with every
     * message, so the first error stays until the camera is back, and only a version error replaces
     * it.
     */
    private void keepError(RuntimeException e) {
        String error = e.getMessage() == null || e.getMessage().isBlank() ? e.toString() : e.getMessage();
        boolean isVersionError = e instanceof UnsupportedOperationException;
        if (error.equals(lastError) || !(lastError.isEmpty() || isVersionError)) {
            return;
        }
        lastError = error;
        reportError("Camera " + camera.getName() + " is off: " + error, e.getStackTrace());
    }

    /** Sends an error to the Driver Station; a test can override it. */
    void reportError(String text, StackTraceElement[] stackTrace) {
        DriverStationErrors.reportError(text, stackTrace);
    }

    private static void clearTarget(VisionIOInputs inputs) {
        inputs.hasTarget = false;
        inputs.latestTargetObservation = new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
    }

    private void readResults(VisionIOInputs inputs, List<PhotonPipelineResult> results, double now) {
        inputs.connected = camera.isConnected();
        inputs.error = "";

        List<FrameObservation> frames = new ArrayList<>();
        List<TagObservation> tags = new ArrayList<>();
        for (PhotonPipelineResult result : results) {
            if (result.hasTargets()) {
                PhotonTrackedTarget best = result.getBestTarget();
                inputs.hasTarget = true;
                inputs.latestTargetObservation =
                        new TargetObservation(
                                Rotation2d.fromDegrees(best.getYaw()), Rotation2d.fromDegrees(best.getPitch()));
            } else {
                clearTarget(inputs);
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

        if (!results.isEmpty()) {
            lastFrameTime = now;
        }
        if (!inputs.connected || now - lastFrameTime > TARGET_TIMEOUT_SECS) {
            clearTarget(inputs);
        }

        inputs.frames = frames.toArray(new FrameObservation[0]);
        inputs.tags = tags.toArray(new TagObservation[0]);
        inputs.robotPoses = new RobotPoseObservation[0];
    }
}
