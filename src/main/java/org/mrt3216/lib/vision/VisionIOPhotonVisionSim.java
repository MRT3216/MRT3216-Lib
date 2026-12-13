// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;

/**
 * Simulated PhotonVision camera. Renders the AprilTags the robot would see from its simulated pose
 * and feeds them through the real {@link VisionIOPhotonVision} code path.
 *
 * <p>The simulated world is one static instance shared by every camera and every {@code Vision}
 * in the JVM: the first instance created fixes the field layout, and later instances add their
 * cameras to that same world. Create only one {@code Vision} per JVM, in sim and in tests.
 */
public class VisionIOPhotonVisionSim extends VisionIOPhotonVision {
    private static VisionSystemSim visionSim;
    private static double lastSimUpdateTimestamp = -1.0;

    private final Supplier<Pose2d> poseSupplier;
    private final VisionFaultInjector faults = new VisionFaultInjector();

    /**
     * @param camera camera name and mounting (the mount places the simulated camera)
     * @param field AprilTag layout
     * @param poseSupplier the simulated robot's true pose: {@code drive::getSimTruePose}, not
     *     {@code drive::getPose}, or the cameras only ever confirm the estimate
     */
    public VisionIOPhotonVisionSim(CameraConfig camera, Field field, Supplier<Pose2d> poseSupplier) {
        super(camera);
        this.poseSupplier = poseSupplier;

        if (visionSim == null) {
            visionSim = new VisionSystemSim("main");
            visionSim.addAprilTags(field);
        }

        // Low resolution keeps the sim loop under 20 ms; enough for pose estimation.
        SimCameraProperties properties =
                new SimCameraProperties().setCalibration(320, 240, Rotation2d.fromDegrees(80));
        PhotonCameraSim cameraSim = new PhotonCameraSim(this.camera, properties, field);
        cameraSim.enableDrawWireframe(false);
        visionSim.addCamera(cameraSim, camera.robotToCamera());
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        // All cameras share one VisionSystemSim; step it once per loop.
        double now = Timer.getTimestamp();
        if (now != lastSimUpdateTimestamp) {
            visionSim.update(poseSupplier.get());
            lastSimUpdateTimestamp = now;
        }
        super.updateInputs(inputs);
        faults.apply(inputs);
    }

    /**
     * This camera's fault injection: dropped frames, extra latency, noise or a disconnect. Off
     * until set, and only on the simulated camera.
     */
    public VisionFaultInjector faults() {
        return faults;
    }
}
