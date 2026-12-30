// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.SimHooks;

class VisionIOPhotonVisionSimTest {
    @Test
    void simulatedCameraPublishesAMultitagPose() throws InterruptedException {
        assertTrue(HAL.initialize());
        var tagFacingCamera = new Rotation3d(0.0, 0.0, Math.PI);
        var field =
                new Field(
                        "PhotonVision smoke test",
                        "2027",
                        "Test",
                        null,
                        16.0,
                        8.0,
                        "FRC",
                        List.of(
                                new FieldTag(1, new Pose3d(4.0, 3.5, 0.0, tagFacingCamera)),
                                new FieldTag(2, new Pose3d(4.0, 4.5, 0.0, tagFacingCamera))));
        var robotPose = new Pose2d(2.0, 4.0, Rotation2d.ZERO);
        var config = new CameraConfig(
                        "mrt-photon-smoke-test",
                        // Above the tags, so their pitch is not zero.
                        new Transform3d(new Translation3d(0.0, 0.0, 0.4), Rotation3d.ZERO));
        var inputs = new VisionIOInputs();

        SimHooks.pauseTiming();
        try {
            // Exercise the actual camera constructor, renderer, solver and NetworkTables reader.
            var camera = new VisionIOPhotonVisionSim(config, field, () -> robotPose);
            try {
                for (int loop = 0; loop < 100; loop++) {
                    SimHooks.stepTiming(0.02);
                    camera.updateInputs(inputs);
                    if (Arrays.stream(inputs.frames).anyMatch(VisionIO.FrameObservation::hasMultitag)) {
                        assertTagMapCheckReadsTheRealSolve(field, inputs);
                        assertInjectorReadsTargetsLikePhotonVision(inputs);
                        return;
                    }
                    // Let the NetworkTables worker deliver results while robot time is paused.
                    Thread.sleep(5);
                }
            } finally {
                camera.camera.close();
            }
        } finally {
            SimHooks.resumeTiming();
        }
        fail("PhotonVision did not publish a multi-tag pose within 2 simulated seconds");
    }

    /** PhotonVision's own solver, not scripted transforms: same map agrees, a moved map does not. */
    private static void assertTagMapCheckReadsTheRealSolve(Field cameraField, VisionIOInputs inputs) {
        var moved =
                new Field(
                        "Moved",
                        "2027",
                        "Test",
                        null,
                        16.0,
                        8.0,
                        "FRC",
                        List.of(
                                new FieldTag(1, new Pose3d(5.0, 3.5, 0.0, new Rotation3d(0.0, 0.0, Math.PI))),
                                new FieldTag(2, new Pose3d(5.0, 4.5, 0.0, new Rotation3d(0.0, 0.0, Math.PI)))));
        int checked = 0;
        for (var tag : inputs.tags) {
            var frame = inputs.frames[tag.frameIndex()];
            var same = TagMapCheck.sample(cameraField, frame, tag);
            if (same.isEmpty()) {
                continue;
            }
            checked++;
            assertFalse(same.get().wrong(), "same map, off by " + same.get().errorMeters());
            assertTrue(TagMapCheck.sample(moved, frame, tag).orElseThrow().wrong());
        }
        assertTrue(checked >= 2, "only " + checked + " tags checked");
    }

    /** The injector works out an older frame's target from its first tag: same tag, same angles. */
    private static void assertInjectorReadsTargetsLikePhotonVision(VisionIOInputs inputs) {
        int newest = inputs.frames.length - 1;
        var best =
                Arrays.stream(inputs.tags).filter(tag -> tag.frameIndex() == newest).findFirst().orElseThrow();
        var expected = inputs.latestTargetObservation;
        var actual = VisionFaultInjector.targetAt(best.bestCameraToTarget().getTranslation());
        assertTrue(inputs.hasTarget);
        assertTrue(Math.abs(expected.tx().getDegrees()) > 5.0, "to one side: " + expected);
        assertTrue(expected.ty().getDegrees() < -5.0, "below the camera: " + expected);
        assertEquals(expected.tx().getDegrees(), actual.tx().getDegrees(), 1.0);
        assertEquals(expected.ty().getDegrees(), actual.ty().getDegrees(), 1.0);
    }
}
