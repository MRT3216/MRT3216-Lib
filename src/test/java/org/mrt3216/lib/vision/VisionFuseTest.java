// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * {@link Vision}: accepted poses reach the pose estimator oldest first, and a log-only camera is
 * logged but never fused.
 */
class VisionFuseTest {
    private static final Field FIELD =
            new Field(
                    "Test",
                    "2027",
                    "Test",
                    null,
                    16.0,
                    8.0,
                    "FRC",
                    List.of(new FieldTag(1, new Pose3d(8.0, 4.0, 1.0, Rotation3d.ZERO))));

    /** A camera that replays scripted MegaTag 2 robot poses. */
    private static final class FakeIO implements VisionIO {
        RobotPoseObservation[] poses = new RobotPoseObservation[0];
        int[] tagIds = new int[0];

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.robotPoses = poses;
            inputs.robotPoseTagIds = tagIds;
        }
    }

    /** Records every fused measurement timestamp, in fuse order. */
    private static final class Recorder implements VisionConsumer {
        final List<Double> timestamps = new ArrayList<>();

        @Override
        public void addVisionMeasurement(
                Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> visionMeasurementStdDevs) {
            timestamps.add(timestampSeconds);
        }

        @Override
        public Rotation2d getRotation() {
            return Rotation2d.ZERO;
        }
    }

    private static RobotPoseObservation mt2(double timestamp, double x, int firstTagIndex) {
        return new RobotPoseObservation(
                timestamp,
                new Pose3d(x, 4.0, 0.0, Rotation3d.ZERO),
                1,
                2.0,
                RobotPoseType.MEGATAG_2,
                firstTagIndex);
    }

    /** The clock stands still: a busy computer would make the poses too old to use (0.3 s). */
    @BeforeEach
    void stopTheClock() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
    }

    @AfterEach
    void startTheClock() {
        SimHooks.resumeTiming();
    }

    @Test
    void fusedOldestFirstAndLogOnlyCamerasNeverFuse() {
        double now = Timer.getTimestamp();
        // Reported newest first: fusing must still apply the oldest pose first.
        FakeIO trusted = new FakeIO();
        trusted.poses = new RobotPoseObservation[] {mt2(now - 0.05, 4.1, 0), mt2(now - 0.15, 4.0, 1)};
        trusted.tagIds = new int[] {1, 1};
        // Older than both trusted poses, so it would fuse first if it were fused at all.
        FakeIO logOnly = new FakeIO();
        logOnly.poses = new RobotPoseObservation[] {mt2(now - 0.20, 4.2, 0)};
        logOnly.tagIds = new int[] {1};

        Recorder recorder = new Recorder();
        Vision vision =
                new Vision(
                        recorder,
                        FIELD,
                        Set.of(),
                        VisionParams.defaults(),
                        List.of(
                                new CameraConfig("trusted", Transform3d.ZERO),
                                new CameraConfig("logOnly", Transform3d.ZERO).withLogOnly(true)),
                        trusted,
                        logOnly);
        vision.periodic();

        assertEquals(
                List.of(now - 0.15, now - 0.05),
                recorder.timestamps,
                "trusted poses fuse oldest first; the log-only camera never fuses");

        // One bad number in the pose estimator would stay there until the next pose reset, so none may
        // reach it. The good pose in the same loop still does.
        recorder.timestamps.clear();
        now = Timer.getTimestamp();
        trusted.poses =
                new RobotPoseObservation[] {
                    mt2(now - 0.05, Double.NaN, 0), mt2(Double.NaN, 4.0, 1), mt2(now - 0.04, 4.0, 2)
                };
        trusted.tagIds = new int[] {1, 1, 1};
        logOnly.poses = new RobotPoseObservation[0];
        vision.periodic();
        assertEquals(List.of(now - 0.04), recorder.timestamps, "only the finite pose is fused");
    }
}
