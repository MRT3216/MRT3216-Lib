// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.util.Alert;

/** What an aiming command sees of a Limelight, and one broken camera next to a good one. */
class VisionTargetTest {
    private static final Field FIELD =
            new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", List.of());

    private static final VisionConsumer NO_DRIVE =
            new VisionConsumer() {
                @Override
                public void addVisionMeasurement(
                        Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

                @Override
                public boolean turnHeading(Rotation2d by) {
                    throw new AssertionError("nobody asked for this");
                }

                @Override
                public int headingSetCount() {
                    return 0;
                }

                @Override
                public Rotation2d getRotation() {
                    return Rotation2d.ZERO;
                }
            };

    private static Vision vision(List<CameraConfig> cameras, VisionIO... io) {
        return new Vision(NO_DRIVE, FIELD, Set.of(), VisionParams.defaults(), cameras, io);
    }

    @Test
    void aDeadLimelightHasNoTarget() throws InterruptedException {
        assertTrue(HAL.initialize());
        var config = new CameraConfig("limelight-target-test", Transform3d.ZERO);
        Vision vision = vision(List.of(config), new VisionIOLimelight(config));
        var table = NetworkTableInstance.getDefault().getTable(config.name());
        try (var latency = table.getDoubleTopic("tl").publish();
                var valid = table.getDoubleTopic("tv").publish();
                var tx = table.getDoubleTopic("tx").publish()) {
            latency.set(11.0);
            valid.set(1.0);
            tx.set(12.0);
            vision.periodic();
            assertTrue(vision.hasTarget(0));
            assertEquals(12.0, vision.getTargetX(0).getDegrees(), 1e-6);

            valid.set(0.0); // alive, but nothing in view
            latency.set(11.5);
            vision.periodic();
            assertFalse(vision.hasTarget(0));

            valid.set(1.0);
            latency.set(12.0);
            vision.periodic();
            assertTrue(vision.hasTarget(0));

            Thread.sleep(400); // the camera dies: nothing new, NetworkTables keeps the last values
            vision.periodic();
            assertFalse(vision.hasTarget(0));
            assertEquals(0.0, vision.getTargetX(0).getDegrees(), 1e-6);
        }
    }

    @Test
    void anUnpluggedCameraIsCalledDisconnected() {
        VisionIO unplugged = new VisionIO() {}; // sends nothing, reports no error
        Vision vision =
                vision(List.of(new CameraConfig("target-test-unplugged", Transform3d.ZERO)), unplugged);
        vision.periodic();
        assertTrue(vision.disconnectedAlert(0).get());
        assertFalse(vision.errorAlert(0).get());
    }

    @Test
    void aBrokenCameraIsNamedAndTheOtherKeepsWorking() {
        String[] error = {"wrong version"};
        VisionIO broken =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        inputs.connected = error[0].isEmpty();
                        inputs.error = error[0];
                    }
                };
        VisionIO good =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        inputs.connected = true;
                        inputs.hasTarget = true;
                        inputs.latestTargetObservation =
                                new TargetObservation(Rotation2d.fromDegrees(4.0), Rotation2d.ZERO);
                    }
                };
        Vision vision =
                vision(
                        List.of(
                                new CameraConfig("target-test-broken", Transform3d.ZERO),
                                new CameraConfig("target-test-good", Transform3d.ZERO)),
                        broken,
                        good);
        vision.periodic();

        assertFalse(vision.hasTarget(0));
        assertTrue(vision.hasTarget(1));
        assertEquals(4.0, vision.getTargetX(1).getDegrees(), 1e-9);
        Alert alert = vision.errorAlert(0);
        assertTrue(alert.get());
        assertEquals(Alert.Level.HIGH, alert.getLevel());
        assertTrue(alert.getText().contains("target-test-broken"), alert.getText());
        assertTrue(alert.getText().contains("wrong version"), alert.getText());
        assertFalse(vision.disconnectedAlert(0).get(), "one fault, one alert");
        assertFalse(vision.errorAlert(1).get());

        error[0] = "";
        vision.periodic();
        assertFalse(alert.get(), "clears when the camera reads again");
    }
}
