// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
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

/**
 * Two simulated cameras on one robot: they share the simulated world, follow the robot, see from
 * their own mounts, and a fault set on one stays on that one.
 */
class VisionIOPhotonVisionSimFaultsTest {
    private static final Field FIELD =
            new Field(
                    "Two simulated cameras",
                    "2027",
                    "Test",
                    null,
                    16.0,
                    8.0,
                    "FRC",
                    List.of(
                            new FieldTag(1, new Pose3d(4.0, 3.5, 0.0, new Rotation3d(0.0, 0.0, Math.PI))),
                            new FieldTag(2, new Pose3d(4.0, 4.5, 0.0, new Rotation3d(0.0, 0.0, Math.PI)))));

    private static final Transform3d LEFT =
            new Transform3d(new Translation3d(0.0, 0.3, 0.4), Rotation3d.ZERO);
    private static final Transform3d RIGHT =
            new Transform3d(new Translation3d(0.0, -0.3, 0.4), Rotation3d.ZERO);

    private static int testNumber = 0;

    private Object worldBefore;
    private Object updateBefore;
    private Pose2d robot = new Pose2d(2.0, 4.0, Rotation2d.ZERO);
    private int poseReads = 0;
    private VisionIOPhotonVisionSim left;
    private VisionIOPhotonVisionSim right;
    private final VisionIOInputs leftInputs = new VisionIOInputs();
    private final VisionIOInputs rightInputs = new VisionIOInputs();

    /**
     * The simulated world lives as long as the program, with the tags of the first test that uses it
     * and the cameras of all of them. So each test here gets a new one, and its own camera names.
     */
    @BeforeEach
    void createCamerasInANewWorld() throws ReflectiveOperationException {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        worldBefore = shared("visionSim").get(null);
        updateBefore = shared("lastSimUpdateTimestamp").get(null);
        shared("visionSim").set(null, null);
        shared("lastSimUpdateTimestamp").set(null, -1.0);
        String name = "sim-faults-" + testNumber++;
        left = new VisionIOPhotonVisionSim(new CameraConfig(name + "-left", LEFT), FIELD, this::pose);
        right = new VisionIOPhotonVisionSim(new CameraConfig(name + "-right", RIGHT), FIELD, this::pose);
    }

    @AfterEach
    void close() throws ReflectiveOperationException {
        left.camera.close();
        right.camera.close();
        shared("visionSim").set(null, worldBefore);
        shared("lastSimUpdateTimestamp").set(null, updateBefore);
        SimHooks.resumeTiming();
    }

    private static java.lang.reflect.Field shared(String name) throws ReflectiveOperationException {
        var field = VisionIOPhotonVisionSim.class.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    private Pose2d pose() {
        poseReads++;
        return robot;
    }

    private void loop() {
        SimHooks.stepTiming(0.02);
        left.updateInputs(leftInputs);
        right.updateInputs(rightInputs);
    }

    /** Where the newest multi-tag frame puts the robot, given the camera's mount. */
    private static Optional<Pose3d> solvedRobot(VisionIOInputs inputs, Transform3d mount) {
        return Arrays.stream(inputs.frames)
                .filter(FrameObservation::hasMultitag)
                .reduce((older, newer) -> newer)
                .map(frame -> Pose3d.ZERO.transformBy(frame.fieldToCamera()).transformBy(mount.inverse()));
    }

    /** Loops until both cameras place the robot at x; NetworkTables may take a few. */
    private void waitUntilBothSeeTheRobotAt(double x) throws InterruptedException {
        for (int i = 0; i < 400; i++) {
            loop();
            var fromLeft = solvedRobot(leftInputs, LEFT);
            var fromRight = solvedRobot(rightInputs, RIGHT);
            if (fromLeft.isPresent()
                    && fromRight.isPresent()
                    && Math.abs(fromLeft.get().getX() - x) < 0.05
                    && Math.abs(fromRight.get().getX() - x) < 0.05) {
                assertEquals(4.0, fromLeft.get().getY(), 0.05, "left mount");
                assertEquals(4.0, fromRight.get().getY(), 0.05, "right mount");
                return;
            }
            Thread.sleep(5);
        }
        throw new AssertionError(
                "robot at "
                        + x
                        + " seen at "
                        + solvedRobot(leftInputs, LEFT)
                        + " and "
                        + solvedRobot(rightInputs, RIGHT));
    }

    @Test
    void bothCamerasFollowTheRobotFromTheirOwnMounts() throws InterruptedException {
        waitUntilBothSeeTheRobotAt(2.0);
        robot = new Pose2d(1.5, 4.0, Rotation2d.ZERO);
        waitUntilBothSeeTheRobotAt(1.5);
    }

    /** Rendering is the slow part, so the world must not step once per camera. */
    @Test
    void theWorldStepsOncePerLoop() {
        loop();
        poseReads = 0;
        for (int i = 0; i < 5; i++) {
            loop();
        }
        assertEquals(5, poseReads);
    }

    @Test
    void aFaultOnOneCameraLeavesTheOtherAlone() throws InterruptedException {
        waitUntilBothSeeTheRobotAt(2.0);
        left.faults().setDisconnected(true);
        int rightFrames = 0;
        for (int i = 0; i < 400 && rightFrames == 0; i++) {
            loop();
            assertFalse(leftInputs.connected);
            assertEquals(0, leftInputs.frames.length);
            assertFalse(leftInputs.hasTarget);
            rightFrames += rightInputs.frames.length;
            Thread.sleep(5);
        }
        assertTrue(rightFrames > 0, "the right camera went quiet too");
        assertTrue(rightInputs.connected);

        left.faults().clear();
        waitUntilBothSeeTheRobotAt(2.0);
        assertTrue(leftInputs.connected);
    }
}
