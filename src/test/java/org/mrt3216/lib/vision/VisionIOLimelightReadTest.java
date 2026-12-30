// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * {@link VisionIOLimelight} on real NetworkTables topics, with the test in the Limelight's place:
 * what the robot sends, and that each topic lands in the right input.
 */
class VisionIOLimelightReadTest {
    private static final double EPS = 1e-9;
    private static final Transform3d MOUNT =
            new Transform3d(
                    new Translation3d(0.30, 0.10, 0.50), new Rotation3d(0.0, Math.toRadians(-20.0), 0.0));

    private static int cameraNumber = 0;

    private final String name = "limelight-read-test-" + cameraNumber++;
    private final NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
    private final VisionIOInputs inputs = new VisionIOInputs();
    private VisionIOLimelight io;
    private DoublePublisher latency;
    private DoublePublisher hasTarget;
    private DoublePublisher tx;
    private DoublePublisher ty;
    private DoubleArrayPublisher megatag1;
    private DoubleArrayPublisher megatag2;
    private double latencyMs = 10.0;

    /** On a paused clock, so that a slow computer does not make the camera look disconnected. */
    @BeforeEach
    void connect() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        SimHooks.stepTiming(1.0);
        io = new VisionIOLimelight(new CameraConfig(name, MOUNT));
        latency = table.getDoubleTopic("tl").publish();
        hasTarget = table.getDoubleTopic("tv").publish();
        tx = table.getDoubleTopic("tx").publish();
        ty = table.getDoubleTopic("ty").publish();
        megatag1 = table.getDoubleArrayTopic("botpose").publish();
        megatag2 = table.getDoubleArrayTopic("botpose_orb").publish();
    }

    @AfterEach
    void close() {
        SimHooks.resumeTiming();
        latency.close();
        hasTarget.close();
        tx.close();
        ty.close();
        megatag1.close();
        megatag2.close();
    }

    /** One loop of a live camera: its latency number changes with every frame. */
    private void update() {
        latencyMs += 0.1;
        latency.set(latencyMs);
        io.updateInputs(inputs);
    }

    /** A botpose array: 11 numbers, then 7 for each tag. */
    private static double[] botpose(double x, double latencyMs, int... tagIds) {
        double[] value = new double[11 + 7 * tagIds.length];
        double[] header = {x, 2.0, 0.1, 1.0, -2.0, 90.0, latencyMs, tagIds.length, 0.0, 3.5, 0.2};
        System.arraycopy(header, 0, value, 0, header.length);
        for (int i = 0; i < tagIds.length; i++) {
            value[11 + 7 * i] = tagIds[i];
        }
        return value;
    }

    @Test
    void headingAndTurnRateGoOutInDegrees() {
        try (var sent = table.getDoubleArrayTopic("robot_orientation_set").subscribe(new double[0])) {
            io.setRobotOrientation(Rotation2d.fromDegrees(30.0), Math.PI / 2);
            // Its X points away from the blue wall, WPILib's toward it: half a turn.
            // yaw, yaw rate, pitch, pitch rate, roll, roll rate
            assertArrayEquals(new double[] {-150.0, 90.0, 0.0, 0.0, 0.0, 0.0}, sent.get(), EPS);
        }
    }

    @Test
    void theCameraMountIsSentWithTheHeading() {
        try (var sent = table.getDoubleArrayTopic("camerapose_robotspace_set").subscribe(new double[0])) {
            io.setRobotOrientation(Rotation2d.ZERO, 0.0);
            // 0.1 m to the left and tilted up 20 degrees; the Limelight counts right as positive.
            assertArrayEquals(new double[] {0.30, -0.10, 0.50, 0.0, 20.0, 0.0}, sent.get(), EPS);
        }
    }

    /** Connected means the latency number changed in the last 250 ms. */
    @Test
    void aCameraIsConnectedForAQuarterSecondAfterItsLastFrame() {
        update();
        assertTrue(inputs.connected);
        SimHooks.stepTiming(0.2);
        io.updateInputs(inputs);
        assertTrue(inputs.connected, "0.2 s without a frame");
        SimHooks.stepTiming(0.1);
        io.updateInputs(inputs);
        assertFalse(inputs.connected, "0.3 s without a frame");
    }

    @Test
    void theTargetAnglesComeFromTxAndTy() {
        hasTarget.set(1.0);
        tx.set(12.0);
        ty.set(-7.0);
        update();
        assertTrue(inputs.connected);
        assertTrue(inputs.hasTarget);
        assertEquals(12.0, inputs.latestTargetObservation.tx().getDegrees(), EPS);
        assertEquals(-7.0, inputs.latestTargetObservation.ty().getDegrees(), EPS);

        hasTarget.set(0.0); // nothing in view, and the angles still say where it was
        update();
        assertTrue(inputs.connected);
        assertFalse(inputs.hasTarget);
        assertEquals(0.0, inputs.latestTargetObservation.tx().getDegrees(), EPS);
        assertEquals(0.0, inputs.latestTargetObservation.ty().getDegrees(), EPS);
    }

    @Test
    void bothPoseTopicsAreReadOnceEachAsTheirOwnKind() {
        update();
        assertEquals(0, inputs.robotPoses.length);

        double before = Timer.getMonotonicTimestamp();
        megatag1.set(botpose(4.0, 40.0, 3, 4));
        megatag2.set(botpose(5.0, 20.0, 5));
        double after = Timer.getMonotonicTimestamp();
        update();

        assertEquals(2, inputs.robotPoses.length);
        RobotPoseObservation first = inputs.robotPoses[0];
        RobotPoseObservation second = inputs.robotPoses[1];
        // MegaTag 1 is only logged and MegaTag 2 is fused, so the two must not trade places.
        assertEquals(RobotPoseType.MEGATAG_1, first.type());
        assertEquals(-4.0, first.robotPose().getX(), EPS);
        assertEquals(-2.0, first.robotPose().getY(), EPS);
        assertEquals(2, first.tagCount());
        assertEquals(0, first.firstTagIndex());
        assertEquals(RobotPoseType.MEGATAG_2, second.type());
        assertEquals(-5.0, second.robotPose().getX(), EPS);
        assertEquals(1, second.tagCount());
        assertEquals(2, second.firstTagIndex());
        assertArrayEquals(new int[] {3, 4, 5}, inputs.robotPoseTagIds);

        // Captured 40 ms and 20 ms before it was published, on the robot's clock, in seconds.
        assertTrue(first.timestamp() >= before - 0.040 - 1e-6, first + " before " + before);
        assertTrue(first.timestamp() <= after - 0.040 + 1e-6, first + " after " + after);
        assertTrue(second.timestamp() >= before - 0.020 - 1e-6, second + " before " + before);
        assertTrue(second.timestamp() <= after - 0.020 + 1e-6, second + " after " + after);

        update();
        assertEquals(0, inputs.robotPoses.length, "a pose must not be fused twice");
        assertEquals(0, inputs.robotPoseTagIds.length);
    }

    private static List<RobotPoseObservation> parse(double[] value, List<Integer> tagIds) {
        List<RobotPoseObservation> poses = new ArrayList<>();
        VisionIOLimelight.parseSample(value, 1_000_000_000L, RobotPoseType.MEGATAG_2, poses, tagIds);
        return poses;
    }

    @Test
    void rollAndPitchKeepTheirPlaceAndSign() {
        Rotation3d rotation =
                parse(botpose(4.0, 0.0, 5), new ArrayList<>()).get(0).robotPose().getRotation();
        assertEquals(1.0, Math.toDegrees(rotation.getX()), 1e-6);
        assertEquals(-2.0, Math.toDegrees(rotation.getY()), 1e-6);
        assertEquals(-90.0, Math.toDegrees(rotation.getZ()), 1e-6, "turned half way");
    }

    /** The average tag distance is the tenth number, but only a whole header can be trusted. */
    @Test
    void anArrayOneNumberShortOfTheHeaderIsDropped() {
        assertEquals(0, parse(new double[10], new ArrayList<>()).size());
        assertEquals(1, parse(new double[11], new ArrayList<>()).size());
    }

    @Test
    void aTagThatIsCutOffIsNotCounted() {
        double[] whole = botpose(4.0, 0.0, 5, 6);
        double[] cut = Arrays.copyOf(whole, whole.length - 1);
        List<Integer> tagIds = new ArrayList<>();
        assertEquals(1, parse(cut, tagIds).get(0).tagCount());
        assertEquals(List.of(5), tagIds);
    }
}
