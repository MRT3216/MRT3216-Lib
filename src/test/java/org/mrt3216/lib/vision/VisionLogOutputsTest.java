// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * What {@link Vision} says only in the log: the result of {@link Vision#transformCheckCommand}, from
 * scripted views of a tag, and what it did with each camera's poses and why.
 */
class VisionLogOutputsTest {
    private static final Pose2d ROBOT = new Pose2d(6.0, 3.8, Rotation2d.fromDegrees(5.0));
    private static final Pose3d TAG_1 = new Pose3d(8.0, 4.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI));
    private static final Pose3d TAG_2 = new Pose3d(8.0, 3.0, 0.9, new Rotation3d(0.0, 0.0, Math.PI));
    private static final org.wpilib.fields.Field FIELD =
            new org.wpilib.fields.Field(
                    "Test",
                    "2027",
                    "Test",
                    null,
                    16.0,
                    8.0,
                    "FRC",
                    List.of(new FieldTag(1, TAG_1), new FieldTag(2, TAG_2)));
    private static final Transform3d CAD =
            new Transform3d(
                    new Translation3d(0.25, -0.10, 0.30), new Rotation3d(0.0, Math.toRadians(-15.0), 0.0));
    /** 3 cm forward of CAD and turned 2 degrees, as the camera itself sees it. */
    private static final Transform3d OFF_BY =
            new Transform3d(new Translation3d(0.03, 0.0, 0.0), new Rotation3d(0.0, 0.0, Math.toRadians(2.0)));

    private static final VisionConsumer NO_DRIVE =
            new VisionConsumer() {
                @Override
                public void addVisionMeasurement(
                        Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

                @Override
                public Rotation2d getRotation() {
                    return Rotation2d.ZERO;
                }
            };

    /** Sees both tags from where it is really mounted. */
    private static final class CameraIO implements VisionIO {
        Transform3d mount = CAD;
        boolean seesTags = true;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(Timer.getTimestamp() - 0.03, false, Transform3d.ZERO, 0.0)
                    };
            inputs.tags =
                    seesTags
                            ? new TagObservation[] {see(1, TAG_1), see(2, TAG_2)}
                            : new TagObservation[0];
        }

        private TagObservation see(int id, Pose3d tag) {
            Pose3d camera = new Pose3d(ROBOT).transformBy(mount);
            Transform3d seen = new Transform3d(camera, tag);
            // The mirror solve is somewhere else.
            Transform3d mirror =
                    new Transform3d(seen.getTranslation().times(1.2), new Rotation3d(0.0, 0.0, 1.0));
            return new TagObservation(0, id, seen, mirror, 0.1, false);
        }
    }

    private static int visionNumber = 0;

    private final CameraIO straight = new CameraIO();
    private final CameraIO bent = new CameraIO();
    private final String bentName = "mount-check-" + visionNumber++ + "-bent";
    private LogTable entry;
    private LogTable outputs;
    private Object runningBefore;
    private Object entryBefore;
    private Object outputsBefore;
    private Vision vision;

    /** AdvantageKit can be started once per program, and another test does, so open its table here. */
    @BeforeEach
    void collectOutputs() throws ReflectiveOperationException {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        SimHooks.stepTiming(1.0);
        runningBefore = logger("running").get(null);
        entryBefore = logger("entry").get(null);
        outputsBefore = logger("outputTable").get(null);
        outputs = new LogTable(0);
        entry = new LogTable(0);
        logger("entry").set(null, entry);
        logger("outputTable").set(null, outputs);
        logger("running").set(null, true);

        bent.mount = CAD.plus(OFF_BY);
        vision =
                new Vision(
                        NO_DRIVE,
                        FIELD,
                        Set.of(),
                        VisionParams.defaults(),
                        List.of(
                                new CameraConfig(bentName.replace("bent", "straight"), Transform3d.ZERO),
                                new CameraConfig(bentName, CAD)),
                        straight,
                        bent);
    }

    @AfterEach
    void cleanUp() throws ReflectiveOperationException {
        logger("running").set(null, runningBefore);
        logger("entry").set(null, entryBefore);
        logger("outputTable").set(null, outputsBefore);
        SimHooks.resumeTiming();
        CommandScheduler.getInstance().unregisterSubsystem(vision);
    }

    private static Field logger(String name) throws ReflectiveOperationException {
        Field field = Logger.class.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    /** One other camera in place of the two scripted ones. */
    private void useInstead(String name, VisionIO io) {
        useInstead(NO_DRIVE, new CameraConfig(bentName.replace("bent", name), CAD), io);
    }

    private void useInstead(VisionConsumer drive, CameraConfig config, VisionIO io) {
        useInstead(drive, config, VisionParams.defaults(), io);
    }

    private void useInstead(
            VisionConsumer drive, CameraConfig config, VisionParams params, VisionIO io) {
        CommandScheduler.getInstance().unregisterSubsystem(vision);
        vision = new Vision(drive, FIELD, Set.of(), params, List.of(config), io);
    }

    /** Runs the command to its end as the scheduler does, and returns how long it took. */
    private double run(Command command) {
        double start = Timer.getTimestamp();
        vision.periodic();
        command.initialize();
        for (int i = 0; i < 500; i++) {
            command.execute();
            if (command.isFinished()) {
                command.end(false);
                return Timer.getTimestamp() - start;
            }
            SimHooks.stepTiming(0.02);
            vision.periodic();
        }
        throw new AssertionError("still running after 10 s");
    }

    private Map<String, LogTable.LogValue> logged() {
        return outputs.getAll(false);
    }

    private String key(String name) {
        return "/Vision/TransformCheck/" + bentName + "/" + name;
    }

    private double number(String name) {
        return logged().get(key(name)).getDouble();
    }

    private Pose3d pose(String name) {
        return outputs.get(key(name).substring(1), Pose3d.struct, Pose3d.ZERO);
    }

    private static void assertSame(Transform3d expected, Pose3d actual, String what) {
        assertEquals(0.0, expected.getTranslation().getDistance(actual.getTranslation()), 1e-6, what);
        assertEquals(
                0.0,
                CameraTransformCheck.rotationError(
                        expected, new Transform3d(actual.getTranslation(), actual.getRotation())),
                1e-6,
                what);
    }

    @Test
    void aMountThatDiffersFromCadIsLoggedInCentimetersAndDegrees() {
        Command command = vision.transformCheckCommand(1, 1, () -> ROBOT);
        assertTrue(command.runsWhenDisabled(), "the robot stands still, disabled, for this");
        double seconds = run(command);
        assertEquals(2.0, seconds, 0.1, "averages for 2 s");
        assertEquals(100.0, logged().get(key("Samples")).getInteger(), 5.0);
        assertSame(CAD.plus(OFF_BY), pose("Solved"), "solved mount");
        assertSame(CAD, pose("Cad"), "CAD mount");
        assertEquals(3.0, number("TranslationErrorCm"), 1e-6);
        assertEquals(2.0, number("RotationErrorDeg"), 1e-6);
        // Which way it is off, seen from the CAD mount: that says what to fix.
        assertSame(OFF_BY, pose("SolvedMinusCad"), "solved minus CAD");
    }

    @Test
    void aSecondRunForgetsTheFirst() {
        Command command = vision.transformCheckCommand(1, 1, () -> ROBOT);
        run(command);
        bent.mount = CAD; // the mount was fixed
        run(command);
        assertEquals(0.0, number("TranslationErrorCm"), 1e-6);
        assertEquals(0.0, number("RotationErrorDeg"), 1e-6);
    }

    @Test
    void withoutTheTagThereIsNoResult() {
        bent.seesTags = false;
        run(vision.transformCheckCommand(1, 1, () -> ROBOT));
        assertEquals(0, logged().get(key("Samples")).getInteger());
        assertFalse(logged().containsKey(key("Solved")));
    }

    /** A tag the camera sees but the robot's map does not have. */
    @Test
    void aTagThatIsNotOnTheMapGivesNoResultEither() {
        VisionIO stranger =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        inputs.connected = true;
                        inputs.tags =
                                new TagObservation[] {
                                    new TagObservation(0, 9, CAD, CAD, 0.1, false)
                                };
                    }
                };
        useInstead("stranger", stranger);
        run(vision.transformCheckCommand(0, 9, () -> ROBOT));
        String prefix = "/Vision/TransformCheck/" + bentName.replace("bent", "stranger");
        assertTrue(logged().get(prefix + "/Samples").getInteger() > 0);
        assertFalse(logged().containsKey(prefix + "/Solved"));
    }

    /** Every refused pose is logged next to its reason, in the same order. */
    @Test
    void refusedPosesAreLoggedWithTheirReasons() {
        // The scripted cameras stand 2 m from the tags; the wrong mount puts the robot under the floor.
        bent.mount = CAD.plus(new Transform3d(new Translation3d(0.0, 0.0, 1.0), Rotation3d.ZERO));
        vision.periodic();
        String prefix = "/Vision/Camera1/";
        assertEquals(0, logged().get(prefix + "StdDevXY").getDoubleArray().length);
        String[] reasons = logged().get(prefix + "RejectReasons").getStringArray();
        assertEquals(List.of("Z_ERROR"), List.of(reasons));
        Pose3d[] refused =
                outputs.get(prefix.substring(1) + "Rejected", Pose3d.struct, new Pose3d[0]);
        assertEquals(1, refused.length);
        // The other camera's pose is refused for the same reason: its mount is set as zero.
        assertEquals(2, logged().get("/Vision/Summary/RejectCounts/Z_ERROR").getInteger());
        assertEquals(0.03, logged().get(prefix + "LatencySec").getDouble(), 1e-6);
    }

    /** A Limelight sends poses and no frames. */
    @Test
    void latencyIsLoggedForACameraThatSendsRobotPoses() {
        VisionIO limelight =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        inputs.connected = true;
                        inputs.robotPoses =
                                new RobotPoseObservation[] {
                                    new RobotPoseObservation(
                                            Timer.getTimestamp() - 0.04,
                                            new Pose3d(ROBOT),
                                            1,
                                            2.0,
                                            RobotPoseType.MEGATAG_2,
                                            0)
                                };
                        inputs.robotPoseTagIds = new int[] {1};
                    }
                };
        useInstead("limelight", limelight);
        vision.periodic();
        assertEquals(0.04, logged().get("/Vision/Camera0/LatencySec").getDouble(), 1e-6);
        assertEquals(List.of(TAG_1), poses("Vision/Camera0/TagPoses"), "the tag it used");
    }

    private List<Pose3d> poses(String key) {
        return List.of(outputs.get(key, Pose3d.struct, new Pose3d[0]));
    }

    /** One camera is refused (its mount is set as zero, so the robot floats), the other is used. */
    @Test
    void eachCamerasPosesAreLoggedAsUsedOrRefused() {
        vision.setPrecisionMode(true);
        vision.periodic();
        List<Pose3d> used = poses("Vision/Camera1/Accepted");
        assertEquals(1, used.size());
        // The mount is 3 cm and 2 degrees off, 2 m from the tag.
        assertEquals(6.0, used.get(0).getX(), 0.15);
        assertEquals(3.8, used.get(0).getY(), 0.15);
        assertEquals(List.of(), poses("Vision/Camera1/Rejected"));
        double[] trust = logged().get("/Vision/Camera1/StdDevXY").getDoubleArray();
        assertEquals(1, trust.length);
        assertEquals(0.122, trust[0], 0.01, "0.04 times the square of 1.75 m");

        assertEquals(List.of(), poses("Vision/Camera0/Accepted"));
        List<Pose3d> refused = poses("Vision/Camera0/Rejected");
        assertEquals(1, refused.size());
        assertEquals(0.30, refused.get(0).getZ(), 1e-6);

        assertEquals(used, poses("Vision/Summary/Accepted"));
        assertEquals(refused, poses("Vision/Summary/Rejected"));
        assertEquals(1, logged().get("/Vision/Summary/FusedCount").getInteger());
        assertTrue(logged().get("/Vision/Summary/PrecisionMode").getBoolean());
        assertFalse(logged().get("/Vision/Camera1/LogOnly").getBoolean());
        assertSame(Transform3d.ZERO, poses("Vision/Camera0/RobotToCamera").get(0), "first mount");
        assertSame(CAD, poses("Vision/Camera1/RobotToCamera").get(0), "second mount");
    }

    @Test
    void aLogOnlyCamerasPosesAreLoggedAsAcceptedButNotFused() {
        useInstead(NO_DRIVE, new CameraConfig(bentName + "-log-only", CAD).withLogOnly(true), straight);
        vision.periodic();
        assertEquals(1, poses("Vision/Camera0/Accepted").size());
        assertTrue(logged().get("/Vision/Camera0/LogOnly").getBoolean());
        assertEquals(1, poses("Vision/Summary/Accepted").size());
        assertEquals(0, logged().get("/Vision/Summary/FusedCount").getInteger());
    }

    /** A replay has nothing but these, so each camera needs its own. */
    @Test
    void theRawInputsOfEveryCameraAreLogged() {
        bent.seesTags = false;
        vision.periodic();
        assertTrue(entry.get("Vision/Camera0/Connected", false));
        assertTrue(entry.get("Vision/Camera1/Connected", false));
        assertEquals(2, tagsLogged(0));
        assertEquals(0, tagsLogged(1));
    }

    private int tagsLogged(int camera) {
        return entry.get("Vision/Camera" + camera + "/Tags", new TagObservation[0]).length;
    }

    /** Latency is about this loop's frames; the age goes on when there are none. */
    @Test
    void theAgeOfTheLastFrameGrowsWhileNoneComes() {
        VisionIO once =
                new VisionIO() {
                    private boolean sent = false;

                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        straight.updateInputs(inputs);
                        if (sent) {
                            inputs.frames = new FrameObservation[0];
                            inputs.tags = new TagObservation[0];
                        }
                        sent = true;
                    }
                };
        useInstead("once", once);
        vision.periodic();
        assertEquals(0.03, logged().get("/Vision/Camera0/FrameAgeSec").getDouble(), 1e-6);
        SimHooks.stepTiming(0.5);
        vision.periodic();
        assertEquals(0.53, logged().get("/Vision/Camera0/FrameAgeSec").getDouble(), 1e-6);
        assertTrue(Double.isNaN(logged().get("/Vision/Camera0/LatencySec").getDouble()));
    }

    /** The error of every multi-tag solve is logged, and only of those: a limit is chosen from it. */
    @Test
    void multiTagErrorsAndTheHeadingErrorAreLogged() {
        VisionConsumer drive =
                new VisionConsumer() {
                    @Override
                    public void addVisionMeasurement(
                            Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

                    @Override
                    public Rotation2d getRotation() {
                        return Rotation2d.ZERO;
                    }

                    @Override
                    public Optional<Rotation2d> headingAt(double timestampSeconds) {
                        return Optional.of(Rotation2d.ZERO);
                    }
                };
        // One solve on the floor, one a meter above it, and a single tag, which has no such error.
        VisionIO mixed =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        straight.updateInputs(inputs);
                        double captured = inputs.frames[0].timestamp();
                        inputs.frames =
                                new FrameObservation[] {
                                    solve(captured - 0.02, 0.0, 0.4),
                                    solve(captured - 0.01, 1.0, 0.6),
                                    inputs.frames[0]
                                };
                        TagObservation one = inputs.tags[0];
                        TagObservation two = inputs.tags[1];
                        inputs.tags =
                                new TagObservation[] {
                                    in(0, one, true),
                                    in(0, two, true),
                                    in(1, one, true),
                                    in(1, two, true),
                                    in(2, one, false)
                                };
                    }

                    private FrameObservation solve(double timestamp, double z, double error) {
                        Pose3d robot =
                                new Pose3d(6.0, 3.8, z, new Rotation3d(0.0, 0.0, Math.toRadians(4.0)));
                        return new FrameObservation(
                                timestamp, true, new Transform3d(Pose3d.ZERO, robot.transformBy(CAD)), error);
                    }

                    private TagObservation in(int frame, TagObservation tag, boolean used) {
                        return new TagObservation(
                                frame, tag.id(), tag.bestCameraToTarget(), tag.bestCameraToTarget(), 0.1, used);
                    }
                };
        useInstead(drive, new CameraConfig(bentName + "-mixed", CAD), mixed);
        vision.periodic();
        String prefix = "/Vision/Camera0/MultiTagReprojectionError";
        assertArrayEquals(new double[] {0.4}, logged().get(prefix + "Accepted").getDoubleArray(), 1e-9);
        assertArrayEquals(new double[] {0.6}, logged().get(prefix + "Rejected").getDoubleArray(), 1e-9);
        assertEquals(2, poses("Vision/Camera0/Accepted").size(), "one solve and the single tag");
        assertEquals(1, logged().get("/Vision/HeadingCheck/Samples").getInteger());
        for (int i = 0; i < 9; i++) { // one solve gives no verdict yet
            SimHooks.stepTiming(0.05);
            vision.periodic();
        }
        assertEquals(10, logged().get("/Vision/HeadingCheck/Samples").getInteger());
        assertEquals(4.0, logged().get("/Vision/HeadingCheck/MedianErrorDeg").getDouble(), 1e-6);
        assertFalse(logged().get("/Vision/HeadingCheck/Mismatched").getBoolean(), "the limit is 5");

        // With a broken trust number the same solves are refused, and say nothing about the heading.
        VisionParams good = VisionParams.defaults();
        VisionParams broken =
                new VisionParams(
                        Double.NaN,
                        good.kSingleTag(),
                        good.kPrecise(),
                        good.kMegatag2(),
                        good.maxHeadingErrorRad(),
                        good.fieldMarginMeters(),
                        good.maxZMeters(),
                        good.maxRollPitchRad(),
                        good.maxAgeSecs(),
                        good.maxYawRateRadPerSec(),
                        good.maxAmbiguityWithoutHeading(),
                        good.minStdDevMeters());
        useInstead(drive, new CameraConfig(bentName + "-broken", CAD), broken, mixed);
        for (int i = 0; i < 10; i++) {
            SimHooks.stepTiming(0.05);
            vision.periodic();
        }
        assertTrue(
                List.of(logged().get("/Vision/Camera0/RejectReasons").getStringArray())
                        .contains("BAD_STD_DEV"));
        assertEquals(0, logged().get("/Vision/HeadingCheck/Samples").getInteger());
    }

    /** The coprocessor solves its own place with a map that has every tag 1 m further on. */
    @Test
    void aWrongTagMapIsLoggedInMetersAndRaisesAHighAlert() {
        double[] mapOffset = {1.0};
        VisionIO remapped =
                new VisionIO() {
                    @Override
                    public void updateInputs(VisionIOInputs inputs) {
                        straight.updateInputs(inputs);
                        Pose3d camera = new Pose3d(ROBOT).transformBy(CAD);
                        Pose3d solved =
                                new Pose3d(
                                        camera.getX() + mapOffset[0],
                                        camera.getY(),
                                        camera.getZ(),
                                        camera.getRotation());
                        inputs.frames =
                                new FrameObservation[] {
                                    new FrameObservation(
                                            inputs.frames[0].timestamp(),
                                            true,
                                            new Transform3d(Pose3d.ZERO, solved),
                                            0.3)
                                };
                        for (int i = 0; i < inputs.tags.length; i++) {
                            TagObservation tag = inputs.tags[i];
                            inputs.tags[i] =
                                    new TagObservation(
                                            0,
                                            tag.id(),
                                            tag.bestCameraToTarget(),
                                            tag.altCameraToTarget(),
                                            0.1,
                                            true);
                        }
                    }
                };
        String name = bentName + "-remapped";
        useInstead(NO_DRIVE, new CameraConfig(name, CAD), remapped);
        String prefix = "/Vision/Camera0/TagMapCheck/";
        loops(20);
        assertTrue(logged().get(prefix + "Mismatched").getBoolean());
        assertEquals(1.0, logged().get(prefix + "MedianErrorMeters").getDouble(), 1e-6);
        assertEquals(40, logged().get(prefix + "Samples").getInteger(), "two tags in each frame");
        assertEquals(List.of(Alert.Level.HIGH), tagMapAlerts(name));

        mapOffset[0] = 0.0; // the right map is uploaded
        loops(40);
        assertFalse(logged().get(prefix + "Mismatched").getBoolean());
        assertEquals(List.of(), tagMapAlerts(name));
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(0.02);
            vision.periodic();
        }
    }

    private static List<Alert.Level> tagMapAlerts(String camera) {
        return Arrays.stream(AlertSim.getActive())
                .filter(alert -> alert.id.equals("Vision/" + camera + "/TagMap"))
                .map(alert -> alert.level)
                .toList();
    }

    /** Refused without a multi-tag error: a single tag has none, so nothing may stand in for it. */
    @Test
    void aRefusedSingleTagLogsNoMultiTagError() {
        vision.periodic();
        assertEquals(1, poses("Vision/Camera0/Rejected").size());
        assertEquals(
                0,
                logged().get("/Vision/Camera0/MultiTagReprojectionErrorRejected").getDoubleArray().length);
    }
}
