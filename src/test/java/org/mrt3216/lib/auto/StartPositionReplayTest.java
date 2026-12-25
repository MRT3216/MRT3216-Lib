// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.commands.PathPlannerAuto;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionParams;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/** A replay of a robot's log finds the same pose, heading source and start light in every loop. */
class StartPositionReplayTest {
    private static final int LOOPS = 6000;
    private static final String[] COMPARED = {
        "Drive/HeadingSource",
        "Dashboard/Heading/Source",
        "Dashboard/Start/Color",
        "Dashboard/Start/Message",
        "Vision/DisabledHeading/State",
        "Test/Pose"
    };

    /** What people do: read from the log in a replay, like a chooser and a button are. */
    private static final class Hands implements LoggableInputs {
        boolean menu = false;
        int autoDeg = 0;

        @Override
        public void toLog(LogTable table) {
            table.put("Menu", menu);
            table.put("AutoDeg", autoDeg);
        }

        @Override
        public void fromLog(LogTable table) {
            menu = table.get("Menu", menu);
            autoDeg = table.get("AutoDeg", autoDeg);
        }
    }

    /** Sees both tags from where the robot is, unless it is covered. */
    private static final class Camera implements VisionIO {
        boolean covered = false;
        double facingDeg = 0.0;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            if (covered) {
                return;
            }
            Pose3d camera =
                    new Pose3d(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(facingDeg)))
                            .transformBy(MOUNT);
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                Timer.getTimestamp() - 0.001,
                                true,
                                new Transform3d(camera.getTranslation(), camera.getRotation()),
                                0.3)
                    };
            inputs.tags =
                    StartPositionTest.FIELD.getTags().stream()
                            .map(
                                    tag -> {
                                        var to = new Transform3d(camera, tag.getPose());
                                        return new TagObservation(0, tag.getID(), to, to, 0.1, true);
                                    })
                            .toArray(TagObservation[]::new);
        }
    }

    private static final Transform3d MOUNT =
            new Transform3d(new Translation3d(0.3, 0.1, 0.4), Rotation3d.ZERO);

    private static final class Robot extends LoggedRobot {
        final Hands hands = new Hands();
        final SwerveDrive drive;
        final Vision vision;
        final StartPosition start;
        PathPlannerAuto auto;
        int autoDeg = -1;

        Robot(GyroIO gyro, ModuleIO[] modules, VisionIO camera) {
            Logger.start();
            AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
            drive =
                    new SwerveDrive(
                            StartPositionTest.config(), gyro, modules[0], modules[1], modules[2], modules[3]);
            vision =
                    new Vision(
                            drive,
                            StartPositionTest.FIELD,
                            Set.of(),
                            VisionParams.defaults(),
                            List.of(new CameraConfig("replayed", MOUNT)),
                            camera);
            vision.correctHeadingWhileDisabled();
            vision.correctHeadingAfterRestart();
            start = new StartPosition(drive, vision, () -> auto);
            // As LoggedRobot does: the first table of a log is that of the constructor.
            Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        }

        @Override
        public void robotPeriodic() {
            Logger.processInputs("Test/Hands", hands);
            if (hands.autoDeg != autoDeg) {
                autoDeg = hands.autoDeg;
                auto =
                        autoDeg == 0
                                ? null
                                : new PathPlannerAuto(
                                        Commands.idle(),
                                        new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(autoDeg)));
            }
            drive.periodic();
            vision.periodic();
            if (hands.menu) {
                drive.setPose(
                        new Pose2d(drive.getPose().getTranslation(), AllianceFlipUtil.awayFromDrivers()));
            }
            start.periodic();
            Pose2d pose = drive.getPose();
            Logger.recordOutput(
                    "Test/Pose",
                    Math.round(pose.getX() * 1e4)
                            + " "
                            + Math.round(pose.getY() * 1e4)
                            + " "
                            + Math.round(pose.getRotation().getDegrees() * 1e2));
        }

        void loop() {
            Logger.AdvancedHooks.invokePeriodicBeforeUser();
            loopFunc();
            Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        }
    }

    @Test
    void aReplayDecidesTheSame(@TempDir Path folder) throws Exception {
        String log = folder.resolve("start.wpilog").toString();
        String played = run(Play.class, log);
        assertTrue(played.contains("played"), played);
        String replayed = run(Replay.class, log);
        assertTrue(replayed.contains("replayed the same"), replayed);
    }

    /** In a process of its own: AdvantageKit's logger starts once per program. */
    private static String run(Class<?> main, String log) throws Exception {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        command.addAll(List.of("-cp", System.getProperty("java.class.path"), main.getName(), log));
        Path output = Files.createTempFile("start-position", ".txt");
        try {
            Process process =
                    new ProcessBuilder(command).redirectErrorStream(true).redirectOutput(output.toFile()).start();
            boolean exited = process.waitFor(60, TimeUnit.SECONDS);
            if (!exited) {
                process.destroyForcibly().waitFor();
            }
            String text = Files.readString(output);
            assertTrue(exited, "it did not end:\n" + text);
            assertEquals(0, process.exitValue(), text);
            return text;
        } finally {
            Files.deleteIfExists(output);
        }
    }

    private static void prepare() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        Logger.AdvancedHooks.disableRobotBaseCheck();
    }

    static final class Play {
        private Play() {}

        public static void main(String[] args) {
            int exit = 1;
            try {
                prepare();
                Logger.addDataReceiver(new WPILOGWriter(args[0]));
                Camera camera = new Camera();
                double[] yawDeg = {0.0};
                GyroIO gyro =
                        new GyroIO() {
                            @Override
                            public void updateInputs(GyroIOInputs inputs) {
                                inputs.connected = true;
                                inputs.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
                                inputs.odometryYawPositions =
                                        new Rotation2d[] {Rotation2d.fromDegrees(yawDeg[0])};
                            }
                        };
                ModuleIO[] modules = new ModuleIO[4];
                for (int i = 0; i < 4; i++) {
                    modules[i] = new StartPositionTest.StillModule();
                }
                Robot robot = new Robot(gyro, modules, camera);
                Random random = new Random(3216);
                Set<Object> sources = new HashSet<>();
                AllianceStationID[] stations = {
                    AllianceStationID.UNKNOWN, AllianceStationID.BLUE_1, AllianceStationID.RED_1
                };
                DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
                for (int i = 0; i < LOOPS; i++) {
                    robot.hands.menu = random.nextInt(400) == 0;
                    if (random.nextInt(100) == 0) {
                        robot.hands.autoDeg = 40 * random.nextInt(9);
                    }
                    if (random.nextInt(100) == 0) {
                        camera.covered = !camera.covered;
                    }
                    if (random.nextInt(150) == 0) {
                        double turned = random.nextInt(360);
                        camera.facingDeg += turned;
                        yawDeg[0] += random.nextBoolean() ? turned : 0.0;
                    }
                    if (random.nextInt(80) == 0) {
                        DriverStationSim.setAllianceStationId(stations[random.nextInt(3)]);
                    }
                    if (random.nextInt(300) == 0) {
                        DriverStationSim.setFmsAttached(random.nextBoolean());
                    }
                    if (i > LOOPS / 2 && random.nextInt(200) == 0) {
                        DriverStationSim.setEnabled(random.nextBoolean());
                    }
                    DriverStationSim.notifyNewData();
                    robot.loop();
                    SimHooks.stepTiming(0.02);
                    sources.add(robot.drive.headingSource());
                }
                assertEquals(3, sources.size(), sources.toString());
                Logger.end();
                System.out.println("played");
                exit = 0;
            } catch (Throwable e) {
                e.printStackTrace();
            }
            System.out.flush();
            Runtime.getRuntime().halt(exit);
        }
    }

    static final class Replay {
        private Replay() {}

        public static void main(String[] args) {
            try {
                prepare();
                Logger.setReplaySource(new WPILOGReader(args[0]));
                Logger.addDataReceiver(new Compare());
                ModuleIO nothing = new ModuleIO() {};
                Robot robot =
                        new Robot(
                                new GyroIO() {},
                                new ModuleIO[] {nothing, nothing, nothing, nothing},
                                new VisionIO() {});
                while (true) { // the logger ends the program with the log
                    robot.loop();
                }
            } catch (Throwable e) {
                e.printStackTrace();
                Runtime.getRuntime().halt(1);
            }
        }
    }

    private static final class Compare implements LogDataReceiver {
        private int loops = 0;
        private int different = 0;

        @Override
        public void putTable(LogTable table) {
            loops++;
            for (String key : COMPARED) {
                String logged = table.get("RealOutputs/" + key, "not there");
                boolean missing = loops > 1 && logged.equals("not there"); // the first is the constructor's
                if (missing
                        || !logged.equals(table.get("ReplayOutputs/" + key, "not there"))) {
                    if (different++ < 5) {
                        System.out.println(
                                "loop " + loops + ", " + key + ": " + logged + " / "
                                        + table.get("ReplayOutputs/" + key, "not there"));
                    }
                }
            }
        }

        @Override
        public void end() {
            System.out.println(loops + " loops, " + different + " different");
            // A replay does not hand out the very last loops of a log.
            if (loops >= LOOPS - 5 && different == 0) {
                System.out.println("replayed the same");
            }
            System.out.flush();
        }
    }
}
