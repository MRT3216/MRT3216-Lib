// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionParams;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * A robot that is picked up and placed by hand, and really drives: the real drive, vision, scheduler and
 * PathPlanner. Its auto follows a path of 3 m, and like most autos it sets the pose to its start first.
 */
abstract class PlacedRobot {
    private static final double TICK = 0.02;
    static final Pose2d START = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(30.0));
    static final Pose2d END = new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(30.0));
    private static final Transform3d MOUNT =
            new Transform3d(new Translation3d(0.3, 0.1, 0.4), Rotation3d.ZERO);
    private static int cameraNames = 0;

    /** A module that does at once what it is told. */
    private static final class PerfectModule implements ModuleIO {
        private double speed = 0.0;
        private double position = 0.0;
        private Rotation2d angle = Rotation2d.ZERO;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            position += speed * TICK;
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.drivePositionRad = position;
            inputs.driveVelocityRadPerSec = speed;
            inputs.turnPosition = angle;
            inputs.turnAbsolutePosition = angle;
            inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryDrivePositionsRad = new double[] {position};
            inputs.odometryTurnPositions = new Rotation2d[] {angle};
        }

        @Override
        public void setDriveOpenLoop(double output) {
            speed = 0.0;
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            speed = velocityRadPerSec;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            angle = rotation;
        }
    }

    /** Follows the real robot, also when it is turned by hand. It is zero where the robot booted. */
    private final class Gyro implements GyroIO {
        @Override
        public void updateInputs(GyroIOInputs inputs) {
            Rotation2d yaw = drive == null ? Rotation2d.ZERO : truth().getRotation().minus(bootHeading);
            inputs.connected = true;
            inputs.yawVelocityValid = true;
            inputs.yawVelocityRadPerSec = drive == null ? 0.0 : drive.getChassisVelocities().omega;
            inputs.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryYawPositions = new Rotation2d[] {yaw};
        }
    }

    final class Camera implements VisionIO {
        boolean covered = true;
        double wrongDeg = 0.0;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            if (covered) {
                return;
            }
            Rotation2d facing = truth().getRotation().plus(Rotation2d.fromDegrees(wrongDeg));
            Pose3d camera =
                    new Pose3d(new Pose2d(truth().getTranslation(), facing)).transformBy(MOUNT);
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

    final CommandScheduler scheduler = CommandScheduler.getInstance();
    final List<Camera> cameras = new ArrayList<>();
    private Rotation2d bootHeading = Rotation2d.ZERO;
    private boolean red = false;
    Command chosen;
    SwerveDrive drive;
    private Vision vision;
    StartPosition startPosition;
    int pathsBegun = 0;

    void boot(boolean red) {
        assertTrue(HAL.initialize());
        shutDown();
        this.red = red;
        SimHooks.pauseTiming();
        SimHooks.stepTiming(3.0);
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
        cameras.clear();
        List<CameraConfig> configs = new ArrayList<>();
        for (int i = 0; i < 2; i++) {
            cameras.add(new Camera());
            configs.add(new CameraConfig("here-" + cameraNames++, MOUNT));
        }
        drive = null;
        bootHeading = Rotation2d.ZERO;
        drive =
                new SwerveDrive(
                        StartPositionTest.config(),
                        new Gyro(),
                        new PerfectModule(),
                        new PerfectModule(),
                        new PerfectModule(),
                        new PerfectModule());
        vision =
                new Vision(
                        drive, StartPositionTest.FIELD, Set.of(), VisionParams.defaults(), configs,
                        cameras.toArray(new VisionIO[0]));
        vision.correctHeadingWhileDisabled();
        AutoSetup.configurePathPlanner(drive);
        scheduler.cancelAll(); // the warmups
        pathsBegun = 0;
        chosen = auto();
        startPosition = new StartPosition(drive, vision, () -> chosen);
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        place(START);
        loops(3);
    }

    PathPlannerAuto auto() {
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(START.getTranslation(), Rotation2d.ZERO),
                                new Pose2d(END.getTranslation(), Rotation2d.ZERO)),
                        new PathConstraints(2.0, 2.0, 6.0, 6.0),
                        null,
                        new GoalEndState(0.0, END.getRotation()));
        return new PathPlannerAuto(
                Commands.sequence(
                        AutoBuilder.resetOdom(START),
                        Commands.runOnce(() -> pathsBegun++),
                        AutoBuilder.followPath(path)),
                START);
    }

    @BeforeEach
    void start() {
        boot(false);
    }

    @AfterEach
    void shutDown() {
        scheduler.cancelAll();
        if (drive != null) {
            scheduler.unregisterSubsystem(drive);
            scheduler.unregisterSubsystem(vision);
        }
        AutoBuilder.resetForTesting();
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    Pose2d truth() {
        return drive.getSimTruePose();
    }

    Pose2d ours(Pose2d blue) {
        return AllianceFlipUtil.apply(blue, red);
    }

    /** Picks the robot up. The pose is meant for blue; on red it is the same place seen from the other end. */
    void place(Pose2d blue) {
        drive.setSimTruePose(ours(blue));
    }

    static Pose2d offStart(double x, double y, double degrees) {
        return new Pose2d(
                START.getTranslation().plus(new Translation2d(x, y)),
                START.getRotation().plus(Rotation2d.fromDegrees(degrees)));
    }

    void loops(int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(TICK);
            DriverStationSim.notifyNewData();
            scheduler.run();
            startPosition.periodic();
        }
    }

    void uncover(boolean sees) {
        cameras.forEach(camera -> camera.covered = !sees);
    }

    /** As the robot does: at each enable it asks for its auto and schedules it. */
    Command enableAuto() {
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Command auto = robotsAuto();
        scheduler.schedule(auto);
        return auto;
    }

    /** What the robot gives as its auto. */
    Command robotsAuto() {
        return chosen;
    }

    void disable() {
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        scheduler.run(); // which stops the auto
        drive.stop();
    }

    void teleop(int count) {
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        loops(count);
        disable();
    }

    static void assertNear(Pose2d expected, Pose2d actual, double meters, String message) {
        String where = message + ", at " + actual;
        assertEquals(0.0, expected.getTranslation().getDistance(actual.getTranslation()), meters, where);
        assertEquals(0.0, expected.getRotation().minus(actual.getRotation()).getDegrees(), 3.0, where);
    }
}
