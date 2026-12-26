// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.auto.RecordingDrive.pose;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** What PathPlanner reads from the drive, tells it and logs after {@link AutoSetup}. */
class PathPlannerWiringTest {
    @Test
    void pathPlannerDrivesTheDriveItWasGiven(@TempDir Path directory) throws Exception {
        Path autos = Files.createDirectories(directory.resolve("src/main/deploy/pathplanner/autos"));
        Files.writeString(
                autos.resolve("Wait.auto"),
                "{\"version\":\"2025.0\",\"command\":{\"type\":\"sequential\",\"data\":{\"commands\":[]}},"
                        + "\"resetOdom\":false,\"folder\":null,\"choreoAuto\":false}");
        SeparateJvm.assertPasses(SetupProcess.class, directory, Map.of());
    }

    static final class SetupProcess {
        private static final RecordingDrive DRIVE = new RecordingDrive();

        private SetupProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(SetupProcess::check);
        }

        private static void check() throws Exception {
            LogCapture log = LogCapture.startLogger();
            int[] started = {0};
            CommandScheduler.getInstance().onCommandInitialize(command -> started[0]++);
            AutoSetup.configurePathPlanner(DRIVE);
            assertEquals(2, started[0], "one warmup for following a path and one for finding one");
            CommandScheduler.getInstance().cancelAll();

            poseAndAlliance();
            pathFollowing(log);
            pathfinder(log);
            chooser();
        }

        private static void alliance(AllianceStationID station) {
            DriverStationSim.setAllianceStationId(station);
            DriverStationSim.notifyNewData();
        }

        private static void poseAndAlliance() {
            alliance(AllianceStationID.BLUE_1);
            assertFalse(AutoBuilder.shouldFlip());
            DRIVE.pose = pose(3.0, 2.0, 40.0);
            assertEquals(DRIVE.pose, AutoBuilder.getCurrentPose());
            Pose2d start = pose(1.0, 5.0, 90.0);
            AutoBuilder.resetOdom(start).initialize();
            assertEquals(start, DRIVE.pose);
            alliance(AllianceStationID.RED_1);
            assertTrue(AutoBuilder.shouldFlip());
            alliance(AllianceStationID.BLUE_1);
        }

        private static void pathFollowing(LogCapture log) {
            PathPlannerPath path =
                    new PathPlannerPath(
                            PathPlannerPath.waypointsFromPoses(pose(1.0, 1.0, 0.0), pose(5.0, 1.0, 0.0)),
                            new PathConstraints(2.0, 2.0, 6.0, 12.0),
                            new IdealStartingState(0.0, Rotation2d.ZERO),
                            new GoalEndState(0.0, Rotation2d.ZERO));
            Command follow = AutoBuilder.followPath(path);
            assertEquals(Set.of(DRIVE), follow.getRequirements());

            // 0.5 m to the left of the path's start and turned 0.1 rad, standing still.
            DRIVE.pose = new Pose2d(1.0, 1.5, new Rotation2d(0.1));
            DRIVE.chassisVelocityReads = 0;
            DRIVE.fieldVelocityReads = 0;
            DRIVE.lastCommand = null;
            // No time passes between the two calls, however busy this computer is.
            SimHooks.pauseTiming();
            log.loop(
                    () -> {
                        follow.initialize();
                        follow.execute();
                    });
            SimHooks.resumeTiming();
            assertTrue(DRIVE.chassisVelocityReads > 0, "PathPlanner wants robot-relative velocities");
            assertEquals(0, DRIVE.fieldVelocityReads);
            var field = DRIVE.lastCommand.toFieldRelative(DRIVE.pose.getRotation());
            assertEquals(-0.5 * RecordingDrive.PATH_TRANSLATION_KP, field.vy, 0.05);
            assertEquals(-0.1 * RecordingDrive.PATH_ROTATION_KP, field.omega, 0.05);

            String trajectory = "RealOutputs/Odometry/Trajectory";
            Pose2d[] logged = log.with(trajectory).get(trajectory, Pose2d.struct, new Pose2d[0]);
            assertTrue(logged.length > 2, "only " + logged.length + " poses");
            assertEquals(1.0, logged[0].getX(), 1e-6);
            assertEquals(5.0, logged[logged.length - 1].getX(), 1e-6);
            String setpoint = "RealOutputs/Odometry/TrajectorySetpoint";
            Pose2d target = log.with(setpoint).get(setpoint, Pose2d.struct, new Pose2d());
            assertEquals(1.0, target.getX(), 0.1);
            assertEquals(1.0, target.getY(), 1e-6);
            follow.end(true);
        }

        private static void pathfinder(LogCapture log) {
            log.loop(Pathfinding::isNewPathAvailable);
            assertTrue(
                    log.has("LocalADStarAK/IsNewPathAvailable"), "the pathfinder is the one that logs");
        }

        private static void chooser() {
            var chooser = AutoSetup.buildAutoChooser("Auto Routine");
            chooser.periodic();
            List<String> topics =
                    Arrays.stream(NetworkTableInstance.getDefault().getTopics())
                            .map(topic -> topic.getName())
                            .filter(name -> name.contains("Auto Routine"))
                            .toList();
            assertFalse(topics.isEmpty(), "published under its key");
            assertTrue(
                    Arrays.stream(NetworkTableInstance.getDefault().getTopics())
                            .filter(topic -> topic.getName().contains("Auto Routine/options"))
                            .map(topic -> topic.genericSubscribe())
                            .anyMatch(
                                    subscriber ->
                                            List.of(subscriber.getStringArray(new String[0])).contains("Wait")),
                    () -> "the auto in the deploy folder is offered; topics: " + topics);
        }
    }
}
