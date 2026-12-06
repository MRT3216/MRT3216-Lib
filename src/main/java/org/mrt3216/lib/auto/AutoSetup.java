// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Pose2d;

/** One-call PathPlanner setup for a {@link SwerveDrive}, plus the auto chooser. */
public final class AutoSetup {
    private AutoSetup() {}

    /**
     * Configures PathPlanner's AutoBuilder, the logged pathfinder, path logging, and schedules the
     * warmup commands so the first auto does not stall on class loading. Call once, after the drive
     * is built and before any {@code NamedCommands} are used.
     */
    public static void configurePathPlanner(SwerveDrive drive) {
        SwerveConfig config = drive.getConfig();
        AutoBuilder.configure(
                drive::getPose,
                drive::setPose,
                drive::getChassisVelocities,
                drive::runVelocity,
                new PPHolonomicDriveController(
                        config.pathTranslationPid(), config.pathRotationPid()),
                config.pathPlannerConfig(),
                AllianceFlipUtil::shouldFlip,
                drive);
        Pathfinding.setPathfinder(new LocalADStarAK());
        PathPlannerLogging.setLogActivePathCallback(
                activePath -> Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0])));
        PathPlannerLogging.setLogTargetPoseCallback(
                targetPose -> Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose));

        CommandScheduler.getInstance()
                .schedule(FollowPathCommand.warmupCommand(), PathfindingCommand.warmupCommand());
    }

    /**
     * Builds the auto chooser from every PathPlanner auto in {@code deploy/pathplanner/autos},
     * published and logged under {@code key}. Add test routines with {@code chooser.add(...)}.
     */
    public static LoggedNetworkChooser<Command> buildAutoChooser(String key) {
        return new LoggedNetworkChooser<>(key, AutoBuilder.buildAutoChooser());
    }
}
