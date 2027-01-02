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
import org.mrt3216.lib.robot.NoAutoAlert;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** One-call PathPlanner setup for a {@link SwerveDrive}, plus the auto chooser. */
public final class AutoSetup {
    private AutoSetup() {}

    /**
     * Configures PathPlanner's AutoBuilder, the logged pathfinder, path logging, and schedules the
     * warmup commands so the first auto does not stall on class loading. Call once, after the drive
     * is built and before any {@code NamedCommands} are used.
     *
     * <p>When the drive loses its position ({@link SwerveDrive#isPositionLost()}), the robot stops and
     * the PathPlanner command ends, along with any auto it is part of.
     *
     * <p>The pathfinding warmup runs only while the robot is disabled (see {@link
     * #pathfindingWarmup}), so after a restart in a match the first path may take longer to begin.
     */
    public static void configurePathPlanner(SwerveDrive drive) {
        configurePathPlanner(drive, Double.POSITIVE_INFINITY);
    }

    /**
     * {@link #configurePathPlanner(SwerveDrive)} with a speed limit: after a position correction in the
     * middle of a path, the path controller chases the error much faster than the path was planned.
     *
     * @param maxPathSpeedMps the fastest any PathPlanner command may drive, pathfinding included; choose
     *     it a little above the fastest speed of any planned path or pathfinding command, such as 2.5 for
     *     2.0 m/s, because a command planned faster than the limit falls behind its plan. The limit is on
     *     driving speed only, not on turning speed.
     */
    public static void configurePathPlanner(SwerveDrive drive, double maxPathSpeedMps) {
        if (!(maxPathSpeedMps > 0.0)) { // also refuses NaN
            throw new IllegalArgumentException("maxPathSpeedMps must be above 0: " + maxPathSpeedMps);
        }
        SwerveConfig config = drive.getConfig();
        AutoBuilder.configure(
                drive::getPose,
                drive::setPose,
                drive::getChassisVelocities,
                // With the position lost the controller would push ever harder against a pose that
                // no longer moves, so stop, and end the command that drives (a whole auto with it).
                // Waiting for the position would chase the path straight from wherever the robot is.
                // The cancel waits for the end of the loop, so if the loss lands on the very loop a
                // path ends, a one-shot step right after it still runs once; nothing more drives.
                velocities -> {
                    if (drive.isPositionLost()) {
                        drive.stop();
                        Command driving = drive.getCurrentCommand();
                        if (driving != null) {
                            driving.cancel();
                        }
                    } else {
                        drive.runVelocity(limitSpeed(velocities, maxPathSpeedMps));
                    }
                },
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
                .schedule(FollowPathCommand.warmupCommand(), pathfindingWarmup());
    }

    /** Slows vx and vy together, so the direction stays; the turning speed is left alone. */
    private static ChassisVelocities limitSpeed(ChassisVelocities velocities, double maxMps) {
        double speed = Math.hypot(velocities.vx, velocities.vy);
        if (speed <= maxMps) {
            return velocities;
        }
        double scale = maxMps / speed;
        return new ChassisVelocities(velocities.vx * scale, velocities.vy * scale, velocities.omega);
    }

    /**
     * PathPlanner's pathfinding warmup, ended as soon as the robot is enabled. There is one pathfinder
     * for all commands, and it hands each path to whoever asks first. The warmup asks for about 5
     * seconds, so after a code restart in a match it would take the path meant for the driver's or the
     * auto's command, which then never drives and never ends.
     *
     * <p>It checks before it asks. {@code onlyWhile} would check only after the warmup had run once
     * more, in the very loop in which the first real path can be ready.
     */
    private static Command pathfindingWarmup() {
        Command warmup = PathfindingCommand.warmupCommand();
        return new FunctionalCommand(
                        warmup::initialize,
                        () -> {
                            if (RobotState.isDisabled()) {
                                warmup.execute();
                            }
                        },
                        warmup::end,
                        () -> !RobotState.isDisabled() || warmup.isFinished())
                .ignoringDisable(true)
                .withName("PathfindingWarmup");
    }

    /**
     * Builds the auto chooser from every PathPlanner auto in {@code deploy/pathplanner/autos},
     * published and logged under {@code key}. Add test routines with {@code chooser.add(...)}. While the
     * robot is disabled with "None" chosen, {@link NoAutoAlert} warns.
     */
    public static LoggedNetworkChooser<Command> buildAutoChooser(String key) {
        LoggedNetworkChooser<Command> chooser =
                new LoggedNetworkChooser<>(key, AutoBuilder.buildAutoChooser());
        NoAutoAlert.watch(chooser);
        return chooser;
    }
}
