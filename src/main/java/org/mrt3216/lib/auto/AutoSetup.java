// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.tunable.Selectable;

/** One-call PathPlanner setup for a {@link SwerveDrive}, plus the auto chooser. */
public final class AutoSetup {
    /** The "None" of each chooser: PathPlanner makes a new one each time. */
    private static final List<Command> NO_AUTOS = new ArrayList<>();
    /** Whether {@link StartPosition#autosFromHere} settled where the robot is, so that its auto must not. */
    private static boolean keepsPose = false;

    private AutoSetup() {}

    /**
     * Configures PathPlanner's AutoBuilder, the logged pathfinder, path logging, and schedules the
     * warmup commands so the first auto does not stall on class loading. Call once, after the drive
     * is built and before any {@code NamedCommands} are used.
     *
     * <p>The pathfinding warmup runs only while the robot is disabled (see {@link
     * #pathfindingWarmup}), so after a restart in a match the first path may take longer to begin.
     */
    public static void configurePathPlanner(SwerveDrive drive) {
        SwerveConfig config = drive.getConfig();
        AutoBuilder.configure(
                drive::getPose,
                pose -> {
                    if (!keepsPose) {
                        drive.setPoseForAuto(pose);
                    }
                },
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
                .schedule(FollowPathCommand.warmupCommand(), pathfindingWarmup());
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
     * published and logged under {@code key}. Add test routines with {@code chooser.add(...)}.
     */
    public static LoggedNetworkChooser<Command> buildAutoChooser(String key) {
        Selectable<Command> chooser = AutoBuilder.buildAutoChooser();
        NO_AUTOS.add(chooser.getSelected()); // PathPlanner's default is "None"
        return new LoggedNetworkChooser<>(key, chooser);
    }

    /** Whether an auto that resets the odometry at its start is not to. */
    static void keepPose(boolean keep) {
        keepsPose = keep;
    }

    /** Whether this is a real auto: not missing, and not the "None" of {@link #buildAutoChooser}. */
    public static boolean isAuto(Command chosen) {
        return chosen != null && NO_AUTOS.stream().noneMatch(none -> none == chosen);
    }

    /** Where a PathPlanner auto starts, for the blue alliance. Empty for any other command. */
    public static Optional<Pose2d> blueStart(Command chosen) {
        return chosen instanceof PathPlannerAuto auto
                ? Optional.ofNullable(auto.getStartingPose())
                : Optional.empty();
    }
}
