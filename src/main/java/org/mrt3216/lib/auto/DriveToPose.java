// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command2.Command;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;

/**
 * Drives straight to a field pose with profiled PID on distance and heading. Use it for the last
 * meter or two of auto-align, where a planned path is overkill; use PathPlanner pathfinding for
 * longer trips around obstacles.
 */
public class DriveToPose extends Command {
    /**
     * Gains and limits for {@link DriveToPose}.
     *
     * @param driveKp distance P gain ((m/s) per m)
     * @param driveKd distance D gain
     * @param driveMaxVelocity m/s
     * @param driveMaxAcceleration m/s^2
     * @param thetaKp heading P gain ((rad/s) per rad)
     * @param thetaKd heading D gain
     * @param thetaMaxVelocity rad/s
     * @param thetaMaxAcceleration rad/s^2
     * @param positionToleranceMeters done when closer than this
     * @param angleToleranceRad and heading error is under this
     */
    public record Config(
            double driveKp,
            double driveKd,
            double driveMaxVelocity,
            double driveMaxAcceleration,
            double thetaKp,
            double thetaKd,
            double thetaMaxVelocity,
            double thetaMaxAcceleration,
            double positionToleranceMeters,
            double angleToleranceRad) {
        /** Gentle starting values; raise the limits once the robot tracks well. */
        public static Config defaults() {
            return new Config(3.0, 0.0, 3.0, 3.0, 5.0, 0.0, 6.0, 12.0, 0.02, Math.toRadians(2.0));
        }
    }

    private final SwerveDrive drive;
    private final Supplier<Pose2d> targetSupplier;
    private final Config config;
    private final boolean finishAtGoal;
    private final ProfiledPIDController driveController;
    private final ProfiledPIDController thetaController;

    /**
     * @param drive the drive
     * @param targetSupplier target pose on the field, already alliance-flipped; read every loop
     * @param config gains and limits
     * @param finishAtGoal end the command when within tolerance; otherwise hold until interrupted
     */
    public DriveToPose(
            SwerveDrive drive, Supplier<Pose2d> targetSupplier, Config config, boolean finishAtGoal) {
        this.drive = drive;
        this.targetSupplier = targetSupplier;
        this.config = config;
        this.finishAtGoal = finishAtGoal;
        driveController =
                new ProfiledPIDController(
                        config.driveKp(),
                        0.0,
                        config.driveKd(),
                        new TrapezoidProfile.Constraints(
                                config.driveMaxVelocity(), config.driveMaxAcceleration()));
        thetaController =
                new ProfiledPIDController(
                        config.thetaKp(),
                        0.0,
                        config.thetaKd(),
                        new TrapezoidProfile.Constraints(
                                config.thetaMaxVelocity(), config.thetaMaxAcceleration()));
        thetaController.enableContinuousInput(-Math.PI, Math.PI);
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        Pose2d current = drive.getPose();
        Pose2d target = targetSupplier.get();
        ChassisVelocities fieldVelocity = drive.getFieldVelocities();
        Translation2d toTarget = target.getTranslation().minus(current.getTranslation());
        double distance = toTarget.getNorm();
        // Start the distance profile at the current speed toward the target, for a smooth hand-off.
        double distanceRate =
                distance > 1e-6
                        ? -(fieldVelocity.vx * toTarget.getX() + fieldVelocity.vy * toTarget.getY()) / distance
                        : 0.0;
        driveController.reset(distance, Math.min(0.0, distanceRate));
        thetaController.reset(current.getRotation().getRadians(), fieldVelocity.omega);
    }

    @Override
    public void execute() {
        Pose2d current = drive.getPose();
        Pose2d target = targetSupplier.get();
        Translation2d toTarget = target.getTranslation().minus(current.getTranslation());
        double distance = toTarget.getNorm();

        // The controller drives distance to zero; its output is speed toward the target.
        double speed = -driveController.calculate(distance, 0.0);
        double vx = 0.0;
        double vy = 0.0;
        if (distance > 1e-6) {
            vx = speed * toTarget.getX() / distance;
            vy = speed * toTarget.getY() / distance;
        }
        double omega =
                thetaController.calculate(
                        current.getRotation().getRadians(), target.getRotation().getRadians());

        if (distance < config.positionToleranceMeters()) {
            vx = 0.0;
            vy = 0.0;
        }
        drive.runVelocity(new ChassisVelocities(vx, vy, omega).toRobotRelative(current.getRotation()));

        Logger.recordOutput("DriveToPose/Target", target);
        Logger.recordOutput("DriveToPose/DistanceMeters", distance);
        Logger.recordOutput("DriveToPose/AtGoal", atGoal());
    }

    /** True when within both position and heading tolerance. */
    public boolean atGoal() {
        Pose2d current = drive.getPose();
        Pose2d target = targetSupplier.get();
        double distance = current.getTranslation().getDistance(target.getTranslation());
        double angleError = Math.abs(current.getRotation().minus(target.getRotation()).getRadians());
        return distance < config.positionToleranceMeters() && angleError < config.angleToleranceRad();
    }

    @Override
    public boolean isFinished() {
        return finishAtGoal && atGoal();
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }
}
