// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command2.Command;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;

/**
 * Drives straight to a field pose with profiled PID on distance and heading. Use it for the last
 * meter or two of auto-align, where a planned path is overkill; use PathPlanner pathfinding for
 * longer trips around obstacles.
 *
 * <p>Each axis commands the profile's own velocity (feedforward) plus a P/D correction toward the
 * profile's setpoint, as 6328 and 254 do. The feedforward fades out near the goal so the robot does
 * not overshoot on arrival: it is full beyond {@code ffMaxRadiusMeters} (or {@code
 * thetaFfMaxErrorRad} for heading) and zero inside {@code ffMinRadiusMeters} ({@code
 * thetaFfMinErrorRad}).
 *
 * <p>The target is read once per loop, in {@link #execute()}, and that same target is used for
 * the command, the logs and {@link #atGoal()}. When the target moves more than {@code
 * retargetThresholdMeters} in one loop (a nearest-tag button switching tags, say), the distance
 * profile is re-seeded at the new distance with its own velocity carried onto the new line, so the
 * command does not step; along the line the speed keeps changing at no more than the profile's
 * acceleration. A target that jumps sideways or behind the robot still turns or slows the command
 * at once, because it only ever points at the target.
 *
 * <p>A command that starts (or re-seeds) too close and too fast to stop at {@code
 * driveMaxAcceleration} brakes harder than that at first, down to a speed it can stop from.
 *
 * <p>The linear command is clamped to {@code driveMaxVelocity} and omega to {@code
 * thetaMaxVelocity}, whatever the P terms ask for. {@link #atGoal()} also needs the measured speed
 * and turn rate under {@code finishSpeedToleranceMps} and {@code finishOmegaToleranceRadPerSec},
 * so a robot passing through the goal at speed does not end the command.
 *
 * <p>When the drive loses its position ({@link SwerveDrive#isPositionLost()}), the command stops the
 * robot and ends without having arrived, also one that otherwise holds until interrupted. A step
 * that needs the robot at the target must check {@link #atGoal()} first.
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
     * @param ffMinRadiusMeters distance feedforward is zero closer than this
     * @param ffMaxRadiusMeters distance feedforward is full farther than this
     * @param thetaFfMinErrorRad heading feedforward is zero below this heading error
     * @param thetaFfMaxErrorRad heading feedforward is full above this heading error
     * @param retargetThresholdMeters re-seed the distance profile when the target moves farther
     *     than this between two loops
     * @param finishSpeedToleranceMps at goal only while the measured linear speed is under this
     *     (m/s); {@code Double.POSITIVE_INFINITY} turns the check off
     * @param finishOmegaToleranceRadPerSec and the measured turn rate is under this (rad/s)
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
            double angleToleranceRad,
            double ffMinRadiusMeters,
            double ffMaxRadiusMeters,
            double thetaFfMinErrorRad,
            double thetaFfMaxErrorRad,
            double retargetThresholdMeters,
            double finishSpeedToleranceMps,
            double finishOmegaToleranceRadPerSec) {
        /**
         * The 14-value form from before the re-seed threshold and finish tolerances existed: those
         * three take their {@link #defaults()} values (1 cm, 0.1 m/s, 15 degrees per second).
         */
        public Config(
                double driveKp,
                double driveKd,
                double driveMaxVelocity,
                double driveMaxAcceleration,
                double thetaKp,
                double thetaKd,
                double thetaMaxVelocity,
                double thetaMaxAcceleration,
                double positionToleranceMeters,
                double angleToleranceRad,
                double ffMinRadiusMeters,
                double ffMaxRadiusMeters,
                double thetaFfMinErrorRad,
                double thetaFfMaxErrorRad) {
            this(
                    driveKp,
                    driveKd,
                    driveMaxVelocity,
                    driveMaxAcceleration,
                    thetaKp,
                    thetaKd,
                    thetaMaxVelocity,
                    thetaMaxAcceleration,
                    positionToleranceMeters,
                    angleToleranceRad,
                    ffMinRadiusMeters,
                    ffMaxRadiusMeters,
                    thetaFfMinErrorRad,
                    thetaFfMaxErrorRad,
                    DEFAULT_RETARGET_THRESHOLD_METERS,
                    DEFAULT_FINISH_SPEED_TOLERANCE_MPS,
                    DEFAULT_FINISH_OMEGA_TOLERANCE_RAD_PER_SEC);
        }

        /**
         * A copy of this config with new translation limits; every other value is unchanged. Use it
         * to slow one approach without repeating the other fifteen numbers.
         *
         * @param maxVelocity linear speed limit (m/s), finite and above zero
         * @param maxAcceleration linear acceleration limit (m/s^2), finite and above zero
         * @throws IllegalArgumentException if either limit is not finite and above zero (zero, negative,
         *     NaN or infinite)
         */
        public Config withTranslationLimits(double maxVelocity, double maxAcceleration) {
            if (!Double.isFinite(maxVelocity)
                    || !Double.isFinite(maxAcceleration)
                    || maxVelocity <= 0.0
                    || maxAcceleration <= 0.0) {
                throw new IllegalArgumentException(
                        "Translation limits must be finite and above zero: velocity="
                                + maxVelocity
                                + ", acceleration="
                                + maxAcceleration);
            }
            return new Config(
                    driveKp,
                    driveKd,
                    maxVelocity,
                    maxAcceleration,
                    thetaKp,
                    thetaKd,
                    thetaMaxVelocity,
                    thetaMaxAcceleration,
                    positionToleranceMeters,
                    angleToleranceRad,
                    ffMinRadiusMeters,
                    ffMaxRadiusMeters,
                    thetaFfMinErrorRad,
                    thetaFfMaxErrorRad,
                    retargetThresholdMeters,
                    finishSpeedToleranceMps,
                    finishOmegaToleranceRadPerSec);
        }

        /**
         * Gentle starting values; raise the limits once the robot tracks well. Feedforward fades
         * between 1 and 5 cm (6328's values) and between 0 and 5 degrees of heading error. A target
         * that moves more than 1 cm in a loop re-seeds the profile. The command finishes only below
         * 0.1 m/s and 15 degrees per second.
         */
        public static Config defaults() {
            return new Config(
                    3.0,
                    0.0,
                    3.0,
                    3.0,
                    5.0,
                    0.0,
                    6.0,
                    12.0,
                    0.02,
                    Math.toRadians(2.0),
                    0.01,
                    0.05,
                    0.0,
                    Math.toRadians(5.0),
                    DEFAULT_RETARGET_THRESHOLD_METERS,
                    DEFAULT_FINISH_SPEED_TOLERANCE_MPS,
                    DEFAULT_FINISH_OMEGA_TOLERANCE_RAD_PER_SEC);
        }
    }

    private static final double DEFAULT_RETARGET_THRESHOLD_METERS = 0.01;
    private static final double DEFAULT_FINISH_SPEED_TOLERANCE_MPS = 0.1;
    private static final double DEFAULT_FINISH_OMEGA_TOLERANCE_RAD_PER_SEC = Math.toRadians(15.0);

    private final SwerveDrive drive;
    private final Supplier<Pose2d> targetSupplier;
    private final Config config;
    private final boolean finishAtGoal;
    private final ProfiledPIDController driveController;
    private final ProfiledPIDController thetaController;

    /** The target read this loop; null until the command first runs. */
    private Pose2d currentTarget = null;

    /** Where the distance profile's setpoint was on the field last loop. */
    private Translation2d lastSetpointTranslation = new Translation2d();

    /** The distance profile's velocity last loop, field-relative (m/s), toward the target then. */
    private Translation2d lastSetpointVelocity = new Translation2d();

    /**
     * @param drive the drive
     * @param targetSupplier target pose on the field, already alliance-flipped; read once per loop
     * @param config gains and limits
     * @param finishAtGoal end the command when within tolerance; otherwise hold until interrupted
     *     (or until the drive loses its position)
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
        currentTarget = target;
        ChassisVelocities fieldVelocity = drive.getFieldVelocities();
        Translation2d toTarget = target.getTranslation().minus(current.getTranslation());
        double distance = toTarget.getNorm();
        // Start the distance profile at the current speed toward the target, for a smooth hand-off.
        double distanceRate =
                distance > 1e-6
                        ? -(fieldVelocity.vx * toTarget.getX() + fieldVelocity.vy * toTarget.getY()) / distance
                        : 0.0;
        driveController.reset(distance, stoppableRate(distance, distanceRate));
        thetaController.reset(current.getRotation().getRadians(), fieldVelocity.omega);
        lastSetpointTranslation = current.getTranslation();
        lastSetpointVelocity = new Translation2d(fieldVelocity.vx, fieldVelocity.vy);
    }

    @Override
    public void execute() {
        boolean positionLost = drive.isPositionLost();
        Logger.recordOutput("DriveToPose/PositionLost", positionLost);
        if (positionLost) {
            drive.stop();
            Logger.recordOutput("DriveToPose/AtGoal", false);
            return;
        }
        Pose2d current = drive.getPose();
        Pose2d target = targetSupplier.get();
        Pose2d previousTarget = currentTarget;
        currentTarget = target;
        Translation2d toTarget = target.getTranslation().minus(current.getTranslation());
        double distance = toTarget.getNorm();

        // The profile tracks distance to the target, so a target that jumps would jump the measured
        // distance but not the setpoint, and the P term would step the speed (kP 3 turns a 1 m jump
        // into 3 m/s). Instead carry the profile's own state over: its setpoint's distance to the
        // new target, and its velocity along the new line, so the robot's lag behind the profile and
        // the feedforward both continue (6328's approach).
        boolean retargeted =
                previousTarget != null
                        && target.getTranslation().getDistance(previousTarget.getTranslation())
                                > config.retargetThresholdMeters();
        if (retargeted) {
            double seedRate =
                    distance > 1e-6
                            ? -(lastSetpointVelocity.getX() * toTarget.getX()
                                            + lastSetpointVelocity.getY() * toTarget.getY())
                                    / distance
                            : 0.0;
            double seedDistance = lastSetpointTranslation.getDistance(target.getTranslation());
            driveController.reset(seedDistance, stoppableRate(seedDistance, seedRate));
        }

        // The distance profile runs toward a goal of 0, so its setpoint velocity is negative while
        // closing in. Both terms are negated: positive speed drives toward the target.
        double correction = -driveController.calculate(distance, 0.0);
        double driveFfScale = fade(distance, config.ffMinRadiusMeters(), config.ffMaxRadiusMeters());
        double feedforward = -driveController.getSetpoint().velocity * driveFfScale;
        double speed = correction + feedforward;
        double vx = 0.0;
        double vy = 0.0;
        if (distance > 1e-6) {
            vx = speed * toTarget.getX() / distance;
            vy = speed * toTarget.getY() / distance;
        }
        // The profile caps the feedforward, but the P term can add on top of it.
        double linearSpeed = Math.hypot(vx, vy);
        if (linearSpeed > config.driveMaxVelocity()) {
            vx *= config.driveMaxVelocity() / linearSpeed;
            vy *= config.driveMaxVelocity() / linearSpeed;
        }

        double headingError = Math.abs(current.getRotation().minus(target.getRotation()).getRadians());
        double thetaCorrection =
                thetaController.calculate(
                        current.getRotation().getRadians(), target.getRotation().getRadians());
        double thetaFfScale =
                fade(headingError, config.thetaFfMinErrorRad(), config.thetaFfMaxErrorRad());
        double omega =
                Math.clamp(
                        thetaCorrection + thetaController.getSetpoint().velocity * thetaFfScale,
                        -config.thetaMaxVelocity(),
                        config.thetaMaxVelocity());

        if (distance < config.positionToleranceMeters()) {
            vx = 0.0;
            vy = 0.0;
        }
        drive.runVelocity(new ChassisVelocities(vx, vy, omega).toRobotRelative(current.getRotation()));

        double setpointDistance = driveController.getSetpoint().position;
        if (distance > 1e-6) {
            lastSetpointTranslation =
                    target.getTranslation().minus(toTarget.times(setpointDistance / distance));
            lastSetpointVelocity =
                    toTarget.times(-driveController.getSetpoint().velocity / distance);
        } else {
            lastSetpointTranslation = target.getTranslation();
            lastSetpointVelocity = new Translation2d();
        }
        Logger.recordOutput("DriveToPose/Goal", target);
        Logger.recordOutput(
                "DriveToPose/Setpoint",
                new Pose2d(
                        lastSetpointTranslation, new Rotation2d(thetaController.getSetpoint().position)));
        Logger.recordOutput("DriveToPose/DistanceMeters", distance);
        Logger.recordOutput("DriveToPose/DistanceSetpointMeters", setpointDistance);
        Logger.recordOutput("DriveToPose/DistanceFeedforwardMps", feedforward);
        Logger.recordOutput("DriveToPose/DistanceCorrectionMps", correction);
        Logger.recordOutput("DriveToPose/CommandedSpeedMps", Math.hypot(vx, vy));
        Logger.recordOutput("DriveToPose/Retargeted", retargeted);
        Logger.recordOutput("DriveToPose/HeadingErrorRad", headingError);
        Logger.recordOutput("DriveToPose/HeadingSetpointRad", thetaController.getSetpoint().position);
        Logger.recordOutput("DriveToPose/AtGoal", atGoal(current, target));
    }

    /**
     * The profile velocity to start with (negative, closing in): the current one, but no faster than
     * the profile can stop from in {@code distance}. Started any faster, the profile itself runs past
     * the target and comes back, and takes the robot with it. Moving away counts as standing still.
     */
    private double stoppableRate(double distance, double rate) {
        double fastest =
                Math.min(
                        config.driveMaxVelocity(), Math.sqrt(2.0 * config.driveMaxAcceleration() * distance));
        return Math.clamp(rate, -fastest, 0.0);
    }

    /**
     * 0 at or below {@code min}, 1 at or above {@code max}, linear in between. A degenerate range
     * (max not above min) is a step at {@code min}.
     */
    static double fade(double value, double min, double max) {
        if (max <= min) {
            return value > min ? 1.0 : 0.0;
        }
        return Math.clamp((value - min) / (max - min), 0.0, 1.0);
    }

    /**
     * True when within both position and heading tolerance of the target read this loop (or, before
     * the command first runs, of a fresh read), and the measured speed and turn rate are under the
     * finish tolerances. Never true while the position is lost or the speed is not measured.
     */
    public boolean atGoal() {
        Pose2d target = currentTarget != null ? currentTarget : targetSupplier.get();
        return atGoal(drive.getPose(), target);
    }

    private boolean atGoal(Pose2d current, Pose2d target) {
        double distance = current.getTranslation().getDistance(target.getTranslation());
        double angleError = Math.abs(current.getRotation().minus(target.getRotation()).getRadians());
        ChassisVelocities velocity = drive.getFieldVelocities();
        return !drive.isPositionLost()
                && drive.isVelocityMeasured()
                && distance < config.positionToleranceMeters()
                && angleError < config.angleToleranceRad()
                && Math.hypot(velocity.vx, velocity.vy) < config.finishSpeedToleranceMps()
                && Math.abs(velocity.omega) < config.finishOmegaToleranceRadPerSec();
    }

    @Override
    public boolean isFinished() {
        return drive.isPositionLost() || (finishAtGoal && atGoal());
    }

    @Override
    public void end(boolean interrupted) {
        currentTarget = null;
        drive.stop();
    }
}
