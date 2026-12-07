// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Approach from 6328's LaunchCalculator (Littleton Robotics, BSD license).
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.shooting;

import java.util.function.DoubleUnaryOperator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Where to aim a launcher while the robot moves (shoot on the move), as 6328 does it. Pure math: no
 * hardware, logging or clock, so it is unit tested and replays exactly. The robot code logs the
 * {@link Solution} and feeds its heading to the drive and its distance to the launcher's
 * speed/angle tables.
 *
 * <p>Steps:
 *
 * <ol>
 *   <li>Predict the robot pose {@code phaseDelaySecs} ahead (the time from now until the game
 *       piece actually leaves: loop, CAN and mechanism lag), from the field-relative velocity.
 *   <li>Find the launcher's position and its field velocity (robot velocity plus the spin of its
 *       offset from the robot center).
 *   <li>The piece inherits that velocity, so aim at a virtual target moved back along it: {@code
 *       aimPoint = target - launcherVelocity * timeOfFlight(distance to aimPoint)}. Repeat until
 *       it settles (a few iterations).
 *   <li>Heading: point the launcher at the aim point. Heading rate: how fast that bearing turns
 *       with the current motion, for a feedforward on the heading controller.
 * </ol>
 *
 * <p>The time-of-flight table is measured on the real launcher, so it already includes drag along
 * the shot. The one drag term here is on the velocity the piece inherits from the robot: with
 * {@code dragTimeConstantSecs = tau > 0}, that sideways speed decays, so the piece drifts {@code
 * v * tau * (1 - e^(-t/tau))} instead of {@code v * t} (6328 uses 0.375 s). Set 0 for no drag.
 */
public final class ShotSolver {
    /**
     * @param robotToLauncher where the launcher sits on the robot and which way it fires (rotation
     *     0 = forward)
     * @param phaseDelaySecs time from now until the piece leaves the launcher
     * @param timeOfFlight seconds in the air for a horizontal distance in meters (measured table)
     * @param dragTimeConstantSecs decay time of the velocity the piece inherits; 0 for none
     * @param minDistanceMeters shortest distance the tables cover
     * @param maxDistanceMeters longest distance the tables cover
     * @param iterations aim-point iterations; 10 is plenty
     * @param convergedMeters aim-point change below which the solve counts as settled
     */
    public record Config(
            Transform2d robotToLauncher,
            double phaseDelaySecs,
            DoubleUnaryOperator timeOfFlight,
            double dragTimeConstantSecs,
            double minDistanceMeters,
            double maxDistanceMeters,
            int iterations,
            double convergedMeters) {}

    /**
     * One solve.
     *
     * @param robotHeading field heading that points the launcher at the aim point
     * @param headingRateRadPerSec how fast that heading is changing, for a feedforward
     * @param distanceMeters launcher to aim point: look this up in the speed/angle tables
     * @param timeOfFlightSecs time in the air for that distance
     * @param aimPoint the virtual target on the field
     * @param launcherPosition where the launcher will be when the piece leaves
     * @param converged whether the aim point settled within {@code convergedMeters}
     * @param inRange whether {@code distanceMeters} is inside the tables' range
     */
    public record Solution(
            Rotation2d robotHeading,
            double headingRateRadPerSec,
            double distanceMeters,
            double timeOfFlightSecs,
            Translation2d aimPoint,
            Translation2d launcherPosition,
            boolean converged,
            boolean inRange) {
        /** Converged and in range: safe to use for a shot. */
        public boolean valid() {
            return converged && inRange;
        }
    }

    private final Config config;

    public ShotSolver(Config config) {
        this.config = config;
    }

    /**
     * @param robotPose current estimated pose
     * @param fieldVelocity current field-relative velocity (vx, vy in m/s, omega in rad/s); the
     *     commanded velocity is better than the measured one when the drive provides it
     * @param target the target's center on the field
     */
    public Solution solve(Pose2d robotPose, ChassisVelocities fieldVelocity, Translation2d target) {
        double dt = config.phaseDelaySecs();
        Translation2d robotVelocity = new Translation2d(fieldVelocity.vx, fieldVelocity.vy);
        Pose2d futureRobot =
                new Pose2d(
                        robotPose.getTranslation().plus(robotVelocity.times(dt)),
                        robotPose.getRotation().plus(new Rotation2d(fieldVelocity.omega * dt)));

        Translation2d launcherOffset =
                config.robotToLauncher().getTranslation().rotateBy(futureRobot.getRotation());
        Translation2d launcherPosition = futureRobot.getTranslation().plus(launcherOffset);
        // v = v_robot + omega x r
        Translation2d launcherVelocity =
                robotVelocity.plus(
                        new Translation2d(
                                -fieldVelocity.omega * launcherOffset.getY(),
                                fieldVelocity.omega * launcherOffset.getX()));

        Translation2d aimPoint = target;
        double distance = launcherPosition.getDistance(aimPoint);
        double timeOfFlight = config.timeOfFlight().applyAsDouble(distance);
        boolean converged = false;
        for (int i = 0; i < config.iterations(); i++) {
            Translation2d next = target.minus(launcherVelocity.times(driftTime(timeOfFlight)));
            double change = next.getDistance(aimPoint);
            aimPoint = next;
            distance = launcherPosition.getDistance(aimPoint);
            timeOfFlight = config.timeOfFlight().applyAsDouble(distance);
            if (change < config.convergedMeters()) {
                converged = true;
                break;
            }
        }

        Translation2d toAim = aimPoint.minus(launcherPosition);
        Rotation2d bearing = new Rotation2d(Math.atan2(toAim.getY(), toAim.getX()));
        Rotation2d robotHeading = bearing.minus(config.robotToLauncher().getRotation());

        // Bearing rate from relative motion: (r x v_rel) / |r|^2, with v_rel = -v_launcher.
        double r2 = toAim.getSquaredNorm();
        double headingRate = r2 < 1e-9 ? 0.0 : toAim.cross(launcherVelocity.unaryMinus()) / r2;

        return new Solution(
                robotHeading,
                headingRate,
                distance,
                timeOfFlight,
                aimPoint,
                launcherPosition,
                converged,
                distance >= config.minDistanceMeters() && distance <= config.maxDistanceMeters());
    }

    /** Seconds of full inherited speed equivalent to {@code t} seconds of decaying speed. */
    double driftTime(double t) {
        double tau = config.dragTimeConstantSecs();
        return tau > 0.0 ? tau * (1.0 - Math.exp(-t / tau)) : t;
    }

    /**
     * Whether the robot is pointed well enough to shoot: the solution is {@link Solution#valid()}
     * and the heading is within the angle the target's radius subtends at this distance, plus a
     * fixed tolerance (1678 gates its shots the same way). False for an unconverged or
     * out-of-range solution, however well aimed.
     */
    public static boolean isAimed(
            Rotation2d currentHeading,
            Solution solution,
            double targetRadiusMeters,
            double extraToleranceRad) {
        if (!solution.valid()) {
            return false;
        }
        double allowed =
                Math.atan2(targetRadiusMeters, Math.max(solution.distanceMeters(), 1e-6))
                        + extraToleranceRad;
        return Math.abs(currentHeading.minus(solution.robotHeading()).getRadians()) <= allowed;
    }
}
