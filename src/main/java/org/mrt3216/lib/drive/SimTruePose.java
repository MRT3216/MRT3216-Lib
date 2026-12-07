// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

/**
 * Where the simulated robot really is, as opposed to where odometry thinks it is. Simulated
 * cameras render from this pose, so in sim vision can be seen pulling a drifting estimate back.
 *
 * <p>Drift comes from wheel slip: with a slip fraction {@code s}, the robot really travels {@code
 * (1 - s)} of what the drive encoders report, while odometry counts all of it. Heading is not
 * slipped: it follows the wheels exactly, standing in for a good gyro (vision never corrects
 * heading, so slipping it would only trip the heading-mismatch alert). With {@code s = 0} the true
 * pose and the odometry match.
 *
 * <p>Pure: fed module positions, no clock or hardware, so it is unit tested.
 */
public final class SimTruePose {
    private final SwerveDriveKinematics kinematics;
    private SwerveModulePosition[] lastPositions;
    private Pose2d pose;
    private double slipFraction = 0.0;

    /**
     * @param kinematics the drive's kinematics
     * @param startPositions module positions now
     * @param startPose the starting true pose
     */
    public SimTruePose(
            SwerveDriveKinematics kinematics, SwerveModulePosition[] startPositions, Pose2d startPose) {
        this.kinematics = kinematics;
        this.lastPositions = copy(startPositions);
        this.pose = startPose;
    }

    /**
     * Sets the fraction of wheel travel lost to slip, 0 (none) to 0.5. Values outside are clamped;
     * NaN means none.
     */
    public void setSlipFraction(double slipFraction) {
        this.slipFraction = Double.isNaN(slipFraction) ? 0.0 : Math.clamp(slipFraction, 0.0, 0.5);
    }

    public double getSlipFraction() {
        return slipFraction;
    }

    /** Advances the true pose by the wheel motion since the last call. */
    public void update(SwerveModulePosition[] positions) {
        SwerveModulePosition[] deltas = new SwerveModulePosition[positions.length];
        for (int i = 0; i < positions.length; i++) {
            deltas[i] =
                    new SwerveModulePosition(
                            positions[i].distance - lastPositions[i].distance, positions[i].angle);
        }
        lastPositions = copy(positions);
        Twist2d twist = kinematics.toTwist2d(deltas);
        double keep = 1.0 - slipFraction;
        pose = pose.transformBy(new Twist2d(twist.dx * keep, twist.dy * keep, twist.dtheta).exp());
    }

    /**
     * Teleports the true pose (e.g. when the robot pose is reset at the start of an auto). This
     * also throws away the drift so far, so a robot that re-seeds its pose mid-match in sim hides
     * the drift this class exists to show.
     */
    public void reset(SwerveModulePosition[] positions, Pose2d newPose) {
        lastPositions = copy(positions);
        pose = newPose;
    }

    public Pose2d getPose() {
        return pose;
    }

    private static SwerveModulePosition[] copy(SwerveModulePosition[] positions) {
        SwerveModulePosition[] out = new SwerveModulePosition[positions.length];
        for (int i = 0; i < positions.length; i++) {
            out[i] = new SwerveModulePosition(positions[i].distance, positions[i].angle);
        }
        return out;
    }
}
