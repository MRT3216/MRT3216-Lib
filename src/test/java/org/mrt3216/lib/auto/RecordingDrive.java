// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.pathplanner.lib.config.PIDConstants;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;

/** A drive that is wherever the test puts it, and that records what it is told to do. */
final class RecordingDrive extends SwerveDrive {
    static final double PATH_TRANSLATION_KP = 2.0;
    static final double PATH_ROTATION_KP = 7.0;

    Pose2d pose = new Pose2d();

    /** Measured velocity on the field. */
    ChassisVelocities fieldVelocities = new ChassisVelocities();

    /** The last velocity command, relative to the robot; null until there is one. */
    ChassisVelocities lastCommand = null;

    int chassisVelocityReads = 0;
    int fieldVelocityReads = 0;

    RecordingDrive() {
        super(
                config(),
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        // Only the test moves this drive.
        CommandScheduler.getInstance().unregisterSubsystem(this);
    }

    @Override
    public Pose2d getPose() {
        return pose;
    }

    @Override
    public void setPose(Pose2d newPose) {
        pose = newPose;
    }

    @Override
    public ChassisVelocities getFieldVelocities() {
        fieldVelocityReads++;
        return fieldVelocities;
    }

    @Override
    public ChassisVelocities getChassisVelocities() {
        chassisVelocityReads++;
        return fieldVelocities.toRobotRelative(pose.getRotation());
    }

    @Override
    public void runVelocity(ChassisVelocities velocities) {
        lastCommand = velocities;
    }

    @Override
    public void stop() {
        lastCommand = new ChassisVelocities();
    }

    static Pose2d pose(double x, double y, double degrees) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SlipCurrent = 80.0;
        return m;
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(0.3, 0.3),
                module(0.3, -0.3),
                module(-0.3, 0.3),
                module(-0.3, -0.3),
                4.0,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                DCMotor.getKrakenX60Foc(1),
                new PIDConstants(PATH_TRANSLATION_KP, 0.0, 0.0),
                new PIDConstants(PATH_ROTATION_KP, 0.0, 0.0));
    }
}
