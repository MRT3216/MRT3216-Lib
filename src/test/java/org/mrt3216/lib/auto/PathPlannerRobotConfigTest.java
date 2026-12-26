// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.PathPlannerLogging;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SimHooks;

/** PathPlanner plans with the robot's own weight and motors after {@link AutoSetup}. */
class PathPlannerRobotConfigTest {
    private final CommandScheduler scheduler = CommandScheduler.getInstance();
    private SwerveDrive drive;

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SlipCurrent = 60.0;
        return m;
    }

    /** 50 kg, 5 m/s, grippy tires. */
    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(0.3, 0.3),
                module(0.3, -0.3),
                module(-0.3, 0.3),
                module(-0.3, -0.3),
                5.0,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                DCMotor.getKrakenX60(1),
                new PIDConstants(5.0),
                new PIDConstants(5.0));
    }

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        scheduler.cancelAll();
        AutoBuilder.resetForTesting();
        drive =
                new SwerveDrive(
                        config(),
                        new GyroIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {});
        scheduler.unregisterSubsystem(drive);
        AutoSetup.configurePathPlanner(drive);
    }

    @AfterEach
    void tearDown() {
        scheduler.cancelAll();
        PathPlannerLogging.setLogActivePathCallback(null);
        PathPlannerLogging.setLogTargetPoseCallback(null);
        AutoBuilder.resetForTesting();
        SimHooks.resumeTiming();
    }

    @Test
    void pathsAccelerateAsFastAsThisRobotCan() {
        // The path itself allows far more than any robot can do.
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(2.0, 4.0, Rotation2d.ZERO), new Pose2d(10.0, 4.0, Rotation2d.ZERO)),
                        new PathConstraints(5.0, 100.0, 6.0, 100.0),
                        new IdealStartingState(0.0, Rotation2d.ZERO),
                        new GoalEndState(0.0, Rotation2d.ZERO));
        drive.setPose(new Pose2d(2.0, 4.0, Rotation2d.ZERO));
        List<Pose2d> targets = new ArrayList<>();
        PathPlannerLogging.setLogTargetPoseCallback(targets::add);

        Command follow = AutoBuilder.followPath(path);
        follow.initialize();
        SimHooks.stepTiming(0.3);
        follow.execute();
        follow.end(true);

        // At 60 A a Kraken gives 1.16 Nm. The 0.36 Nm it still gives at 5 m/s count as friction, so
        // 0.80 Nm are left: with a 6:1 gearbox, 5 cm wheels, 4 motors and 50 kg that is 7.7 m/s^2.
        double expected = 0.5 * 7.7 * 0.3 * 0.3;
        assertEquals(1, targets.size());
        assertEquals(2.0 + expected, targets.get(0).getX(), 0.05);
    }
}
