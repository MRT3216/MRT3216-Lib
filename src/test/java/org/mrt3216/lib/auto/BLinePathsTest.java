// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;

import bline.commands.FollowPath;
import bline.field.FlippingUtil;
import bline.following.DriveType;
import bline.path.Path;
import bline.path.Path.DefaultGlobalConstraints;
import bline.path.Path.PathConstraints;
import bline.path.Path.RotationTarget;
import bline.path.Path.TranslationTarget;
import bline.path.Path.Waypoint;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.TestScheduler;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

/** Paths drawn from the blue corner end up in the right place in WPILib's center frame. */
class BLinePathsTest {
    private static final double EPS = 1e-9;

    @BeforeEach
    void field() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
    }

    @AfterEach
    void restore() {
        AllianceFlipUtil.configure(16.541, 8.069, AllianceFlipUtil.Symmetry.ROTATIONAL);
        AutoSetup.configureFlipping();
    }

    /** Starts 1 m from the blue wall and 2 m from the right-hand side, facing the red wall. */
    private static Path drawnPath() {
        return new Path(
                List.of(
                        new Waypoint(new Pose2d(1.0, 2.0, Rotation2d.ZERO)),
                        new TranslationTarget(2.0, 3.0),
                        new RotationTarget(Rotation2d.fromDegrees(30.0), 0.5),
                        new Waypoint(new Pose2d(3.0, 3.5, Rotation2d.fromDegrees(90.0)))),
                new PathConstraints(),
                new DefaultGlobalConstraints(2.0, 3.0, 360.0, 720.0, 0.03, 2.0, 0.2));
    }

    private static void assertPose(double x, double y, double degrees, Pose2d actual) {
        assertEquals(x, actual.getX(), EPS);
        assertEquals(y, actual.getY(), EPS);
        assertEquals(
                0.0, actual.getRotation().minus(Rotation2d.fromDegrees(degrees)).getDegrees(), 1e-6);
    }

    @Test
    void theBlueWallIsAtPositiveXAndTheRobotFacesAwayFromIt() {
        Path path = BLinePaths.toFieldFrame(drawnPath());
        assertPose(7.0, 2.0, 180.0, path.getAuthoredStartPose().orElseThrow());
        assertEquals(new Translation2d(6.0, 1.0), ((TranslationTarget) path.getElement(1)).translation());
        assertEquals(
                -150.0, ((RotationTarget) path.getElement(2)).rotation().getDegrees(), 1e-6);
        assertEquals(0.5, ((RotationTarget) path.getElement(2)).t_ratio(), EPS);
    }

    @Test
    void onRedBLineFlipsAboutTheFieldCenterLikeAllianceFlipUtil() {
        AutoSetup.configureFlipping();
        assertEquals(0.0, FlippingUtil.fieldSizeX, EPS);
        Path path = BLinePaths.toFieldFrame(drawnPath());
        Pose2d blueStart = path.getAuthoredStartPose().orElseThrow();
        Pose2d redStart = path.setFlipped(true).getAuthoredStartPose().orElseThrow();
        assertPose(-7.0, -2.0, 0.0, redStart);
        Pose2d expected = AllianceFlipUtil.apply(blueStart, true);
        assertPose(expected.getX(), expected.getY(), expected.getRotation().getDegrees(), redStart);
    }

    /** Issue #177: the path library flipped red autos with its own field, whatever the real one was. */
    @Test
    void autosStartWhereAllianceFlipUtilSaysOnBothSidesWithEitherSymmetry() {
        HAL.initialize();
        DriverStationSim.setEnabled(true); // a disabled robot runs no mechanism commands
        AutoSetup.configureFlipping();
        List<Pose2d> resets = new ArrayList<>();
        BLineFollower follower =
                new BLineFollower(
                        new FollowPath.Builder(
                                DriveType.SWERVE,
                                new Mechanism() {},
                                () -> resets.isEmpty() ? Pose2d.ZERO : resets.getLast(),
                                resets::add,
                                ChassisVelocities::new,
                                velocities -> {},
                                new PIDController(1.0, 0.0, 0.0),
                                new PIDController(1.0, 0.0, 0.0),
                                new PIDController(1.0, 0.0, 0.0)));
        // One command for every case, as a robot keeps one: the side is read when it starts.
        Path path = BLinePaths.toFieldFrame(drawnPath());
        Command auto = follower.build(path).withPoseReset();
        Pose2d blueStart = path.getAuthoredStartPose().orElseThrow();
        try {
            for (AllianceFlipUtil.Symmetry symmetry : AllianceFlipUtil.Symmetry.values()) {
                AllianceFlipUtil.configure(16.0, 8.0, symmetry);
                for (AllianceStationID station :
                        List.of(AllianceStationID.BLUE_1, AllianceStationID.RED_1)) {
                    DriverStationSim.setAllianceStationId(station);
                    DriverStationSim.notifyNewData();
                    resets.clear();
                    Scheduler.getDefault().schedule(auto);
                    Scheduler.getDefault().run();
                    Scheduler.getDefault().cancel(auto);

                    boolean red = station == AllianceStationID.RED_1;
                    boolean mirrored = symmetry == AllianceFlipUtil.Symmetry.MIRRORED;
                    assertEquals(1, resets.size(), symmetry + " " + station);
                    assertPose(
                            red ? -7.0 : 7.0,
                            red && !mirrored ? -2.0 : 2.0,
                            red ? 0.0 : 180.0,
                            resets.getFirst());
                    Pose2d expected = AllianceFlipUtil.apply(blueStart, red);
                    assertPose(
                            expected.getX(),
                            expected.getY(),
                            expected.getRotation().getDegrees(),
                            resets.getFirst());
                }
            }
        } finally {
            TestScheduler.clear();
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
        }
    }
}
