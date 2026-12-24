// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;

import bline.field.FlippingUtil;
import bline.path.Path;
import bline.path.Path.DefaultGlobalConstraints;
import bline.path.Path.PathConstraints;
import bline.path.Path.RotationTarget;
import bline.path.Path.TranslationTarget;
import bline.path.Path.Waypoint;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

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
}
