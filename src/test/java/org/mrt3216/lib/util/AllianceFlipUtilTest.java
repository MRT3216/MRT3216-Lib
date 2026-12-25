// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class AllianceFlipUtilTest {
    private static final double EPS = 1e-9;

    @AfterEach
    void reset() {
        AllianceFlipUtil.configure(16.541, 8.069, AllianceFlipUtil.Symmetry.ROTATIONAL);
    }

    @Test
    void noFlipLeavesPoseAlone() {
        Pose2d pose = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30));
        assertEquals(pose, AllianceFlipUtil.apply(pose, false));
    }

    @Test
    void rotationalFlipMirrorsBothAxesAndTurnsAround() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
        Pose2d flipped = AllianceFlipUtil.apply(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30)), true);
        assertEquals(15.0, flipped.getX(), EPS);
        assertEquals(6.0, flipped.getY(), EPS);
        assertEquals(-150.0, flipped.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void mirroredFlipKeepsYAndReflectsHeading() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.MIRRORED);
        Pose2d flipped = AllianceFlipUtil.apply(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30)), true);
        assertEquals(15.0, flipped.getX(), EPS);
        assertEquals(2.0, flipped.getY(), EPS);
        assertEquals(150.0, flipped.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void flippingTwiceIsIdentity() {
        Pose2d pose = new Pose2d(3.3, 4.4, Rotation2d.fromDegrees(-70));
        Pose2d twice = AllianceFlipUtil.apply(AllianceFlipUtil.apply(pose, true), true);
        assertEquals(pose.getX(), twice.getX(), EPS);
        assertEquals(pose.getY(), twice.getY(), EPS);
        assertEquals(pose.getRotation().getDegrees(), twice.getRotation().getDegrees(), 1e-6);
    }

    /** Issue #177: PathPlanner flipped red autos about the 2026 field, whatever the real one was. */
    @Test
    void pathPlannerPutsRedAutosWhereWeDoOnAnyField() {
        Pose2d blueStart = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30));
        for (double[] field : new double[][] {{17.2, 8.4}, {15.0, 7.5}}) {
            for (AllianceFlipUtil.Symmetry symmetry : AllianceFlipUtil.Symmetry.values()) {
                AllianceFlipUtil.configure(field[0], field[1], symmetry);
                PathPlannerPath path = pathFrom(blueStart);
                Pose2d blue = path.getStartingHolonomicPose().orElseThrow();
                assertSamePose(blueStart, blue);
                Pose2d red = path.flipPath().getStartingHolonomicPose().orElseThrow();
                assertSamePose(AllianceFlipUtil.apply(blueStart, true), red);
                assertEquals(field[0] - 1.0, red.getX(), EPS);
                boolean mirrored = symmetry == AllianceFlipUtil.Symmetry.MIRRORED;
                assertEquals(mirrored ? 2.0 : field[1] - 2.0, red.getY(), EPS);
            }
        }
    }

    private static PathPlannerPath pathFrom(Pose2d start) {
        return new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(
                        new Pose2d(start.getTranslation(), Rotation2d.ZERO),
                        new Pose2d(3.0, 2.5, Rotation2d.ZERO)),
                new PathConstraints(3.0, 3.0, 6.0, 6.0),
                new IdealStartingState(0.0, start.getRotation()),
                new GoalEndState(0.0, Rotation2d.ZERO));
    }

    private static void assertSamePose(Pose2d expected, Pose2d actual) {
        assertEquals(expected.getX(), actual.getX(), 1e-6);
        assertEquals(expected.getY(), actual.getY(), 1e-6);
        assertEquals(expected.getRotation().getDegrees(), actual.getRotation().getDegrees(), 1e-6);
    }
}
