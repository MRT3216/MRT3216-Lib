// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.DriverStationSim;

class AllianceFlipUtilTest {
    private static final double EPS = 1e-9;

    private AllianceStationID stationBefore;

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

    /** The robot's alliance, as the driver station reports it. */
    private static void setStation(AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
    }

    @BeforeEach
    void rememberTheStation() {
        assertTrue(HAL.initialize());
        stationBefore = DriverStationSim.getAllianceStationId();
    }

    @AfterEach
    void restoreTheStation() {
        setStation(stationBefore);
    }

    private static void assertPose3d(
            double x, double y, double z, double roll, double pitch, double yaw, Pose3d actual) {
        assertEquals(x, actual.getX(), EPS, "x");
        assertEquals(y, actual.getY(), EPS, "y");
        assertEquals(z, actual.getZ(), EPS, "z");
        assertEquals(roll, Math.toDegrees(actual.getRotation().getX()), 1e-6, "roll");
        assertEquals(pitch, Math.toDegrees(actual.getRotation().getY()), 1e-6, "pitch");
        assertEquals(yaw, Math.toDegrees(actual.getRotation().getZ()), 1e-6, "yaw");
    }

    private static Pose3d pose3d(double rollDegrees, double pitchDegrees, double yawDegrees) {
        return new Pose3d(
                1.0,
                2.0,
                0.7,
                new Rotation3d(
                        Math.toRadians(rollDegrees),
                        Math.toRadians(pitchDegrees),
                        Math.toRadians(yawDegrees)));
    }

    @Test
    void everythingFlipsForRedOnly() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
        Pose2d pose = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30));
        Translation3d point = new Translation3d(1.0, 2.0, 0.7);

        setStation(AllianceStationID.RED_2);
        assertTrue(AllianceFlipUtil.shouldFlip());
        assertEquals(15.0, AllianceFlipUtil.applyX(1.0), EPS);
        assertEquals(6.0, AllianceFlipUtil.applyY(2.0), EPS);
        assertEquals(new Translation2d(15.0, 6.0), AllianceFlipUtil.apply(pose.getTranslation()));
        assertEquals(-150.0, AllianceFlipUtil.apply(pose.getRotation()).getDegrees(), 1e-6);
        assertEquals(15.0, AllianceFlipUtil.apply(pose).getX(), EPS);
        assertEquals(6.0, AllianceFlipUtil.apply(pose).getY(), EPS);
        assertEquals(-150.0, AllianceFlipUtil.apply(pose).getRotation().getDegrees(), 1e-6);
        assertEquals(new Translation3d(15.0, 6.0, 0.7), AllianceFlipUtil.apply(point));

        // Without a driver station the alliance is not known: positions stay as written.
        for (AllianceStationID station : List.of(AllianceStationID.BLUE_2, AllianceStationID.UNKNOWN)) {
            setStation(station);
            assertFalse(AllianceFlipUtil.shouldFlip(), station.name());
            assertEquals(1.0, AllianceFlipUtil.applyX(1.0), station.name());
            assertEquals(2.0, AllianceFlipUtil.applyY(2.0), station.name());
            assertEquals(pose.getTranslation(), AllianceFlipUtil.apply(pose.getTranslation()));
            assertEquals(pose.getRotation(), AllianceFlipUtil.apply(pose.getRotation()));
            assertEquals(pose, AllianceFlipUtil.apply(pose));
            assertEquals(point, AllianceFlipUtil.apply(point));
            assertPose3d(1.0, 2.0, 0.7, 5.0, 20.0, 30.0, AllianceFlipUtil.apply(pose3d(5.0, 20.0, 30.0)));
        }
    }

    /** What a heading reset sets: red's drivers stand at the far wall and look the other way. */
    @Test
    void awayFromTheDriversIsTheOtherWayForRed() {
        Rotation2d[] headings = new Rotation2d[3];
        AllianceStationID[] stations = {
            AllianceStationID.BLUE_1, AllianceStationID.RED_3, AllianceStationID.UNKNOWN
        };
        for (int i = 0; i < stations.length; i++) {
            setStation(stations[i]);
            headings[i] = AllianceFlipUtil.awayFromDrivers();
        }
        assertEquals(FieldFrame.CURRENT.awayFromDrivers(Alliance.BLUE), headings[0]);
        assertEquals(FieldFrame.CURRENT.awayFromDrivers(Alliance.RED), headings[1]);
        assertEquals(headings[0], headings[2], "no driver station: as blue");
        assertEquals(180.0, Math.abs(headings[1].minus(headings[0]).getDegrees()), 1e-6);
    }

    /** Turning the field about the vertical changes only which way a pose faces, not its tilt. */
    @Test
    void aRotatedTiltedPoseKeepsItsTilt() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
        setStation(AllianceStationID.RED_1);
        assertPose3d(15.0, 6.0, 0.7, 5.0, 20.0, -150.0, AllianceFlipUtil.apply(pose3d(5.0, 20.0, 30.0)));
    }

    /** In a mirror a pose still points as far down, but leans to the other side. */
    @Test
    void aMirroredTiltedPoseLeansTheOtherWay() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.MIRRORED);
        setStation(AllianceStationID.RED_1);
        assertPose3d(15.0, 2.0, 0.7, -5.0, 20.0, 150.0, AllianceFlipUtil.apply(pose3d(5.0, 20.0, 30.0)));
    }
}
