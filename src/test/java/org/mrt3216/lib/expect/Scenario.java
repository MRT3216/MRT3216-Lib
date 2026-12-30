// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.expect;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.expect.SimMatch.AUTO_END;
import static org.mrt3216.lib.expect.SimMatch.AUTO_START;
import static org.mrt3216.lib.expect.SimMatch.away;
import static org.mrt3216.lib.expect.SimMatch.forAlliance;
import static org.mrt3216.lib.expect.SimMatch.offBy;
import static org.mrt3216.lib.expect.SimMatch.sameShapeFrom;
import static org.wpilib.hardware.hal.AllianceStationID.BLUE_1;
import static org.wpilib.hardware.hal.AllianceStationID.RED_1;

import java.util.function.Consumer;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

/** What a driver expects, one match each. Every one runs on blue and on red unless it says why not. */
enum Scenario {
    // Stick away from the driver moves the robot away

    /** Blue only: with no auto nothing tells a red robot its heading before the driver does. */
    STICK_WITH_NO_AUTO_BLUE(() -> stickWithNoAuto(BLUE_1)),
    STICK_AFTER_AN_AUTO_BLUE(() -> stickAfterAnAuto(BLUE_1)),
    STICK_AFTER_AN_AUTO_RED(() -> stickAfterAnAuto(RED_1)),
    STICK_AFTER_A_RESTART_BLUE(() -> stickAfterARestart(BLUE_1)),
    STICK_AFTER_A_RESTART_RED(() -> stickAfterARestart(RED_1)),

    // Where an auto ends

    AUTO_PLACED_RIGHT_BLUE(() -> autoEndsOnTarget(BLUE_1, 0.0, 0.0)),
    AUTO_PLACED_RIGHT_RED(() -> autoEndsOnTarget(RED_1, 0.0, 0.0)),
    AUTO_PLACED_HALF_A_METER_ASIDE_BLUE(() -> autoEndsOnTarget(BLUE_1, 0.0, 0.5)),
    AUTO_PLACED_HALF_A_METER_ASIDE_RED(() -> autoEndsOnTarget(RED_1, 0.0, 0.5)),
    AUTO_PLACED_HALF_A_METER_AHEAD_BLUE(() -> autoEndsOnTarget(BLUE_1, 0.5, 0.0)),
    AUTO_PLACED_HALF_A_METER_AHEAD_RED(() -> autoEndsOnTarget(RED_1, 0.5, 0.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_0_BLUE(() -> autoWithoutTags(BLUE_1, 0.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_0_RED(() -> autoWithoutTags(RED_1, 0.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_45_BLUE(() -> autoWithoutTags(BLUE_1, 45.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_45_RED(() -> autoWithoutTags(RED_1, 45.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_90_BLUE(() -> autoWithoutTags(BLUE_1, 90.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_90_RED(() -> autoWithoutTags(RED_1, 90.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_180_BLUE(() -> autoWithoutTags(BLUE_1, 180.0)),
    AUTO_WITHOUT_TAGS_PLACED_AT_180_RED(() -> autoWithoutTags(RED_1, 180.0)),

    // Controls during auto

    STICKS_WHILE_THE_AUTO_DRIVES_BLUE(() -> sticksWhileTheAutoDrives(BLUE_1)),
    STICKS_WHILE_THE_AUTO_DRIVES_RED(() -> sticksWhileTheAutoDrives(RED_1)),

    // A hit, and cameras lost

    HIT_HALF_A_METER_WITH_TAGS_BLUE(() -> hitWithTags(BLUE_1, 0.5, 0.0)),
    HIT_HALF_A_METER_WITH_TAGS_RED(() -> hitWithTags(RED_1, 0.5, 0.0)),
    HIT_AND_TURNED_WITH_TAGS_BLUE(() -> hitWithTags(BLUE_1, 0.3, 40.0)),
    HIT_AND_TURNED_WITH_TAGS_RED(() -> hitWithTags(RED_1, 0.3, 40.0)),
    HIT_HALF_A_METER_WITHOUT_TAGS_BLUE(() -> hitWithoutTags(BLUE_1, 0.5, 0.0)),
    HIT_HALF_A_METER_WITHOUT_TAGS_RED(() -> hitWithoutTags(RED_1, 0.5, 0.0)),
    HIT_AND_TURNED_WITHOUT_TAGS_BLUE(() -> hitWithoutTags(BLUE_1, 0.3, 40.0)),
    HIT_AND_TURNED_WITHOUT_TAGS_RED(() -> hitWithoutTags(RED_1, 0.3, 40.0)),
    CAMERAS_LOST_AND_BACK_BLUE(() -> camerasLostAndBack(BLUE_1)),
    CAMERAS_LOST_AND_BACK_RED(() -> camerasLostAndBack(RED_1)),

    // Gyro, motor or controller lost and back

    GYRO_LOST_AND_BACK_BLUE(() -> gyroLostAndBack(BLUE_1)),
    GYRO_LOST_AND_BACK_RED(() -> gyroLostAndBack(RED_1)),
    DRIVE_MOTOR_LOST_AND_BACK_BLUE(() -> driveMotorLostAndBack(BLUE_1)),
    DRIVE_MOTOR_LOST_AND_BACK_RED(() -> driveMotorLostAndBack(RED_1)),
    CONTROLLER_LOST_AND_BACK_BLUE(() -> controllerLostAndBack(BLUE_1)),
    CONTROLLER_LOST_AND_BACK_RED(() -> controllerLostAndBack(RED_1));

    final SeparateJvm.Check check;

    Scenario(SeparateJvm.Check check) {
        this.check = check;
    }

    private static void stickWithNoAuto(AllianceStationID station) {
        SimMatch match = SimMatch.start(station, false, new Pose2d(3.0, 3.0, away(station)));
        match.run(1.0);
        match.auto();
        match.run(1.0);
        match.teleop();
        match.run(0.2);
        match.assertStickAwayMovesAway(away(station));
    }

    private static void stickAfterAnAuto(AllianceStationID station) {
        SimMatch match = autoFrom(station, forAlliance(AUTO_START, station));
        match.teleop();
        match.run(0.2);
        match.assertStickAwayMovesAway(away(station));
    }

    private static void stickAfterARestart(AllianceStationID station) {
        // Turned well off both walls: the new code's heading of 0 is wrong on either alliance.
        Pose2d stands = offBy(new Pose2d(4.0, 4.0, away(station)), 0.0, 0.0, 70.0);
        SimMatch match = SimMatch.restartInTeleop(station, stands);
        match.run(3.0);
        match.assertStickAwayMovesAway(away(station));
    }

    /** Disabled for a second at {@code placed}, then the whole auto period. */
    private static SimMatch autoFrom(AllianceStationID station, Pose2d placed) {
        return autoFrom(station, placed, match -> {});
    }

    private static SimMatch autoFrom(
            AllianceStationID station, Pose2d placed, Consumer<SimMatch> before) {
        SimMatch match = SimMatch.start(station, true, placed);
        before.accept(match);
        match.run(1.0);
        match.auto();
        match.run(5.0);
        return match;
    }

    private static void autoEndsOnTarget(AllianceStationID station, double ahead, double aside) {
        Pose2d placed = offBy(forAlliance(AUTO_START, station), ahead, aside, 0.0);
        SimMatch match = autoFrom(station, placed);
        assertOnTarget(station, match);
    }

    /** With nothing to see the robot drives the auto's shape from where it was put, as it does today. */
    private static void autoWithoutTags(AllianceStationID station, double degrees) {
        Pose2d placed = offBy(forAlliance(AUTO_START, station), 0.0, 0.5, degrees);
        SimMatch match = autoFrom(station, placed, m -> m.robot.camera.tags = false);
        assertAt(sameShapeFrom(placed), match.truth(), 0.1);
    }

    private static void sticksWhileTheAutoDrives(AllianceStationID station) {
        SimMatch match = SimMatch.start(station, true, forAlliance(AUTO_START, station));
        match.run(1.0);
        match.auto();
        match.run(0.5);
        match.stick(1.0);
        DriverStationSim.setJoystickAxis(0, 0, 1.0);
        DriverStationSim.setJoystickAxis(0, 2, 1.0);
        DriverStationSim.notifyNewData();
        match.run(1.0);
        match.stick(0.0);
        DriverStationSim.setJoystickAxis(0, 0, 0.0);
        DriverStationSim.setJoystickAxis(0, 2, 0.0);
        DriverStationSim.notifyNewData();
        match.run(3.5);
        assertOnTarget(station, match);
    }

    /** A robot that has driven its auto, so it knows its heading, now in teleop. */
    private static SimMatch inTeleop(AllianceStationID station) {
        SimMatch match = autoFrom(station, forAlliance(AUTO_START, station));
        match.teleop();
        match.run(0.2);
        return match;
    }

    private static void hitWithTags(AllianceStationID station, double meters, double degrees) {
        SimMatch match = inTeleop(station);
        match.hit(meters, degrees);
        match.run(2.0);
        assertAt(match.truth(), match.estimate(), 0.1);
        assertHeading(match, 3.0);
        match.assertStickAwayMovesAway(away(station));
    }

    private static void hitWithoutTags(AllianceStationID station, double meters, double degrees) {
        SimMatch match = inTeleop(station);
        match.robot.camera.tags = false;
        match.hit(meters, degrees);
        match.run(2.0);
        // The gyro saw the turn: the driver's controls are still right. The position cannot be.
        assertHeading(match, 3.0);
        match.assertStickAwayMovesAway(away(station));
    }

    private static void camerasLostAndBack(AllianceStationID station) {
        SimMatch match = inTeleop(station);
        match.robot.camera.lost = true;
        match.run(0.5);
        match.hit(0.5, 0.0);
        match.assertStickAwayMovesAway(away(station));
        double off = match.truth().getTranslation().getDistance(match.estimate().getTranslation());
        assertTrue(off > 0.4, "the hit must show while the cameras are gone: " + off);
        match.robot.camera.lost = false;
        match.run(2.0);
        assertAt(match.truth(), match.estimate(), 0.1);
    }

    private static void gyroLostAndBack(AllianceStationID station) {
        SimMatch match = inTeleop(station);
        match.robot.camera.tags = false;
        match.robot.gyro.lost = true;
        match.run(0.5);
        match.assertStickAwayMovesAway(away(station));
        match.robot.gyro.lost = false;
        match.run(1.0);
        assertHeading(match, 3.0);
        match.assertStickAwayMovesAway(away(station));
    }

    private static void driveMotorLostAndBack(AllianceStationID station) {
        SimMatch match = inTeleop(station);
        match.stick(0.6);
        match.run(0.5);
        match.robot.frontLeft.driveLost = true;
        match.run(0.5);
        match.stick(0.0);
        match.run(1.0);
        // The dead motor's last speed does not go on counting, so the robot reads as standing.
        var measured = match.robot.drive.getChassisVelocities();
        assertEquals(0.0, Math.hypot(measured.vx, measured.vy), 0.05);
        assertEquals(0.0, measured.omega, 0.05);
        match.robot.frontLeft.driveLost = false;
        match.run(1.0);
        match.assertStickAwayMovesAway(away(station));
    }

    private static void controllerLostAndBack(AllianceStationID station) {
        SimMatch match = inTeleop(station);
        match.stick(0.6);
        match.run(0.5);
        DriverStationSim.setJoystickAxesMaximumIndex(0, 0);
        DriverStationSim.notifyNewData();
        match.run(0.5);
        Pose2d stopped = match.truth();
        match.run(0.5);
        assertAt(stopped, match.truth(), 0.02);
        DriverStationSim.setJoystickAxesMaximumIndex(0, 6);
        match.stick(0.0);
        match.run(0.2);
        match.assertStickAwayMovesAway(away(station));
    }

    /** The auto's end, both where the robot is and the way it faces. */
    private static void assertOnTarget(AllianceStationID station, SimMatch match) {
        Pose2d target = forAlliance(AUTO_END, station);
        assertAt(target, match.truth(), 0.1);
        double turned = match.truth().getRotation().minus(target.getRotation()).getDegrees();
        assertEquals(0.0, turned, 3.0, "the auto ended turned " + turned + " degrees off");
    }

    private static void assertAt(Pose2d expected, Pose2d actual, double meters) {
        double off = expected.getTranslation().getDistance(actual.getTranslation());
        assertTrue(off <= meters, () -> off + " m off: expected " + expected + " but was " + actual);
    }

    private static void assertHeading(SimMatch match, double degrees) {
        double off = match.estimate().getRotation().minus(match.truth().getRotation()).getDegrees();
        assertEquals(0.0, off, degrees, "heading off by " + off + " degrees");
    }
}
