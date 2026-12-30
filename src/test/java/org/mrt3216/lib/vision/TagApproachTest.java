// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.vision.TagTestFields.OFFICIAL_FIELD;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;

class TagApproachTest {
    private static final double EPS = 1e-9;
    private static final double SIZE = 0.84;

    private static Field field(FieldTag... tags) {
        return new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", List.of(tags));
    }

    private static Optional<Pose2d> target(Field field, Pose2d robot) {
        return TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, SIZE, SIZE);
    }

    @Test
    void choosesNearestTagAndFacesItFromOneMeterAway() {
        Field field = field(
                // Both face the robot (tag 1 looks toward -X), so only distance decides.
                new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI))),
                new FieldTag(2, new Pose3d(3.0, 4.0, 0.5, Rotation3d.ZERO)));
        Pose2d target = target(field, new Pose2d(5.0, 4.0, Rotation2d.ZERO)).orElseThrow();
        assertEquals(4.0, target.getX(), EPS);
        assertEquals(4.0, target.getY(), EPS);
        assertEquals(0.0, target.getRotation().minus(Rotation2d.PI).getRadians(), EPS);
    }

    @Test
    void returnsNoTargetWhenNoTagIsInRange() {
        // The tag looks toward the robot (-X), so only the 4 m range rules it out.
        Field field = field(new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI))));
        assertTrue(target(field, Pose2d.ZERO).isEmpty());
        assertTrue(target(field(), Pose2d.ZERO).isEmpty());
    }

    @Test
    void returnsNoTargetWhenApproachWouldLeaveField() {
        Field field = field(new FieldTag(1, new Pose3d(15.5, 4.0, 0.5, Rotation3d.ZERO)));
        assertTrue(target(field, new Pose2d(15.8, 4.0, Rotation2d.ZERO)).isEmpty());
    }

    @Test
    void returnsNoTargetWhenTheBumpersWouldCrossTheBoundary() {
        // The robot's center (15.95, 4) is on the 16 m field, but its back bumper would be at 16.37.
        Field field = field(new FieldTag(1, new Pose3d(14.95, 4.0, 0.5, Rotation3d.ZERO)));
        assertTrue(target(field, new Pose2d(15.3, 4.0, Rotation2d.ZERO)).isEmpty());

        // With room for the whole footprint (back bumper at 15.92) the target is accepted.
        Field roomy = field(new FieldTag(1, new Pose3d(14.5, 4.0, 0.5, Rotation3d.ZERO)));
        Pose2d roomyTarget = target(roomy, new Pose2d(15.3, 4.0, Rotation2d.ZERO)).orElseThrow();
        assertEquals(15.5, roomyTarget.getX(), EPS);
    }

    @Test
    void footprintCheckUsesTheTargetHeading() {
        Field field = field();
        // 0.5 m from the side wall: fits facing along the wall (half width 0.42), not across it.
        assertTrue(TagApproach.footprintInsideField(
                field, new Pose2d(8.0, 0.5, Rotation2d.ZERO), 1.2, 0.84));
        assertFalse(TagApproach.footprintInsideField(
                field, new Pose2d(8.0, 0.5, Rotation2d.fromDegrees(90.0)), 1.2, 0.84));
    }

    @Test
    void footprintCheckHandlesDiagonalCorners() {
        // A 1.2 x 0.84 robot at 45 degrees reaches (1.2 + 0.84) / 2 / sqrt(2) = 0.721 m sideways:
        // it fits 0.75 m from the wall but not 0.70 m.
        Field field = field();
        Rotation2d diagonal = Rotation2d.fromDegrees(45.0);
        assertTrue(TagApproach.footprintInsideField(field, new Pose2d(8.0, 0.75, diagonal), 1.2, 0.84));
        assertFalse(TagApproach.footprintInsideField(field, new Pose2d(8.0, 0.70, diagonal), 1.2, 0.84));
    }

    @Test
    void invalidSettingsNeverProduceATarget() {
        Field field = field(new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, Rotation3d.ZERO)));
        Pose2d robot = new Pose2d(9.0, 4.0, Rotation2d.ZERO);
        double nan = Double.NaN;
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, SIZE, SIZE).isPresent());
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, robot, nan, 1.0, SIZE, SIZE).isEmpty());
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, nan, SIZE, SIZE).isEmpty());
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, -1.0, SIZE, SIZE).isEmpty());
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, 0.0, SIZE).isEmpty());
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, SIZE, nan).isEmpty());
    }

    // X-button binding, run through the command scheduler the way RobotContainer binds it.

    private static final TagMap PRACTICE =
            TagMap.load(
                    "practice-example.json",
                    Path.of("src/test/resources"),
                    OFFICIAL_FIELD,
                    "official");

    private static final class FakeDrive extends SubsystemBase {}

    private final AtomicBoolean xHeld = new AtomicBoolean(false);
    private final AtomicBoolean fms = new AtomicBoolean(false);
    private final AtomicInteger targetCalls = new AtomicInteger();
    private final AtomicReference<Optional<Pose2d>> nextTarget = new AtomicReference<>(Optional.empty());
    private final List<Pose2d> driveTargets = new ArrayList<>();
    private FakeDrive drive;
    private Command teleop;

    private CommandScheduler bind() {
        assertTrue(HAL.initialize());
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler scheduler = CommandScheduler.getInstance();
        drive = new FakeDrive();
        teleop = Commands.idle(drive).ignoringDisable(true);
        drive.setDefaultCommand(teleop);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        interlock
                .guard(new Trigger(xHeld::get))
                .whileTrue(
                        TagApproach.latchedApproach(
                                () -> {
                                    targetCalls.incrementAndGet();
                                    return nextTarget.get();
                                },
                                target ->
                                        Commands.run(() -> driveTargets.add(target), drive)
                                                .ignoringDisable(true)));
        scheduler.run();
        assertTrue(teleop.isScheduled(), "teleop drive runs by default");
        return scheduler;
    }

    /** Other test classes share this JVM's scheduler: start from an empty one. */
    @BeforeEach
    void freshScheduler() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        CommandScheduler.getInstance().getActiveButtonLoop().clear();
    }

    @AfterEach
    void clearScheduler() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getActiveButtonLoop().clear();
        if (drive != null) {
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    @Test
    void noValidTargetLeavesTheTeleopDriveRunning() {
        CommandScheduler scheduler = bind();
        xHeld.set(true);
        scheduler.run();
        scheduler.run();
        assertEquals(1, targetCalls.get());
        assertTrue(teleop.isScheduled(), "X with no tag in range does not take the drive");
        assertTrue(driveTargets.isEmpty());
    }

    @Test
    void heldXDrivesToTheTargetChosenAtThePressThenReleasesTheDrive() {
        CommandScheduler scheduler = bind();
        Pose2d first = new Pose2d(4.0, 4.0, Rotation2d.PI);
        nextTarget.set(Optional.of(first));
        xHeld.set(true);
        scheduler.run();
        nextTarget.set(Optional.of(new Pose2d(9.0, 2.0, Rotation2d.ZERO)));
        for (int i = 0; i < 5; i++) {
            scheduler.run();
        }
        assertEquals(1, targetCalls.get(), "the target is chosen once per press");
        assertFalse(teleop.isScheduled(), "the approach has the drive");
        assertFalse(driveTargets.isEmpty());
        assertTrue(driveTargets.stream().allMatch(first::equals), "the target stays fixed while held");

        xHeld.set(false);
        scheduler.run();
        scheduler.run();
        assertTrue(teleop.isScheduled(), "releasing X gives the drive back to teleop");
        int afterRelease = driveTargets.size();
        scheduler.run();
        assertEquals(afterRelease, driveTargets.size(), "the approach stopped");
    }

    @Test
    void aSecondPressChoosesAFreshTargetExactlyOnce() {
        CommandScheduler scheduler = bind();
        Pose2d first = new Pose2d(4.0, 4.0, Rotation2d.PI);
        Pose2d second = new Pose2d(9.0, 2.0, Rotation2d.ZERO);
        nextTarget.set(Optional.of(first));
        xHeld.set(true);
        scheduler.run();
        scheduler.run();
        xHeld.set(false);
        scheduler.run();
        scheduler.run();
        nextTarget.set(Optional.of(second));
        xHeld.set(true);
        for (int i = 0; i < 4; i++) {
            scheduler.run();
        }
        assertEquals(2, targetCalls.get(), "one choice per press");
        assertEquals(second, driveTargets.get(driveTargets.size() - 1));
    }

    @Test
    void trippingTheTagMapInterlockCancelsAHeldApproach() {
        assertTrue(PRACTICE.practice(), () -> PRACTICE.loadError().orElse(""));
        CommandScheduler scheduler = bind();
        nextTarget.set(Optional.of(new Pose2d(4.0, 4.0, Rotation2d.PI)));
        xHeld.set(true);
        scheduler.run();
        scheduler.run();
        assertFalse(teleop.isScheduled());

        fms.set(true);
        scheduler.run();
        scheduler.run();
        assertTrue(teleop.isScheduled(), "the interlock cancels the approach while X is held");
        int afterTrip = driveTargets.size();
        scheduler.run();
        assertEquals(afterTrip, driveTargets.size());
    }

    @Test
    void everySizeAndDistanceMustBeARealNumberInItsRange() {
        Field field = field(new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, Rotation3d.ZERO)));
        Pose2d robot = new Pose2d(9.0, 4.0, Rotation2d.ZERO);
        double infinite = Double.POSITIVE_INFINITY;
        double[][] good = {{4.0, 1.0, SIZE, SIZE}, {infinite, 1.0, SIZE, SIZE}, {4.0, 0.0, SIZE, SIZE}};
        double[][] bad = {
            {-1.0, 1.0, SIZE, SIZE},
            {4.0, -0.5, SIZE, SIZE},
            {4.0, infinite, SIZE, SIZE},
            {4.0, 1.0, 0.0, SIZE},
            {4.0, 1.0, -SIZE, SIZE},
            {4.0, 1.0, infinite, SIZE},
            {4.0, 1.0, Double.NaN, SIZE},
            {4.0, 1.0, SIZE, 0.0},
            {4.0, 1.0, SIZE, -SIZE},
            {4.0, 1.0, SIZE, infinite}
        };
        for (double[] s : good) {
            assertTrue(
                    TagApproach.poseInFrontOfNearestTag(field, robot, s[0], s[1], s[2], s[3]).isPresent(),
                    Arrays.toString(s));
        }
        for (double[] s : bad) {
            assertTrue(
                    TagApproach.poseInFrontOfNearestTag(field, robot, s[0], s[1], s[2], s[3]).isEmpty(),
                    Arrays.toString(s));
        }
    }

    @Test
    void theRangeIncludesTheLimitAndZeroFindsNothing() {
        Field field = field(new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, Rotation3d.ZERO)));
        assertTrue(target(field, new Pose2d(12.0, 4.0, Rotation2d.ZERO)).isPresent(), "4 m away");
        assertTrue(target(field, new Pose2d(12.01, 4.0, Rotation2d.ZERO)).isEmpty());
        Pose2d closeToTheTag = new Pose2d(8.01, 4.0, Rotation2d.ZERO);
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, closeToTheTag, 0.0, 1.0, SIZE, SIZE).isEmpty());
    }

    @Test
    void theNearestTagWinsWhereverItIsInTheListAndTheFirstOfTwoEquals() {
        Rotation3d towardMinusX = new Rotation3d(0.0, 0.0, Math.PI);
        FieldTag near = new FieldTag(1, new Pose3d(6.0, 4.0, 0.5, towardMinusX));
        FieldTag far = new FieldTag(2, new Pose3d(8.0, 4.0, 0.5, towardMinusX));
        FieldTag opposite = new FieldTag(3, new Pose3d(4.0, 4.0, 0.5, Rotation3d.ZERO));
        Pose2d robot = new Pose2d(5.0, 4.0, Rotation2d.ZERO);
        for (Field field : List.of(field(near, far), field(far, near), field(near, opposite))) {
            assertEquals(5.0, target(field, robot).orElseThrow().getX(), EPS);
        }
        // 1 m from both of these, and in front of each is the same spot: the heading tells which one won.
        assertEquals(0.0, target(field(near, opposite), robot).orElseThrow().getRotation().getDegrees(), 1e-6);
        assertEquals(
                180.0,
                Math.abs(target(field(opposite, near), robot).orElseThrow().getRotation().getDegrees()),
                1e-6);
        // Level with the robot along the field, but across it.
        FieldTag across =
                new FieldTag(4, new Pose3d(5.0, 1.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI / 2.0)));
        assertEquals(5.0, target(field(across, near), robot).orElseThrow().getX(), EPS);
    }

    /** The spot in front of a tag seen from behind is on the far side of the field element. */
    @Test
    void aTagTheRobotIsBehindIsSkippedForOneThatFacesIt() {
        FieldTag facingAway = new FieldTag(1, new Pose3d(6.0, 3.0, 0.5, Rotation3d.ZERO));
        Pose2d robot = new Pose2d(5.0, 3.0, Rotation2d.ZERO);
        assertTrue(target(field(facingAway), robot).isEmpty());

        // Farther away and off to the side, but it faces the robot, with nothing in between.
        FieldTag facingRobot =
                new FieldTag(2, new Pose3d(7.0, 5.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI)));
        Pose2d target = target(field(facingAway, facingRobot), robot).orElseThrow();
        assertEquals(6.0, target.getX(), EPS);
        assertEquals(5.0, target.getY(), EPS);
        assertEquals(0.0, target.getRotation().getRadians(), EPS);
    }

    /** The drive is a straight line, so a tag seen from behind can stand in the way of another one. */
    @Test
    void noTargetWhenTheDriveThereHitsATagSeenFromBehind() {
        Pose2d robot = new Pose2d(3.0, 3.0, Rotation2d.ZERO);
        FieldTag facingRobot =
                new FieldTag(2, new Pose3d(6.5, 3.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI)));
        assertEquals(5.5, target(field(facingRobot), robot).orElseThrow().getX(), EPS);
        // It does not turn, so its outline is what passes: 0.42 m to each side and ahead of the end. The last
        // two are under a corner there.
        for (double[] inTheWay :
                new double[][] {{4.5, 3.0}, {4.5, 3.41}, {4.5, 2.59}, {5.91, 3.0}, {5.85, 3.35}, {5.91, 2.59}}) {
            Field field = field(facingAway(inTheWay[0], inTheWay[1]), facingRobot);
            assertTrue(target(field, robot).isEmpty(), "tag at " + inTheWay[0] + ", " + inTheWay[1]);
        }
        for (double[] beside : new double[][] {{4.5, 3.43}, {4.5, 2.57}, {4.5, 3.59}, {5.93, 3.0}, {5.93, 3.41}, {5.51, 3.43}}) {
            Field field = field(facingAway(beside[0], beside[1]), facingRobot);
            assertTrue(target(field, robot).isPresent(), "tag at " + beside[0] + ", " + beside[1]);
        }
    }

    /** Beside the path the width decides, ahead of the end the length. */
    @Test
    void theRobotsLengthAndWidthDecideWhatIsInTheWay() {
        assertTrue(reaches(4.5, 3.44, 0.7, 0.9), "0.45 m to the side");
        assertFalse(reaches(4.5, 3.44, 0.9, 0.7), "0.35 m to the side");
        assertTrue(reaches(4.5, 3.34, 0.9, 0.7));
        assertFalse(reaches(4.5, 3.46, 0.7, 0.9));
        assertTrue(reaches(5.94, 3.34, 0.9, 0.7), "at the target, under the front left corner");
        assertFalse(reaches(5.94, 3.34, 0.7, 0.9), "0.35 m ahead of the center, so short of the tag");
        assertTrue(reaches(5.84, 3.44, 0.7, 0.9));
        assertFalse(reaches(5.84, 3.44, 0.9, 0.7));
    }

    /** Whether a tag seen from behind at this spot takes away the target at (5.5, 3), heading zero. */
    private static boolean reaches(double x, double y, double length, double width) {
        Field field =
                field(
                        facingAway(x, y),
                        new FieldTag(2, new Pose3d(6.5, 3.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI))));
        Pose2d robot = new Pose2d(3.0, 3.0, Rotation2d.ZERO);
        return TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, length, width).isEmpty();
    }

    /** A robot beside a tag may drive away from it. */
    @Test
    void aTagItOnlyDrivesAwayFromIsNotInTheWay() {
        assertFalse(reaches(3.0, 3.5, 0.84, 0.84), "level with the start, beside it");
        assertTrue(reaches(3.0, 3.4, 0.84, 0.84), "under its side where it starts");
    }

    /** Driving at an angle, the outline covers spots near the ends that it covers at neither end. */
    @Test
    void aDiagonalDriveChecksTheOutlineTheWholeWay() {
        Rotation3d towardMinusX = new Rotation3d(0.0, 0.0, Math.PI);
        // Ends at (5.5, 3). The front right corner passes over the first tag just before that.
        Pose2d below = new Pose2d(3.0, 2.0, Rotation2d.ZERO);
        FieldTag ahead = new FieldTag(2, new Pose3d(6.5, 3.0, 0.5, towardMinusX));
        assertTrue(target(field(facingAway(5.8, 2.55), ahead), below).isEmpty());
        assertTrue(target(field(facingAway(5.91, 2.57), ahead), below).isPresent(), "just past the corner");
        // Ends at (5.5, 4). The back left corner passes over the first tag just after the start.
        Pose2d start = new Pose2d(3.0, 3.0, Rotation2d.ZERO);
        FieldTag higher = new FieldTag(2, new Pose3d(6.5, 4.0, 0.5, towardMinusX));
        FieldTag behindIt = new FieldTag(1, new Pose3d(2.7, 3.45, 0.5, towardMinusX));
        FieldTag clearOfIt = new FieldTag(1, new Pose3d(2.57, 3.45, 0.5, towardMinusX));
        assertTrue(target(field(behindIt, higher), start).isEmpty());
        assertTrue(target(field(clearOfIt, higher), start).isPresent(), "behind the back bumper");
    }

    /** A corner counts only as far as the robot's turn takes it. */
    @Test
    void turningOnTheWayBringsTheCornersOut() {
        FieldTag facingRobot =
                new FieldTag(2, new Pose3d(6.5, 3.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI)));
        Field field = field(facingAway(4.5, 3.59), facingRobot);
        assertTrue(target(field, new Pose2d(3.0, 3.0, Rotation2d.ZERO)).isPresent(), "17 cm clear");
        assertTrue(target(field, new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(90.0))).isEmpty());
    }

    /** The nearest tag that faces the robot is skipped here, and the next one's spot is on a third. */
    @Test
    void aTagThatFacesTheRobotIsNotDrivenOnto() {
        Rotation3d plusX = Rotation3d.ZERO;
        Rotation3d minusX = new Rotation3d(0.0, 0.0, Math.PI);
        FieldTag behind = new FieldTag(1, new Pose3d(5.1, 3.9, 0.5, plusX));
        FieldTag chosen = new FieldTag(2, new Pose3d(5.1, 4.0, 0.5, minusX));
        Pose2d robot = new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(180.0));
        FieldTag third = new FieldTag(3, new Pose3d(4.0, 4.15, 0.5, plusX));
        assertTrue(target(field(behind, chosen, third), robot).isEmpty());
    }

    /** Two tags on one face: bumpers against the face touch the neighbor, which is no reason to refuse. */
    @Test
    void theNeighborOnTheChosenFaceMayBeTouched() {
        Rotation3d minusX = new Rotation3d(0.0, 0.0, Math.PI);
        Field field =
                field(
                        new FieldTag(1, new Pose3d(6.0, 3.0, 0.5, minusX)),
                        new FieldTag(2, new Pose3d(6.0, 3.36, 0.5, minusX)));
        Pose2d robot = new Pose2d(4.0, 3.0, Rotation2d.ZERO);
        assertTrue(
                TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, SIZE / 2.0, SIZE, SIZE).isPresent());
    }

    /** Where it starts, the way the robot is turned decides what its corners are over. */
    @Test
    void theHeadingItStartsWithCountsToo() {
        FieldTag facingRobot =
                new FieldTag(2, new Pose3d(6.5, 3.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI)));
        Field field = field(facingAway(3.0, 3.5), facingRobot);
        assertTrue(target(field, new Pose2d(3.0, 3.0, Rotation2d.ZERO)).isPresent());
        assertTrue(target(field, new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(45.0))).isEmpty());
    }

    /** Hardly moving but turning, a corner swings past what is beside the robot. */
    @Test
    void aCornerThatSwingsOverATagWhileTurningCounts() {
        // The target is (5, 3), facing the tag at (4, 3). The other tag is behind the robot there.
        assertTrue(swingsOver(5.5, 3.0, 90.0), "a corner is 0.594 m from the center");
        assertTrue(swingsOver(5.5, 3.0, -90.0), "the other way round");
        assertTrue(swingsOver(5.59, 3.01, 90.0));
        assertFalse(swingsOver(5.61, 3.01, 90.0), "farther than a corner");
        assertFalse(swingsOver(5.5, 3.01, 180.0), "it does not turn");
        assertFalse(swingsOver(5.5, 3.01, 170.0), "no corner comes that far");
        assertTrue(swingsOver(5.452, 3.379, 170.0), "between where a corner starts and where it ends");
        assertFalse(swingsOver(5.452, 3.379, 190.0), "that corner swings away from it");
        assertTrue(swingsOver(5.452, 3.379, 5.0), "about half a turn may go either way round");
    }

    /** Whether a tag seen from behind takes away a target 5 cm away, for this heading at the start. */
    private static boolean swingsOver(double x, double y, double startDegrees) {
        Field field = field(new FieldTag(2, new Pose3d(4.0, 3.0, 0.5, Rotation3d.ZERO)), facingAway(x, y));
        return target(field, new Pose2d(5.0, 2.95, Rotation2d.fromDegrees(startDegrees))).isEmpty();
    }

    /** A bumper that just touches the tag hits it, whatever rounding makes of the numbers. */
    @Test
    void touchingATagCountsAsHittingIt() {
        assertTrue(reaches(6.0, 3.0, 1.0, 1.0), "the front bumper stops on the tag");
        assertTrue(reaches(5.5, 3.5, 1.0, 1.0), "the left bumper stops on the tag");
        assertFalse(reaches(6.001, 3.0, 1.0, 1.0));
        assertFalse(reaches(5.501, 3.501, 1.0, 1.0));
    }

    /** The robot already stands where it would drive to. */
    @Test
    void aDriveOfNoLengthIsCheckedToo() {
        FieldTag facingRobot =
                new FieldTag(2, new Pose3d(6.0, 3.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI)));
        Pose2d there = new Pose2d(5.0, 3.0, Rotation2d.ZERO);
        assertTrue(target(field(facingRobot, facingAway(5.5, 3.0)), there).isPresent());
        assertTrue(target(field(facingRobot, facingAway(5.3, 3.0)), there).isEmpty());
    }

    /** From some spots the nearest tag that faces the robot is across a field element. */
    @Test
    void onRealFieldsNoDriveGoesOverATagSeenFromBehind() {
        for (Fields real : List.of(Fields.FRC_2025_REEFSCAPE_WELDED, Fields.FRC_2026_REBUILT_WELDED)) {
            Field field = Field.loadField(real);
            int targets = 0;
            for (double x = 0.5; x < field.getFieldLength() - 0.5; x += 0.3) {
                for (double y = 0.5; y < field.getFieldWidth() - 0.5; y += 0.3) {
                    Pose2d robot = new Pose2d(x, y, Rotation2d.fromDegrees(30.0));
                    Optional<Pose2d> target = target(field, robot);
                    if (target.isEmpty()) {
                        continue;
                    }
                    targets++;
                    for (FieldTag tag : field.getTags()) {
                        Pose2d face = tag.getPose().toPose2d();
                        if (robot.relativeTo(face).getX() >= 0.0) {
                            // It faces the robot: not under it where it stops.
                            Pose2d end = face.relativeTo(target.get());
                            assertTrue(
                                    Math.abs(end.getX()) >= SIZE / 2.0 - 1e-5
                                            || Math.abs(end.getY()) >= SIZE / 2.0 - 1e-5,
                                    () -> real + " from " + robot + " stops on tag " + tag.getID());
                            continue;
                        }
                        for (int step = 0; step <= 40; step++) {
                            Translation2d at =
                                    robot.getTranslation()
                                            .interpolate(target.get().getTranslation(), step / 40.0);
                            double distance = at.getDistance(face.getTranslation());
                            assertTrue(
                                    distance >= SIZE / 2.0 - 1e-9,
                                    () -> real + " from " + robot + " hits tag " + tag.getID());
                            if (distance > SIZE) {
                                continue; // farther than a corner reaches
                            }
                            // It may turn at any time, so every heading on the way to the last one counts.
                            for (int part = 0; part <= 10; part++) {
                                Rotation2d heading =
                                        robot.getRotation()
                                                .interpolate(target.get().getRotation(), part / 10.0);
                                Pose2d under = face.relativeTo(new Pose2d(at, heading));
                                assertTrue(
                                        Math.abs(under.getX()) >= SIZE / 2.0 - 1e-9
                                                || Math.abs(under.getY()) >= SIZE / 2.0 - 1e-9,
                                        () -> real + " from " + robot + " runs over tag " + tag.getID());
                            }
                        }
                    }
                }
            }
            assertTrue(targets > 1000, real + ": only " + targets + " spots have a target");
        }
    }

    private static FieldTag facingAway(double x, double y) {
        return new FieldTag(1, new Pose3d(x, y, 0.5, Rotation3d.ZERO));
    }

    /** Level with the face is not in front of it, whichever way the tag looks. */
    @Test
    void theTagsOwnDirectionDecidesWhichSideIsTheFront() {
        for (int degrees = 0; degrees < 360; degrees += 45) {
            Rotation2d yaw = Rotation2d.fromDegrees(degrees);
            Pose3d tag = new Pose3d(5.0, 2.0, 0.5, new Rotation3d(0.0, 0.0, yaw.getRadians()));
            Field field = field(new FieldTag(1, tag));
            for (double side : new double[] {-0.5, 0.0, 0.5}) {
                String what = "tag at " + degrees + " degrees, robot " + side + " m to the side";
                assertTrue(target(field, beside(tag, -0.5, side)).isEmpty(), what);
                assertTrue(target(field, beside(tag, 0.0, side)).isEmpty(), what);
                assertTrue(target(field, beside(tag, 0.5, side)).isPresent(), what);
            }
        }
    }

    private static Pose2d beside(Pose3d tag, double inFront, double side) {
        Rotation2d yaw = tag.toPose2d().getRotation();
        return new Pose2d(
                tag.getX() + inFront * yaw.getCos() - side * yaw.getSin(),
                tag.getY() + inFront * yaw.getSin() + side * yaw.getCos(),
                Rotation2d.ZERO);
    }

    /** Straight out from the tag, with the length of the robot along that line. */
    @Test
    void theTargetIsInLineWithTheTagAndTheRobotsLengthPointsAtIt() {
        // The tag looks along the side wall, 0.5 m from it: 1.2 m long fits there, 1.2 m wide does not.
        Field field = field(new FieldTag(1, new Pose3d(8.0, 0.5, 0.5, Rotation3d.ZERO)));
        Pose2d robot = new Pose2d(9.0, 1.0, Rotation2d.ZERO);
        Optional<Pose2d> target =
                TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, 1.2, 0.8);
        assertTrue(target.isPresent(), "0.8 m wide fits");
        assertEquals(9.0, target.get().getX(), EPS);
        assertEquals(0.5, target.get().getY(), EPS);
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, 0.8, 1.2).isEmpty());
    }

    /** A 1 by 1 m robot against each wall of the 16 by 8 m field: touching is still inside. */
    @Test
    void theFootprintMayTouchEachWallButNotCrossIt() {
        Field field = field();
        double[][] touching = {{0.5, 4.0}, {15.5, 4.0}, {8.0, 0.5}, {8.0, 7.5}};
        double[][] crossing = {{0.49, 4.0}, {15.51, 4.0}, {8.0, 0.49}, {8.0, 7.51}};
        for (int wall = 0; wall < 4; wall++) {
            Pose2d touches = new Pose2d(touching[wall][0], touching[wall][1], Rotation2d.ZERO);
            Pose2d crosses = new Pose2d(crossing[wall][0], crossing[wall][1], Rotation2d.ZERO);
            assertTrue(TagApproach.footprintInsideField(field, touches, 1.0, 1.0), "wall " + wall);
            assertFalse(TagApproach.footprintInsideField(field, crosses, 1.0, 1.0), "wall " + wall);
        }
    }
}
