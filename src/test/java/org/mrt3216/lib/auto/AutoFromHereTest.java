// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.HeadingSource;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionParams;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * Where a robot really ends up when its auto begins from where it stands: the real drive, vision, scheduler and
 * PathPlanner on a robot that is picked up and placed by hand. The auto follows a path of 3 m, and like most
 * autos it wants to set the pose to its start first.
 */
class AutoFromHereTest {
    private static final double TICK = 0.02;
    private static final Pose2d START = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(30.0));
    private static final Pose2d END = new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(30.0));
    private static final Transform3d MOUNT =
            new Transform3d(new Translation3d(0.3, 0.1, 0.4), Rotation3d.ZERO);
    private static int cameraNames = 0;

    /** A module that does at once what it is told. */
    private static final class PerfectModule implements ModuleIO {
        private double speed = 0.0;
        private double position = 0.0;
        private Rotation2d angle = Rotation2d.ZERO;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            position += speed * TICK;
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.drivePositionRad = position;
            inputs.driveVelocityRadPerSec = speed;
            inputs.turnPosition = angle;
            inputs.turnAbsolutePosition = angle;
            inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryDrivePositionsRad = new double[] {position};
            inputs.odometryTurnPositions = new Rotation2d[] {angle};
        }

        @Override
        public void setDriveOpenLoop(double output) {
            speed = 0.0;
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            speed = velocityRadPerSec;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            angle = rotation;
        }
    }

    /** Follows the real robot, also when it is turned by hand. It is zero where the robot booted. */
    private final class Gyro implements GyroIO {
        @Override
        public void updateInputs(GyroIOInputs inputs) {
            Rotation2d yaw = drive == null ? Rotation2d.ZERO : truth().getRotation().minus(bootHeading);
            inputs.connected = true;
            inputs.yawVelocityValid = true;
            inputs.yawVelocityRadPerSec = drive == null ? 0.0 : drive.getChassisVelocities().omega;
            inputs.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryYawPositions = new Rotation2d[] {yaw};
        }
    }

    private final class Camera implements VisionIO {
        boolean covered = true;
        double wrongDeg = 0.0;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            if (covered) {
                return;
            }
            Rotation2d facing = truth().getRotation().plus(Rotation2d.fromDegrees(wrongDeg));
            Pose3d camera =
                    new Pose3d(new Pose2d(truth().getTranslation(), facing)).transformBy(MOUNT);
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                Timer.getTimestamp() - 0.001,
                                true,
                                new Transform3d(camera.getTranslation(), camera.getRotation()),
                                0.3)
                    };
            inputs.tags =
                    StartPositionTest.FIELD.getTags().stream()
                            .map(
                                    tag -> {
                                        var to = new Transform3d(camera, tag.getPose());
                                        return new TagObservation(0, tag.getID(), to, to, 0.1, true);
                                    })
                            .toArray(TagObservation[]::new);
        }
    }

    private final CommandScheduler scheduler = CommandScheduler.getInstance();
    private final List<Camera> cameras = new ArrayList<>();
    private Rotation2d bootHeading = Rotation2d.ZERO;
    private boolean red = false;
    private Command chosen;
    private SwerveDrive drive;
    private Vision vision;
    private StartPosition startPosition;
    private int pathsBegun = 0;

    private void boot(boolean red) {
        assertTrue(HAL.initialize());
        shutDown();
        this.red = red;
        SimHooks.pauseTiming();
        SimHooks.stepTiming(3.0);
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
        cameras.clear();
        List<CameraConfig> configs = new ArrayList<>();
        for (int i = 0; i < 2; i++) {
            cameras.add(new Camera());
            configs.add(new CameraConfig("here-" + cameraNames++, MOUNT));
        }
        drive = null;
        bootHeading = Rotation2d.ZERO;
        drive =
                new SwerveDrive(
                        StartPositionTest.config(),
                        new Gyro(),
                        new PerfectModule(),
                        new PerfectModule(),
                        new PerfectModule(),
                        new PerfectModule());
        vision =
                new Vision(
                        drive, StartPositionTest.FIELD, Set.of(), VisionParams.defaults(), configs,
                        cameras.toArray(new VisionIO[0]));
        vision.correctHeadingWhileDisabled();
        AutoSetup.configurePathPlanner(drive);
        scheduler.cancelAll(); // the warmups
        pathsBegun = 0;
        chosen = auto();
        startPosition = new StartPosition(drive, vision, () -> chosen);
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        place(START);
        loops(3);
    }

    private PathPlannerAuto auto() {
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(
                                new Pose2d(START.getTranslation(), Rotation2d.ZERO),
                                new Pose2d(END.getTranslation(), Rotation2d.ZERO)),
                        new PathConstraints(2.0, 2.0, 6.0, 6.0),
                        null,
                        new GoalEndState(0.0, END.getRotation()));
        return new PathPlannerAuto(
                Commands.sequence(
                        AutoBuilder.resetOdom(START),
                        Commands.runOnce(() -> pathsBegun++),
                        AutoBuilder.followPath(path)),
                START);
    }

    @BeforeEach
    void start() {
        boot(false);
    }

    @AfterEach
    void shutDown() {
        scheduler.cancelAll();
        if (drive != null) {
            scheduler.unregisterSubsystem(drive);
            scheduler.unregisterSubsystem(vision);
        }
        AutoBuilder.resetForTesting();
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    private Pose2d truth() {
        return drive.getSimTruePose();
    }

    private Pose2d ours(Pose2d blue) {
        return AllianceFlipUtil.apply(blue, red);
    }

    /** Picks the robot up. The pose is meant for blue; on red it is the same place seen from the other end. */
    private void place(Pose2d blue) {
        drive.setSimTruePose(ours(blue));
    }

    private static Pose2d offStart(double x, double y, double degrees) {
        return new Pose2d(
                START.getTranslation().plus(new Translation2d(x, y)),
                START.getRotation().plus(Rotation2d.fromDegrees(degrees)));
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(TICK);
            DriverStationSim.notifyNewData();
            scheduler.run();
            startPosition.periodic();
        }
    }

    private void uncover(boolean sees) {
        cameras.forEach(camera -> camera.covered = !sees);
    }

    /** As the robot does: at each enable it asks for its auto and schedules it. */
    private Command enableAuto() {
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Command auto = startPosition.autoFrom(chosen, DriveToPose.Config.defaults());
        scheduler.schedule(auto);
        return auto;
    }

    private void disable() {
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        scheduler.run(); // which stops the auto
        drive.stop();
    }

    private void teleop(int count) {
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        loops(count);
        disable();
    }

    private static void assertNear(Pose2d expected, Pose2d actual, double meters, String message) {
        String where = message + ", at " + actual;
        assertEquals(0.0, expected.getTranslation().getDistance(actual.getTranslation()), meters, where);
        assertEquals(0.0, expected.getRotation().minus(actual.getRotation()).getDegrees(), 3.0, where);
    }

    private void assertStoodStill(Pose2d there, String why) {
        assertNear(there, truth(), 1e-6, "it did not move");
        assertTrue(startPosition.alerts());
        assertEquals("Auto stands still: " + why, startPosition.alertText());
        assertEquals(why, startPosition.light().message());
        assertEquals(StartLight.Color.RED, startPosition.light().color());
    }

    @Test
    void placedCrookedItDrivesToItsStartAndFollowsThePath() {
        for (boolean red : new boolean[] {false, true}) {
            for (double degrees : new double[] {0.0, 45.0, -90.0, 180.0}) {
                boot(red);
                place(offStart(-0.4, 0.6, degrees));
                uncover(true);
                loops(150);
                assertEquals("READY", startPosition.light().message());
                enableAuto();
                loops(300);
                String message = (red ? "red " : "blue ") + degrees;
                assertEquals(1, pathsBegun);
                assertNear(ours(END), truth(), 0.06, message);
                assertNear(truth(), drive.getPose(), 0.06, message);
            }
        }
    }

    @Test
    void moreThanAMeterFromItsStartItStandsStill() {
        place(offStart(0.0, 1.3, 20.0));
        uncover(true);
        loops(150);
        Pose2d there = truth();
        enableAuto();
        loops(100);
        assertStoodStill(there, "1.3 M FROM START");
        assertEquals(0, pathsBegun);
        assertNear(truth(), drive.getPose(), 0.06, "it still knows where it is");
        disable();
        place(offStart(0.0, 0.9, 20.0)); // put right, and the same command object runs
        loops(300);
        assertEquals("READY", startPosition.light().message());
        assertFalse(startPosition.alerts());
        enableAuto();
        loops(300);
        assertNear(ours(END), truth(), 0.06, "then it runs");
    }

    @Test
    void withoutAnAllianceItStandsStill() {
        uncover(true);
        loops(150);
        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
        loops(3);
        Pose2d there = truth();
        enableAuto();
        loops(50);
        assertStoodStill(there, "NO ALLIANCE");
        disable();
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        loops(3);
        assertFalse(startPosition.alerts());
        enableAuto();
        loops(300);
        assertNear(END, truth(), 0.06, "it had not used anything up");
    }

    /**
     * What the field says makes no difference: the signal can be late at the first enable, at the second or at
     * both, with cameras or without.
     */
    @Test
    void cutOffAfterItDroveAwayItStandsStillWhateverTheFieldSays() {
        for (boolean red : new boolean[] {false, true}) {
            for (boolean sees : new boolean[] {true, false}) {
                for (int late = 0; late < 4; late++) {
                    boot(red);
                    uncover(sees);
                    loops(150);
                    DriverStationSim.setFmsAttached((late & 1) == 0);
                    enableAuto();
                    loops(90);
                    disable();
                    loops(late * 20 + 1);
                    Pose2d there = truth();
                    double meters = there.getTranslation().getDistance(ours(START).getTranslation());
                    assertTrue(meters > 1.2 && meters < 2.9, "in the middle of the path: " + meters);
                    Pose2d believed = drive.getPose();
                    for (int again = 0; again < 2; again++) {
                        DriverStationSim.setFmsAttached((late & 2) == 0);
                        enableAuto();
                        loops(20);
                        DriverStationSim.setFmsAttached(true);
                        loops(80);
                        assertStoodStill(there, String.format("%.1f M FROM START", meters));
                        assertNear(believed, drive.getPose(), 0.05, "it keeps its position and heading");
                        disable();
                        loops(5);
                    }
                    assertEquals(1, pathsBegun);
                }
            }
        }
    }

    /** Less than a meter from its start it runs again, but from where it is. */
    @Test
    void cutOffNearItsStartItRunsAgainFromWhereItIs() {
        for (boolean sees : new boolean[] {true, false}) {
            boot(false);
            uncover(sees);
            loops(150);
            enableAuto();
            loops(45);
            disable();
            loops(5);
            double meters = truth().getTranslation().getDistance(START.getTranslation());
            assertTrue(meters > 0.2 && meters < 0.95, "just begun: " + meters);
            enableAuto();
            loops(300);
            assertEquals(2, pathsBegun);
            assertNear(END, truth(), 0.06, "it still ends where it should");
            assertNear(truth(), drive.getPose(), 0.06, "and knows it");
        }
    }

    @Test
    void otherCodeThatStartsItAgainDoesNotMoveThePose() {
        for (boolean cancelsFirst : new boolean[] {true, false}) {
            boot(false);
            uncover(false);
            Command auto = enableAuto();
            loops(90);
            if (cancelsFirst) {
                auto.cancel();
            } else {
                scheduler.cancelAll();
            }
            drive.stop();
            loops(1);
            Pose2d there = truth();
            for (int again = 0; again < 3; again++) {
                scheduler.schedule(auto);
                loops(10);
                auto.cancel();
                scheduler.schedule(auto);
                loops(10);
            }
            assertNear(there, truth(), 1e-6, "it did not move");
            assertNear(there, drive.getPose(), 0.05, "it knows where it is");
            assertEquals(1, pathsBegun);

            // The auto has ended by itself, and something starts it again.
            boot(false);
            Command done = enableAuto();
            loops(300);
            assertFalse(done.isScheduled());
            scheduler.schedule(done);
            loops(100);
            assertNear(END, truth(), 0.06, "it stays at the end");
            assertEquals(1, pathsBegun);
        }
    }

    /** As today: it can only believe that it was placed right, and the light is yellow. */
    @Test
    void withoutTagsItTakesItselfToStandAtItsStart() {
        for (boolean disagree : new boolean[] {false, true}) {
            for (double degrees : new double[] {0.0, 45.0}) {
                boot(false);
                uncover(disagree);
                cameras.get(1).wrongDeg = 20.0;
                place(offStart(0.0, 0.0, degrees));
                loops(150);
                assertEquals(HeadingSource.GUESS, drive.headingSource());
                assertEquals(StartLight.Color.YELLOW, startPosition.light().color());
                assertEquals(
                        disagree ? "CAMERAS DISAGREE" : "NO TAG SEEN", startPosition.light().message());
                uncover(false);
                enableAuto();
                loops(300);
                assertEquals(1, pathsBegun);
                assertNear(END, drive.getPose(), 0.06, "it believes so");
                Translation2d driven = END.getTranslation().minus(START.getTranslation());
                Pose2d turned =
                        new Pose2d(
                                START.getTranslation().plus(driven.rotateBy(Rotation2d.fromDegrees(degrees))),
                                END.getRotation().plus(Rotation2d.fromDegrees(degrees)));
                assertNear(turned, truth(), 0.06, "crooked by as much as it was placed");
            }
        }
    }

    /** The cameras saw it somewhere, and then it was carried to its start, where they see nothing. */
    @Test
    void anOldPoseFromFarAwayDoesNotCount() {
        place(new Pose2d(3.5, 6.0, Rotation2d.fromDegrees(-40.0)));
        uncover(true);
        loops(200);
        assertEquals(HeadingSource.CAMERAS, drive.headingSource());
        uncover(false);
        place(START);
        loops(50);
        assertEquals("3.4 M FROM START", startPosition.light().message());
        loops(100);
        assertEquals("NO TAG SEEN", startPosition.light().message());
        enableAuto();
        loops(300);
        assertNear(END, truth(), 0.06, "it was placed right");
        assertNear(END, drive.getPose(), 0.06, "and knows it");
    }

    /** Someone stands in front of the cameras when auto begins. */
    @Test
    void anOldPoseNearTheStartCounts() {
        place(offStart(0.3, 0.3, 90.0));
        uncover(true);
        loops(150);
        uncover(false);
        loops(150);
        assertEquals("NO TAG SEEN", startPosition.light().message());
        enableAuto();
        loops(300);
        assertNear(END, truth(), 0.06, "it knew that it was crooked");
    }

    /** A known limit: it believes to be near its start, and no camera says otherwise. */
    @Test
    void aWrongPoseNearTheStartIsBelievedUntilACameraSeesTags() {
        for (boolean seesAgain : new boolean[] {false, true}) {
            boot(false);
            place(offStart(0.2, 0.0, 0.0));
            uncover(true);
            loops(150);
            uncover(false);
            place(offStart(0.2, 1.5, 0.0)); // carried on, where they see nothing
            loops(150);
            assertEquals("NO TAG SEEN", startPosition.light().message(), "yellow, not green");
            if (seesAgain) {
                uncover(true);
                loops(150);
                assertEquals("1.5 M FROM START", startPosition.light().message());
            }
            Pose2d there = truth();
            enableAuto();
            loops(300);
            if (seesAgain) {
                assertStoodStill(there, "1.5 M FROM START");
            } else {
                Translation2d off = new Translation2d(0.0, 1.5);
                assertNear(
                        new Pose2d(END.getTranslation().plus(off), END.getRotation()),
                        truth(), 0.06, "the whole auto is off by as much");
            }
        }
    }

    @Test
    void afterAnAutoOnlyTeleopLetsItAssumeItsStartAgain() {
        uncover(false);
        enableAuto();
        loops(90);
        disable();
        place(START);
        loops(5);
        enableAuto();
        loops(50);
        assertEquals(1, pathsBegun, "carried back, but nobody told the robot");
        disable();
        teleop(1);
        loops(2);
        assertEquals("NO TAG SEEN", startPosition.light().message());
        enableAuto();
        loops(300);
        assertEquals(2, pathsBegun);
        assertNear(END, truth(), 0.06, "from its start again");
    }

    @Test
    void theSameAutoGivesTheSameCommandAndNoneStaysNone() {
        DriveToPose.Config config = DriveToPose.Config.defaults();
        Command auto = startPosition.autoFrom(chosen, config);
        assertSame(auto, startPosition.autoFrom(chosen, config));
        assertEquals(chosen.getName(), auto.getName());
        assertNull(startPosition.autoFrom(null, config));
        assertTrue(auto.getRequirements().contains(drive));
    }

    /** An auto without a start begins anywhere; one that sets the pose itself still does. */
    @Test
    void anAutoWithoutAStartDoesWhatItSays() {
        chosen = Commands.sequence(AutoBuilder.resetOdom(new Pose2d(7.0, 7.0, Rotation2d.ZERO)), Commands.idle(drive));
        Pose2d there = truth();
        enableAuto();
        loops(5);
        assertNear(new Pose2d(7.0, 7.0, Rotation2d.ZERO), drive.getPose(), 0.01, "as it says");
        assertNear(there, truth(), 1e-6, "no drive to anywhere");
    }

    /** After the auto, PathPlanner may set the pose again. */
    @Test
    void onlyTheAutoItselfKeepsThePose() {
        enableAuto();
        loops(50);
        disable();
        Command reset = AutoBuilder.resetOdom(new Pose2d(7.0, 7.0, Rotation2d.ZERO)).ignoringDisable(true);
        scheduler.schedule(reset);
        loops(2);
        assertNear(new Pose2d(7.0, 7.0, Rotation2d.ZERO), drive.getPose(), 0.01, "someone else's reset");
    }

    /** Something holds the robot: it does not wait for its start forever. */
    @Test
    void afterThreeSecondsItFollowsThePathAnyway() {
        place(offStart(0.0, 0.8, 0.0));
        uncover(true);
        loops(150);
        enableAuto();
        for (int i = 0; i < 160; i++) {
            place(offStart(0.0, 0.8, 0.0));
            loops(1);
            if (i < 149) {
                assertEquals(0, pathsBegun, "loop " + i);
            } else if (i > 152) {
                assertEquals(1, pathsBegun, "loop " + i);
            }
        }
        double meters = truth().getTranslation().getDistance(drive.getPose().getTranslation());
        assertTrue(meters < 0.4, "the path does not put the pose at its start: " + meters);
    }

    /** An auto that stood still did not run, so it says nothing about where the robot is now. */
    @Test
    void afterStandingStillAnOldPoseFromFarAwayDoesNotCountEither() {
        place(offStart(0.0, 1.5, 0.0));
        uncover(true);
        loops(150);
        enableAuto();
        loops(10);
        disable();
        uncover(false);
        place(START);
        loops(150);
        assertEquals("NO TAG SEEN", startPosition.light().message());
        enableAuto();
        loops(300);
        assertNear(END, truth(), 0.06, "placed at its start");
    }

    @Test
    void aRobotThatStillMovesIsStopped() {
        place(offStart(0.0, 1.5, 0.0));
        uncover(true);
        loops(150);
        enableAuto();
        drive.runVelocity(new ChassisVelocities(1.0, 0.0, 0.0));
        loops(3);
        Pose2d there = truth();
        loops(50);
        assertStoodStill(there, "1.5 M FROM START");
    }

    /** What it assumed is still a guess, so tags that it sees after the auto may turn it. */
    @Test
    void placedCrookedWithoutTagsTheCamerasFindItAfterTheAuto() {
        place(offStart(0.0, 0.0, 45.0));
        loops(150);
        enableAuto();
        loops(90);
        disable();
        uncover(true);
        loops(200);
        assertEquals(HeadingSource.CAMERAS, drive.headingSource());
        assertNear(truth(), drive.getPose(), 0.15, "right before teleop");
    }

    /** The driver's button is no guess. */
    @Test
    void afterTheDriversButtonTheCamerasDoNotTurnIt() {
        drive.setPose(START); // disabled, so it counts as the driver's
        loops(5);
        assertEquals(HeadingSource.DRIVER, drive.headingSource());
        place(offStart(0.0, 0.0, 45.0));
        loops(100); // the gyro follows
        enableAuto();
        loops(5);
        disable();
        double before = drive.getRotation().getDegrees();
        uncover(true);
        loops(200);
        assertEquals(before, drive.getRotation().getDegrees(), 1.0);
        assertEquals("CHECK HEADING", startPosition.light().message());
    }

    @Test
    void theChoosersNoneIsNoAuto() {
        Command none = AutoSetup.buildAutoChooser("Test/None").get();
        assertSame(none, startPosition.autoFrom(none, DriveToPose.Config.defaults()));
    }
}
