// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.AutoBuilder;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.vision.HeadingSource;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

/** Where a robot really ends up when its auto begins from where it stands. */
class AutoFromHereTest extends PlacedRobot {
    private Supplier<Command> autos;

    @Override
    void boot(boolean red) {
        super.boot(red);
        autos = startPosition.autosFromHere(DriveToPose.Config.defaults());
    }

    @Override
    Command robotsAuto() {
        return autos.get();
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

    /** Cut off near its start the light is green without any tag, until a picture says it was turned. */
    @Test
    void afterACutOffAutoAPictureThatSaysOtherwiseEndsReady() {
        enableAuto();
        loops(45);
        disable();
        loops(5);
        assertEquals("READY", startPosition.light().message());
        cameras.get(0).wrongDeg = 30.0;
        cameras.get(0).covered = false;
        loops(1);
        cameras.get(0).covered = true;
        loops(5);
        assertEquals("CHECKING HEADING", startPosition.light().message());
        loops(100);
        assertEquals("READY", startPosition.light().message());
    }

    /** One picture moves our position only a little, but what it shows counts too. */
    @Test
    void afterACutOffAutoTheCamerasHaveToSeeItAtItsStartToo() {
        enableAuto();
        loops(45);
        disable();
        loops(5);
        assertEquals("READY", startPosition.light().message());
        place(new Pose2d(START.getX() + 1.2, START.getY(), START.getRotation()));
        cameras.get(0).covered = false;
        loops(1);
        cameras.get(0).covered = true;
        loops(1);
        assertFalse(StartLight.isTooFar(drive.getPose(), START), "by our own position");
        assertEquals("1.2 M FROM START", startPosition.light().message());
    }

    /** An auto was tried on blue, and then the robot stands on the field as red, without a restart. */
    @Test
    void anAutoThatRanForTheOtherAllianceDoesNotSayWhereItIs() {
        enableAuto();
        loops(90);
        disable();
        loops(5);
        DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
        loops(5);
        assertEquals(StartLight.Color.RED, startPosition.light().color(), "the field has not said so");
        DriverStationSim.setFmsAttached(true);
        Pose2d redStart = AllianceFlipUtil.apply(START, true);
        drive.setSimTruePose(redStart);
        loops(100);
        assertEquals("CHECK HEADING", startPosition.light().message(), "until the code restarts");
        enableAuto();
        loops(300);
        assertNear(AllianceFlipUtil.apply(END, true), truth(), 0.06, "as if placed at the start for red");
    }

    /** The robot has moved since its start: another alliance that shows for a while doesn't put it back there. */
    @Test
    void aFieldLinkThatDropsAfterACutOffAutoDoesNotMoveTheRobot() {
        DriverStationSim.setFmsAttached(true);
        loops(2);
        enableAuto();
        loops(50);
        disable();
        loops(5);
        Pose2d before = drive.getPose();
        double moved = before.getTranslation().getDistance(START.getTranslation());
        assertTrue(moved > 0.1 && moved < 1.0, "moved " + moved);
        for (boolean field : new boolean[] {false, true}) {
            DriverStationSim.setFmsAttached(field);
            DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
            loops(5);
            assertEquals(StartLight.Color.RED, startPosition.light().color());
        }
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        loops(5);
        assertNear(before, drive.getPose(), 0.01, "it stayed");
        enableAuto();
        loops(300);
        assertNear(END, truth(), 0.06, "from where it was");
    }

    /** Set by the driver and then confirmed by the cameras: as good as the cameras' own. */
    @Test
    void afterAConfirmedButtonPressItBeginsWhereItStands() {
        place(offStart(0.4, 0.3, -30.0)); // facing away from the drivers
        loops(100);
        drive.setPose(new Pose2d(START.getTranslation(), Rotation2d.ZERO));
        uncover(true);
        loops(150);
        assertEquals(HeadingSource.DRIVER_CONFIRMED, drive.headingSource());
        assertEquals("READY", startPosition.light().message());
        enableAuto();
        loops(300);
        assertNear(END, truth(), 0.06, "from where it stood");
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
        Command auto = autos.get();
        assertSame(auto, autos.get());
        assertEquals(chosen.getName(), auto.getName());
        assertTrue(auto.getRequirements().contains(drive));
        chosen = null;
        assertNull(autos.get());
        chosen = AutoSetup.buildAutoChooser("Test/None").get();
        assertSame(chosen, autos.get());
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
        assertEquals(HeadingSource.AUTO, drive.headingSource());
        disable();
        double before = drive.getRotation().getDegrees();
        uncover(true);
        loops(200);
        assertEquals(before, drive.getRotation().getDegrees(), 1.0);
        assertEquals("CHECK HEADING", startPosition.light().message());
    }

    /** To the other one or to none, on the way to its start or on its path; and it does not go on. */
    @Test
    void whenTheAllianceChangesTheAutoStopsForGood() {
        for (boolean red : new boolean[] {false, true}) {
            for (int loops : new int[] {5, 90}) {
                for (AllianceStationID other :
                        new AllianceStationID[] {
                            red ? AllianceStationID.BLUE_1 : AllianceStationID.RED_1, AllianceStationID.UNKNOWN
                        }) {
                    boot(red);
                    place(offStart(-0.8, 0.0, 0.0));
                    uncover(true);
                    loops(150);
                    enableAuto();
                    loops(loops);
                    int begun = pathsBegun;
                    assertEquals(loops > 50 ? 1 : 0, begun);
                    DriverStationSim.setAllianceStationId(other);
                    loops(2);
                    Pose2d there = truth();
                    loops(20);
                    DriverStationSim.setAllianceStationId(
                            red ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1);
                    loops(80);
                    assertNear(there, truth(), 1e-6, "it stopped");
                    assertEquals("Auto stands still: ALLIANCE CHANGED", startPosition.alertText());
                    assertTrue(startPosition.alerts());
                    assertEquals(begun, pathsBegun);
                }
            }
        }
    }

    /** Also an auto that may itself run while disabled. */
    @Test
    void anyAutoStopsWhenTheRobotIsDisabled() {
        int[] steps = {0};
        chosen = Commands.run(() -> steps[0]++, drive).ignoringDisable(true);
        assertTrue(chosen.runsWhenDisabled(), "by itself it goes on");
        Command auto = enableAuto();
        loops(20);
        assertTrue(steps[0] > 0);
        disable();
        int before = steps[0];
        loops(20);
        assertFalse(auto.isScheduled());
        assertEquals(before, steps[0], "not one more step");
    }

    /** Another station of the same alliance is no change. */
    @Test
    void anotherStationOfTheSameAllianceIsNoChange() {
        enableAuto();
        loops(50);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_3);
        loops(250);
        assertNear(END, truth(), 0.06, "it went on");
        assertFalse(startPosition.alerts());
    }

    /** The code comes up while auto runs, somewhere on the field. */
    @Test
    void afterARestartWhileEnabledItStandsStill() {
        for (boolean periodicFirst : new boolean[] {true, false}) {
            restartEnabled(periodicFirst);
            place(new Pose2d(3.7, 3.0, Rotation2d.fromDegrees(30.0)));
            Pose2d there = truth();
            enableAuto();
            loops(100);
            assertNear(there, truth(), 1e-6, "it did not move");
            assertEquals("Auto stands still: POSITION NOT KNOWN", startPosition.alertText());
            disable();
            loops(100);
            assertStandsStillAgain(there);
            disable();
            place(START); // practice: put back, and teleop for a moment
            teleop(1);
            loops(100);
            assertEquals("NO TAG SEEN", startPosition.light().message());
            enableAuto();
            loops(300);
            assertNear(END, truth(), 0.06, "from its start");
        }
    }

    /** Zero degrees is a guess for blue, so on red the heading is guessed anew: still nobody knows. */
    @Test
    void afterARestartWhileEnabledOnRedItStandsStillToo() {
        restartEnabled(true, true);
        DriverStationSim.setFmsAttached(true);
        place(offStart(1.7, 0.0, 0.0));
        Pose2d there = truth();
        loops(20);
        disable();
        loops(100);
        assertEquals("POSITION NOT KNOWN", startPosition.light().message());
        assertStandsStillAgain(there);
    }

    private void assertStandsStillAgain(Pose2d there) {
        enableAuto();
        loops(50);
        assertStoodStill(there, "POSITION NOT KNOWN");
        assertEquals(0, pathsBegun);
    }

    @Test
    void afterARestartWhileEnabledTheCamerasCanTellInTheNextDisable() {
        restartEnabled(true);
        place(offStart(0.3, 0.2, 70.0));
        enableAuto();
        uncover(true);
        loops(10);
        disable();
        loops(150);
        assertEquals("READY", startPosition.light().message());
        enableAuto();
        loops(300);
        assertNear(END, truth(), 0.06, "the cameras know");
    }

    /** A new start position on a robot that is already enabled in auto. */
    private void restartEnabled(boolean periodicFirst) {
        restartEnabled(periodicFirst, false);
    }

    private void restartEnabled(boolean periodicFirst, boolean red) {
        boot(red);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        startPosition = new StartPosition(drive, vision, () -> chosen);
        autos = startPosition.autosFromHere(DriveToPose.Config.defaults());
        if (periodicFirst) {
            loops(1);
        }
    }
}
