// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.auto.StartLight.Color;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.vision.HeadingSource;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

/** What the drive team is told before a match. */
class StartLightTest {
    private static final Pose2d START = at(2.0, 3.0);

    private Optional<Alliance> alliance = Optional.of(Alliance.BLUE);
    private Optional<Pose2d> start = Optional.of(START);
    private List<Pose2d> seen = List.of(START);
    /** Where the drive takes the robot to be: where it was seen, unless a test says otherwise. */
    private Pose2d pose = null;
    private HeadingSource source = HeadingSource.CAMERAS;
    private boolean onField = true;
    private boolean autoChosen = true;
    private boolean sure = true;
    private boolean disagree = false;
    private boolean autoRan = false;
    private boolean restarted = false;
    private boolean turnsItself = false;
    private boolean contradicted = false;

    private static Pose2d at(double x, double y) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(20.0));
    }

    @BeforeEach
    void field() {
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
    }

    private void assertLight(Color color, String message) {
        assertEquals(
                new StartLight(color, message),
                StartLight.of(
                        new StartLight.Known(
                                alliance, onField, autoChosen, start, source,
                                pose != null ? pose : seen.isEmpty() ? START : seen.get(0),
                                seen, sure, disagree, autoRan, restarted, turnsItself, contradicted)));
    }

    @Test
    void seenAtItsStartItIsReady() {
        assertLight(Color.GREEN, "READY");
        source = HeadingSource.DRIVER_CONFIRMED;
        assertLight(Color.GREEN, "READY");
    }

    /** What is known to be wrong is said first. */
    @Test
    void whileTheCamerasAreNotSureOfTheHeadingItIsNotReady() {
        sure = false;
        assertLight(Color.YELLOW, "CHECKING HEADING");
        seen = List.of(at(2.0, 4.5));
        assertLight(Color.RED, "1.5 M FROM START");
        seen = List.of();
        assertLight(Color.YELLOW, "NO TAG SEEN");
    }

    /** Either way round, and also where the angle passes half a turn. */
    @Test
    void turnedByMoreThanFiveDegreesIsRed() {
        for (double facing : new double[] {20.0, 179.0, -179.0}) {
            for (double off : new double[] {4.9, -4.9, 5.0, -5.0, 5.001, -5.001, 90.0, 180.0}) {
                start = Optional.of(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(facing)));
                seen = List.of(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(facing + off)));
                boolean ready = Math.abs(off) <= 5.0;
                assertLight(ready ? Color.GREEN : Color.RED, ready ? "READY" : "TURN TO START");
            }
        }
        turnsItself = true;
        assertLight(Color.GREEN, "READY");
        seen = List.of(at(2.0, 4.5).plus(new Transform2d(0.0, 0.0, Rotation2d.fromDegrees(90.0))));
        assertLight(Color.RED, "1.5 M FROM START"); // the longer way first
    }

    /** Any command that is no PathPlanner auto, or one without a starting pose. */
    @Test
    void anAutoWithoutAKnownStartIsNotGreen() {
        start = Optional.empty();
        assertLight(Color.YELLOW, "START NOT KNOWN");
        seen = List.of(at(14.0, 7.0));
        assertLight(Color.RED, "NOT AT THE BLUE END");
        seen = List.of();
        assertLight(Color.YELLOW, "NO TAG SEEN");
    }

    @Test
    void moreThanOneMeterFromTheStartIsRed() {
        for (Pose2d near : new Pose2d[] {at(2.0, 3.99), at(2.0, 4.0), at(1.0, 3.0)}) { // the last two: 1 m
            seen = List.of(near);
            assertLight(Color.GREEN, "READY");
        }
        seen = List.of(at(2.0, 4.001));
        assertLight(Color.RED, "1.0 M FROM START");
        seen = List.of(at(1.0, 3.2));
        assertLight(Color.RED, "1.0 M FROM START");
        seen = List.of(at(2.0, 5.44));
        assertLight(Color.RED, "2.4 M FROM START");
        seen = List.of(at(Double.NaN, 3.0));
        assertLight(Color.RED, "NaN M FROM START");
    }

    /** Seen at its start a moment ago, and moved since, with its wheels or its gyro noticing. */
    @Test
    void movedSinceItWasSeenItIsNotReady() {
        pose = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(110.0));
        assertLight(Color.RED, "TURN TO START");
        seen = List.of();
        assertLight(Color.RED, "TURN TO START"); // nor when that was longer ago
        source = HeadingSource.GUESS;
        assertLight(Color.YELLOW, "NO TAG SEEN");
        source = HeadingSource.CAMERAS;
        start = Optional.empty();
        assertLight(Color.YELLOW, "NO TAG SEEN");
        start = Optional.of(START);
        turnsItself = true;
        assertLight(Color.YELLOW, "NO TAG SEEN");
        seen = List.of(START);
        assertLight(Color.GREEN, "READY");
        turnsItself = false;
        pose = at(2.0, 4.5);
        assertLight(Color.RED, "1.5 M FROM START");
        pose = START;
        assertLight(Color.GREEN, "READY");
        seen = List.of(at(2.0, 4.5)); // carried: the wheels did not notice
        assertLight(Color.RED, "1.5 M FROM START");
        Pose2d turned = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(110.0));
        for (List<Pose2d> both : List.of(List.of(turned, START), List.of(START, turned))) {
            seen = both;
            assertLight(Color.RED, "TURN TO START");
        }
        for (List<Pose2d> both : List.of(List.of(at(2.0, 4.5), START), List.of(START, at(2.0, 4.5)))) {
            seen = both;
            assertLight(Color.RED, "1.5 M FROM START");
        }
        seen = List.of(START, at(14.0, 7.0));
        assertLight(Color.RED, "NOT AT THE BLUE END");
    }

    @Test
    void whatNobodyCheckedIsYellow() {
        for (HeadingSource other :
                new HeadingSource[] {HeadingSource.GUESS, HeadingSource.DRIVER, HeadingSource.AUTO}) {
            source = other;
            seen = List.of(at(14.0, 7.0)); // a position alone, with a heading nobody checked
            assertLight(Color.YELLOW, "NO TAG SEEN");
        }
        source = HeadingSource.CAMERAS;
        seen = List.of();
        assertLight(Color.YELLOW, "NO TAG SEEN");
        disagree = true;
        assertLight(Color.YELLOW, "CAMERAS DISAGREE");
    }

    /** The next auto goes by where the last one left it, whatever set the heading. */
    @Test
    void afterACutOffAutoTheDistanceCounts() {
        source = HeadingSource.AUTO;
        autoRan = true;
        assertLight(Color.GREEN, "READY");
        disagree = true;
        assertLight(Color.YELLOW, "CAMERAS DISAGREE");
        seen = List.of(at(3.5, 3.0));
        assertLight(Color.RED, "1.5 M FROM START");
    }

    @Test
    void afterARestartWhileEnabledOnlyTheCamerasKnow() {
        restarted = true;
        assertLight(Color.GREEN, "READY");
        source = HeadingSource.GUESS;
        assertLight(Color.RED, "POSITION NOT KNOWN");
        disagree = true;
        assertLight(Color.RED, "POSITION NOT KNOWN");
        disagree = false;
        start = Optional.empty(); // begins anywhere
        assertLight(Color.YELLOW, "NO TAG SEEN");
    }

    /** Teleop drives by that heading too, so it does not wait for an auto. */
    @Test
    void aHeadingThatTheCamerasContradictIsRed() {
        source = HeadingSource.DRIVER;
        contradicted = true;
        assertLight(Color.RED, "CHECK HEADING");
        autoChosen = false;
        onField = false;
        seen = List.of();
        assertLight(Color.RED, "CHECK HEADING");
        alliance = Optional.empty();
        assertLight(Color.RED, "NO ALLIANCE");
    }

    @Test
    void theOtherEndOfTheFieldIsRed() {
        for (Alliance ours : Alliance.values()) {
            alliance = Optional.of(ours);
            for (double x : new double[] {0.5, 7.9, 8.1, 15.5}) {
                seen = List.of(at(x, 3.0));
                start = Optional.of(at(x, 3.0));
                boolean ourEnd = (x < 8.0) == (ours == Alliance.BLUE);
                assertLight(ourEnd ? Color.GREEN : Color.RED, ourEnd ? "READY" : "NOT AT THE " + ours + " END");
            }
        }
    }

    @Test
    void noAutoIsRedOnAFieldOnly() {
        autoChosen = false;
        start = Optional.empty();
        assertLight(Color.RED, "NO AUTO CHOSEN");
        onField = false;
        assertLight(Color.YELLOW, "NO AUTO CHOSEN");
    }

    @Test
    void withoutAnAllianceNothingElseMatters() {
        alliance = Optional.empty();
        autoChosen = false;
        assertLight(Color.RED, "NO ALLIANCE");
    }
}
