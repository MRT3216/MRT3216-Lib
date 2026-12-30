// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.OptionalDouble;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.mrt3216.lib.vision.RestartHeading.State;

/** Vision may correct the heading once after a restart during a match, and never otherwise. */
class RestartHeadingTest {
    private static final double TICK = 0.05;

    private RestartHeading restart = new RestartHeading();
    private double now = 100.0;

    /** A loop of an enabled robot on a field. */
    private void loop() {
        now += TICK;
        restart.update(now, true, true, true);
    }

    /** Loops with one solve each, all this far off, starting at a robot heading of 170 degrees. */
    private void solves(int count, double errorDeg) {
        for (int i = 0; i < count; i++) {
            loop();
            double robotDeg = 170.0 + i; // turning, over the half turn too
            restart.addSample(now, Math.toRadians(robotDeg + errorDeg), Math.toRadians(robotDeg));
        }
    }

    /** One solve, 0.5 rad off, in the loop in which it was taken. */
    private void solveAt(double time) {
        now = time;
        restart.update(now, true, true, true);
        restart.addSample(now, 0.5, 0.0);
    }

    private void assertNone(String why) {
        assertTrue(restart.correction().isEmpty(), why);
    }

    private void assertTurns(double degrees) {
        OptionalDouble correction = restart.correction();
        assertTrue(correction.isPresent());
        assertEquals(degrees, Math.toDegrees(correction.getAsDouble()), 1e-6);
        assertEquals(State.WATCHING, restart.state(), "until it was really done");
        restart.corrected();
    }

    @Test
    void steadyViewsAfterARestartCorrectTheHeadingOnce() {
        for (double error : new double[] {90.0, -135.0, 3.0, 1.0, 179.0, -179.0}) {
            restart = new RestartHeading();
            solves(15, error);
            assertEquals(State.WATCHING, restart.state());
            assertTurns(error);
            assertEquals(State.DONE, restart.state());
            solves(30, error);
            assertNone("a second time");
        }
    }

    @Test
    void anyOtherStartIsLeftAlone() {
        boolean[][] starts = { // field, enabled
            {true, false}, {false, true}, {false, false}
        };
        for (boolean[] start : starts) {
            restart = new RestartHeading();
            restart.update(now, true, start[0], start[1]);
            assertEquals(State.DONE, restart.state());
            solves(30, 90.0);
            assertNone("field " + start[0] + ", enabled " + start[1]);
        }
    }

    @Test
    void beforeTheFirstEnableItIsCorrectedAsOftenAsNeeded() {
        for (boolean field : new boolean[] {false, true}) {
            restart = new RestartHeading();
            restart.alsoBeforeMatch();
            for (double error : new double[] {90.0, -135.0, 1.9, 2.0, 2.1, 0.0, 30.0}) {
                for (int i = 0; i < 15; i++) {
                    now += TICK;
                    restart.update(now, true, field, false);
                    restart.addSample(now, Math.toRadians(error), 0.0);
                }
                if (Math.abs(error) > 2.0) {
                    assertEquals(error, Math.toDegrees(restart.correction().orElseThrow()), 1e-6);
                } else {
                    assertNone("it is right already");
                }
                if (Math.abs(error) > 2.0) {
                    restart.corrected();
                    assertNone("what was seen before says nothing about the new heading");
                }
                now += 60.0; // it may wait long before a match
            }
            solves(30, 90.0); // enabled
            assertEquals(State.DONE, restart.state());
            restart.update(now, true, field, false);
            assertEquals(State.DONE, restart.state(), "nor when it is disabled again");
        }
        restart = new RestartHeading();
        restart.alsoBeforeMatch();
        restart.update(now, true, false, true); // enabled at first contact, away from a field
        assertEquals(State.DONE, restart.state());
    }

    /** Before the Driver Station answers, field and enabled say nothing. */
    @Test
    void itIsTheFirstContactThatCounts() {
        for (boolean said : new boolean[] {false, true}) {
            restart = new RestartHeading();
            for (int i = 0; i < 100; i++) {
                now += 1.0;
                restart.update(now, false, said, said);
            }
            assertEquals(State.BOOTING, restart.state());
            solves(15, 40.0);
            assertTurns(40.0);
        }
    }

    @Test
    void solvesFromBeforeTheFirstContactDoNotCount() {
        for (int i = 0; i < 15; i++) {
            now += TICK;
            restart.update(now, false, false, false);
            restart.addSample(now, 1.0, 0.0);
        }
        // The same moments once more, with others, all late: they arrive in the loop of the first contact.
        double contact = now + TICK;
        loop();
        for (int i = 0; i <= 15; i++) {
            restart.addSample(contact - 0.05 * i, 1.0, 0.0);
        }
        restart.addSample(contact + 0.01, 1.0, 0.0); // from a clock that is ahead
        assertNone("all taken before");
        solves(9, 30.0);
        assertNone("only nine since");
        solves(3, 30.0);
        assertTurns(30.0);
    }

    @Test
    void aDisabledMomentOrALostStationAfterwardsChangesNothing() {
        loop();
        restart.update(now, true, true, false);
        restart.update(now, false, false, false);
        assertEquals(State.WATCHING, restart.state());
        solves(15, 40.0);
        assertTurns(40.0);
    }

    @Test
    void itTakesTenSolves() {
        loop();
        double start = now;
        for (int i = 0; i < 9; i++) {
            solveAt(start + 0.01 + 0.07 * i);
            assertNone("solve " + i);
        }
        solveAt(start + 0.66);
        assertTurns(Math.toDegrees(0.5));
    }

    /** One old solve and many cameras in one instant are two moments, not ten. */
    @Test
    void solvesOfTheSameMomentCountOnce() {
        for (double apart : new double[] {0.0, 0.014, 0.016}) {
            restart = new RestartHeading();
            loop();
            double start = now;
            for (int moment = 0; moment < 5; moment++) {
                solveAt(start + 0.01 + 0.13 * moment);
                solveAt(start + 0.01 + 0.13 * moment + apart);
            }
            assertEquals(apart > 0.015, restart.correction().isPresent(), apart + " s apart");
        }
    }

    /** Ten solves can come quickly, all of the same bad moment. */
    @Test
    void itTakesHalfASecond() {
        loop();
        double first = now + 0.01;
        for (int i = 0; i < 20; i++) {
            solveAt(first + 0.49 * i / 19);
        }
        assertNone("0.49 s");
        solveAt(first + 0.51);
        assertTurns(Math.toDegrees(0.5));
    }

    @Test
    void solvesOlderThanASecondAreForgotten() {
        for (double age : new double[] {0.99, 1.01}) {
            restart = new RestartHeading();
            loop();
            double start = now + 0.01;
            solveAt(start);
            for (int i = 0; i < 9; i++) {
                solveAt(start + 0.2 + 0.08 * i);
            }
            restart.update(start + age, true, true, true);
            assertEquals(age < 1.0, restart.correction().isPresent(), "the tenth is " + age + " s old");
        }
    }

    @Test
    void solvesThatDisagreeDoNotCorrect() {
        for (double off : new double[] {2.05, -2.05, 180.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            restart = new RestartHeading();
            solves(7, 90.0);
            solves(1, 90.0 + off);
            solves(7, 90.0);
            assertNone("one is off by " + off);
            solves(21, 90.0); // it has left the window
            assertTurns(90.0);
        }
    }

    @Test
    void theMiddleOfSolvesThatNearlyAgreeIsUsed() {
        solves(5, 91.95);
        solves(6, 90.0);
        solves(5, 88.05);
        assertTurns(90.0);
    }

    @Test
    void itStopsHalfAMinuteAfterTheRestart() {
        loop();
        double start = now;
        now = start + 29.0;
        solves(19, 90.0);
        assertEquals(State.WATCHING, restart.state());
        restart.update(start + 30.01, true, true, true);
        assertEquals(State.DONE, restart.state());
        assertNone("too late");
    }

    @Test
    void theDriversOwnResetWins() {
        solves(15, 90.0);
        restart.driverSetHeading();
        assertEquals(State.DONE, restart.state());
        solves(30, 90.0);
        assertNone("the driver set it");
    }

    /** An auto that starts over sets a heading too, and after a restart it is wrong as well. */
    @Test
    void anAutoResetOnlyStartsTheViewsOver() {
        solves(15, 90.0);
        restart.startOver();
        assertNone("measured against the heading before it");
        solves(9, -20.0);
        assertNone("nine since");
        solves(3, -20.0);
        assertTurns(-20.0);
    }

    /** The first loop can already bring both the restart and the driver's reset. */
    @Test
    void theDriversOwnResetWinsInTheFirstLoopToo() {
        loop();
        restart.driverSetHeading();
        solves(30, 90.0);
        assertNone("the driver set it");

        restart = new RestartHeading();
        restart.driverSetHeading();
        solves(30, 90.0);
        assertNone("the driver set it");
    }

    @Test
    void aPictureCountsByItsAgeWhenItArrives() {
        for (double age : new double[] {0.99, 1.01}) {
            restart = new RestartHeading();
            for (int i = 0; i < 15; i++) {
                loop();
            }
            solves(9, 30.0); // over 0.4 s
            restart.addSample(now - age, Math.toRadians(30.0), 0.0);
            assertEquals(age < 1.0, restart.correction().isPresent(), age + " s old");
        }
    }

    /** What was seen before the views started over can still be on its way. */
    @Test
    void aPictureFromBeforeAFreshStartNeverCounts() {
        solves(5, 30.0);
        restart.startOver();
        double fresh = now;
        loop();
        loop();
        solves(9, 30.0); // with one from the start over 0.55 s
        restart.addSample(fresh - 0.1, Math.toRadians(30.0), 0.0);
        restart.addSample(fresh, Math.toRadians(30.0), 0.0);
        assertNone("taken before");
        restart.addSample(fresh + 0.001, Math.toRadians(30.0), 0.0);
        assertTurns(30.0);
    }

    /** A camera clock that is ahead makes nothing count sooner, and one that is far ahead is wrong. */
    @Test
    void aPictureIsNeverFromLaterThanNow() {
        for (double ahead : new double[] {0.019, 0.021}) {
            restart = new RestartHeading();
            loop();
            double start = now;
            for (int i = 0; i <= 10; i++) {
                now = start + 0.01 + 0.049 * i; // over 0.49 s
                restart.update(now, true, true, true);
                restart.addSample(now + (i == 10 ? ahead : 0.0), 0.5, 0.0);
            }
            assertNone("0.49 s, whatever the camera says");
            now += 0.02;
            restart.update(now, true, true, true);
            restart.addSample(now + ahead, 0.5, 0.0);
            assertEquals(ahead < 0.02, restart.correction().isPresent(), ahead + " s ahead");
        }
    }

    @Test
    void whatTheDriverStationSaysIsLogged() {
        for (int one = 0; one < 3; one++) {
            RestartInputs logged = new RestartInputs();
            logged.dsAttached = one == 0;
            logged.fmsAttached = one == 1;
            logged.enabled = one == 2;
            LogTable table = new LogTable(0);
            logged.toLog(table);
            RestartInputs replayed = new RestartInputs();
            replayed.dsAttached = one != 0;
            replayed.fmsAttached = one != 1;
            replayed.enabled = one != 2;
            replayed.fromLog(table);
            assertEquals(one == 0, replayed.dsAttached);
            assertEquals(one == 1, replayed.fmsAttached);
            assertEquals(one == 2, replayed.enabled);
        }
    }
}
