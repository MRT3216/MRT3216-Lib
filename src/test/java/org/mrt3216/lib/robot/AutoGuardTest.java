// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;

/** What {@link AutoRunsOnceTest} cannot reach on a whole robot. */
class AutoGuardTest {
    private static final Optional<Alliance> RED = Optional.of(Alliance.RED);
    private static final Optional<String> MAY_RUN = Optional.empty();

    private final AutoGuard guard = new AutoGuard();
    private double now = 100.0;

    private AutoGuard.Loop loop(
            boolean enabled, boolean onField, String matchKey, Optional<Alliance> alliance) {
        return new AutoGuard.Loop(now, enabled, onField, matchKey, alliance);
    }

    /** As the robot does: the auto starts when it may. */
    private Optional<String> enable(
            boolean onField, String matchKey, Optional<Alliance> alliance, boolean mayRepeat) {
        AutoGuard.Loop loop = loop(true, onField, matchKey, alliance);
        Optional<String> held = guard.enabled(loop, mayRepeat);
        if (held.isEmpty()) {
            guard.started(loop);
            assertEquals(MAY_RUN, guard.check(loop, true));
        }
        return held;
    }

    /** A loop in which the auto runs. */
    private Optional<String> check(boolean onField, String matchKey, Optional<Alliance> alliance) {
        return guard.check(loop(true, onField, matchKey, alliance), true);
    }

    /** The first loops can come before the match number does. */
    @Test
    void aMatchNumberThatComesDuringTheAutoIsStillTheSameMatch() {
        assertEquals(MAY_RUN, enable(true, "", RED, false));
        assertEquals(MAY_RUN, check(true, "Q12", RED));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, "Q12", RED, false));
        assertEquals(MAY_RUN, enable(true, "Q13", RED, false));
    }

    /** An auto that stands still has nothing to stop, so its own reason stays. */
    @Test
    void aHeldAutoIsNotReportedAsStopped() {
        enable(true, "Q12", RED, false);
        enable(true, "Q12", RED, false);
        assertEquals(
                Optional.empty(),
                guard.check(loop(true, true, "Q12", Optional.of(Alliance.BLUE)), false));
    }

    /** The field is what is lost in a cut: the match number seen meanwhile means nothing. */
    @Test
    void theMatchNumberOnlyCountsWithTheFieldConnected() {
        assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
        assertEquals(MAY_RUN, check(false, "Q99", RED));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, "Q12", RED, false));
    }

    /** An auto practiced off the field does not use up the one in the match, whatever its number. */
    @Test
    void anAutoOffTheFieldDoesNotCount() {
        assertEquals(MAY_RUN, enable(false, "Q12", RED, false));
        assertEquals(MAY_RUN, check(false, "Q12", RED));
        now += 30.1; // to carry the robot to the field
        assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
    }

    /** After a reconnect the field can enable the robot before it has sent the match number again. */
    @Test
    void aMissingMatchNumberIsNoOtherMatch() {
        assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, "", RED, false));
        assertEquals(MAY_RUN, check(true, "", RED));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, "Q12", RED, false));
        assertEquals(MAY_RUN, enable(true, "Q13", RED, false));
        assertEquals(MAY_RUN, check(true, "", RED)); // lost while it runs
        assertEquals(MAY_RUN, enable(true, "Q14", RED, false));

        guard.teleopStarted();
        assertEquals(MAY_RUN, enable(true, "", RED, false));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, "", RED, false));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, "Q12", RED, false));
    }

    /** The pit crew takes the robot off the field after a match that never got to teleop. */
    @Test
    void offTheFieldItStartsOverEvenWithTheSameNumber() {
        assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
        now += 31.0;
        assertEquals(MAY_RUN, enable(false, "Q12", RED, false));
        assertEquals(MAY_RUN, enable(false, "Q12", RED, false));

        // A match without a number, then practice in the pit: the next match is another one.
        guard.teleopStarted();
        assertEquals(MAY_RUN, enable(true, "", RED, false));
        now += 31.0;
        assertEquals(MAY_RUN, enable(false, "", RED, false));
        now += 31.0;
        assertEquals(MAY_RUN, enable(true, "Q14", RED, false));
    }

    /** The Driver Station enables the robot again before it says that the field is back. */
    @Test
    void aFieldThatIsMissingRightAfterAnAutoIsStillTheSameMatch() {
        for (String key : new String[] {"", "Q12"}) {
            guard.teleopStarted();
            now += 1000.0;
            assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
            now += 10.0;
            assertEquals(MAY_RUN, check(true, "Q12", RED));
            now += 4.0;
            assertEquals(MAY_RUN, check(false, "", RED)); // it is this moment that counts
            now += 29.9;
            assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(false, key, RED, false));
            assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, key, RED, false));
            assertEquals(MAY_RUN, enable(false, key, RED, true));
        }
        guard.teleopStarted();
        assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
        now += 1.0;
        assertEquals(
                Optional.of(AutoGuard.ALREADY_RAN),
                enable(false, "Q13", RED, false),
                "without the field the number may be an old one");
        assertEquals(MAY_RUN, enable(true, "Q13", RED, false), "another match");
        guard.teleopStarted();
        assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
        now += 1.0;
        guard.teleopStarted();
        assertEquals(MAY_RUN, enable(false, "Q12", RED, false), "after teleop");
    }

    /** The field can also be late at the first enable. */
    @Test
    void anAutoOnWhichTheFieldComesLateCounts() {
        for (String key : new String[] {"", "Q12"}) {
            guard.teleopStarted();
            assertEquals(MAY_RUN, enable(false, "", RED, false));
            assertEquals(MAY_RUN, check(true, key, RED));
            now += 100.0;
            assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(true, key, RED, false));
        }
    }

    /** A known limit: nothing said that there was a field, so it looks like practice. */
    @Test
    void aFieldThatIsLateAtBothEnablesIsNotRecognized() {
        assertEquals(MAY_RUN, enable(false, "", RED, false));
        now += 5.0;
        assertEquals(MAY_RUN, enable(false, "", RED, false), "it starts over");
        assertEquals(MAY_RUN, check(true, "Q12", RED));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(false, "", RED, false), "but once");
    }

    /** Else someone who practices after a match, and tries again and again, would never get an auto. */
    @Test
    void anEnableInWhichAutoStoodStillDoesNotCountAsAnAuto() {
        assertEquals(MAY_RUN, enable(true, "Q12", RED, false));
        now += 20.0;
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(false, "", RED, false));
        now += 9.9;
        assertEquals(MAY_RUN, guard.check(loop(true, false, "", RED), false));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), enable(false, "", RED, false));
        now += 0.2;
        assertEquals(MAY_RUN, enable(false, "", RED, false));
    }

    @Test
    void aRobotStandsStillUnlessItSaysOtherwise() {
        RobotBody body = () -> null;
        assertFalse(body.repeatsAutoInMatch());
    }
}
