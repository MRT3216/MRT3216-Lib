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

    /** The first loops can come before the match number does. */
    @Test
    void aMatchNumberThatComesDuringTheAutoIsStillTheSameMatch() {
        assertEquals(MAY_RUN, guard.start(true, "", RED, false));
        assertEquals(MAY_RUN, guard.check(true, "Q12", RED));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), guard.start(true, "Q12", RED, false));
        assertEquals(MAY_RUN, guard.start(true, "Q13", RED, false));
    }

    /** An auto that stands still has nothing to stop, so its own reason stays. */
    @Test
    void aHeldAutoIsNotReportedAsStopped() {
        guard.start(true, "Q12", RED, false);
        guard.start(true, "Q12", RED, false);
        assertEquals(Optional.empty(), guard.check(true, "Q12", Optional.of(Alliance.BLUE)));
    }

    /** The field is what is lost in a cut: the match number seen meanwhile means nothing. */
    @Test
    void theMatchNumberOnlyCountsWithTheFieldConnected() {
        assertEquals(MAY_RUN, guard.start(true, "Q12", RED, false));
        assertEquals(MAY_RUN, guard.check(false, "Q99", RED));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), guard.start(true, "Q12", RED, false));
    }

    /** An auto practiced off the field does not use up the one in the match, whatever its number. */
    @Test
    void anAutoOffTheFieldDoesNotCount() {
        assertEquals(MAY_RUN, guard.start(false, "Q12", RED, false));
        assertEquals(MAY_RUN, guard.check(false, "Q12", RED));
        assertEquals(MAY_RUN, guard.start(true, "Q12", RED, false));
    }

    /** After a reconnect the field can enable the robot before it has sent the match number again. */
    @Test
    void aMissingMatchNumberIsNoOtherMatch() {
        assertEquals(MAY_RUN, guard.start(true, "Q12", RED, false));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), guard.start(true, "", RED, false));
        assertEquals(MAY_RUN, guard.check(true, "", RED));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), guard.start(true, "Q12", RED, false));
        assertEquals(MAY_RUN, guard.start(true, "Q13", RED, false));
        assertEquals(MAY_RUN, guard.check(true, "", RED)); // lost while it runs
        assertEquals(MAY_RUN, guard.start(true, "Q14", RED, false));

        guard.teleopStarted();
        assertEquals(MAY_RUN, guard.start(true, "", RED, false));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), guard.start(true, "", RED, false));
        assertEquals(Optional.of(AutoGuard.ALREADY_RAN), guard.start(true, "Q12", RED, false));
    }

    /** The pit crew takes the robot off the field after a match that never got to teleop. */
    @Test
    void offTheFieldItStartsOverEvenWithTheSameNumber() {
        assertEquals(MAY_RUN, guard.start(true, "Q12", RED, false));
        assertEquals(MAY_RUN, guard.start(false, "Q12", RED, false));
        assertEquals(MAY_RUN, guard.start(false, "Q12", RED, false));
    }

    @Test
    void aRobotStandsStillUnlessItSaysOtherwise() {
        RobotBody body = () -> null;
        assertFalse(body.repeatsAutoInMatch());
    }

    @Test
    void aStoppedAutoIsReportedOnceAndNotStoppedAgain() {
        guard.start(true, "Q12", RED, false);
        assertEquals(
                Optional.of(AutoGuard.ALLIANCE_CHANGED), guard.check(true, "Q12", Optional.empty()));
        assertEquals(Optional.empty(), guard.check(true, "Q12", Optional.of(Alliance.BLUE)));
    }
}
