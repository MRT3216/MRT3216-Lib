// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;

/**
 * Decides when an auto must not run, and why. The robot then stands still until teleop, and keeps its
 * position and heading:
 *
 * <ul>
 *   <li>On a field, an auto runs once per match. If the field cuts out during auto and comes back,
 *       starting over would put the robot's position and heading back to the starting line.
 *   <li>An auto needs to know its alliance: a missing one counts as blue, which sends a red robot the
 *       wrong way. If the alliance changes while the auto runs, the auto stops.
 * </ul>
 *
 * <p>Off a field an auto starts over every time, because someone is there to put the robot back.
 *
 * <p>A new match is another match number, or any auto after teleop, as some fields send no number. A number
 * that is missing or only comes later says nothing: after a reconnect it can come after the enable. After
 * a restart of the robot code nothing is known of an earlier auto.
 *
 * <p>Pure: fed values, no Driver Station, so it is unit tested.
 */
final class AutoGuard {
    static final String ALREADY_RAN =
            "Auto stands still: it already ran in this match and was cut off. Teleop works as usual.";
    static final String NO_ALLIANCE =
            "Auto stands still: the Driver Station does not say which alliance we are.";
    static final String ALLIANCE_CHANGED = "Auto stopped: the alliance changed while it ran.";

    /** The match in which an auto ran: empty if its number is not known, null if none ran. */
    private String ranIn = null;
    /** The alliance the running auto started with; empty when none runs. */
    private Optional<Alliance> startedAs = Optional.empty();

    /**
     * Call when auto is enabled.
     *
     * @param onField whether the field is connected
     * @param matchKey identifies the match, or empty while its number is not known
     * @param mayRepeat true for a robot that wants its auto to start over on a field too
     * @return why the auto must not run, or empty if it may
     */
    Optional<String> start(
            boolean onField, String matchKey, Optional<Alliance> alliance, boolean mayRepeat) {
        startedAs = Optional.empty();
        boolean anotherMatch =
                ranIn == null || !ranIn.isEmpty() && !matchKey.isEmpty() && !ranIn.equals(matchKey);
        if (onField && !mayRepeat && !anotherMatch) {
            return Optional.of(ALREADY_RAN);
        }
        if (alliance.isEmpty()) {
            return Optional.of(NO_ALLIANCE);
        }
        startedAs = alliance;
        ranIn = onField ? matchKey : null;
        return Optional.empty();
    }

    /**
     * Call every loop in which auto is enabled, before its commands run.
     *
     * @return why the auto that runs must stop now, or empty
     */
    Optional<String> check(boolean onField, String matchKey, Optional<Alliance> alliance) {
        if (startedAs.isEmpty()) {
            return Optional.empty();
        }
        if (onField && !matchKey.isEmpty()) {
            ranIn = matchKey; // the number can come after the auto started
        }
        if (alliance.equals(startedAs)) {
            return Optional.empty();
        }
        startedAs = Optional.empty();
        return Optional.of(ALLIANCE_CHANGED);
    }

    /** Call when teleop is enabled: the next auto belongs to another match. */
    void teleopStarted() {
        ranIn = null;
    }
}
