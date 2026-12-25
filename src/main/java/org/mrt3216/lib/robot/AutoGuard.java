// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import java.util.HashSet;
import java.util.Optional;
import java.util.Set;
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
 * <p>Off a field an auto starts over every time, because someone is there to put the robot back. The Driver
 * Station can be late to say that the field is there, at the first enable or after a reconnect. So the field
 * counts from the start of an auto until {@link #FIELD_SECS} after it, and for as long after an auto on a
 * field a missing field does not count. An enable in which auto stood still does not make that longer.
 *
 * <p>Known limit: an auto during which the field was never seen looks like practice. If the field is also
 * late at the next enable, the auto starts over. Only an auto that waits for the field first could tell the
 * two apart, and that would hold up every practice.
 *
 * <p>A new match is another match number, or any auto after teleop, as some fields send no number. The
 * numbers seen while the auto's command ran are its match; if there were none, the first one in the {@link
 * #FIELD_SECS} after it is, and without that only teleop allows the next auto. A
 * number that is missing, or that comes without the field, says nothing. After a restart of the robot code nothing is known of an earlier auto.
 *
 * <p>Pure: fed values, no Driver Station, so it is unit tested.
 */
final class AutoGuard {
    static final String ALREADY_RAN =
            "Auto stands still: it already ran in this match. Teleop works, and allows the next auto.";
    static final String NO_ALLIANCE =
            "Auto stands still: the Driver Station does not say which alliance we are.";
    static final String ALLIANCE_CHANGED = "Auto stopped: the alliance changed while it ran.";
    static final String REFUSED =
            "Auto did not start: another command that runs does not give way to it.";

    /** Longer than any auto, so an auto that is enabled again in the same match is within it. */
    static final double FIELD_SECS = 30.0;

    /**
     * What the robot knows in one loop.
     *
     * @param now robot time, seconds
     * @param autoEnabled whether auto is enabled
     * @param onField whether the field is connected
     * @param matchKey identifies the match, or empty while its number is not known
     * @param alliance our alliance, or empty while it is not known
     */
    record Loop(
            double now,
            boolean autoEnabled,
            boolean onField,
            String matchKey,
            Optional<Alliance> alliance) {}

    /** When auto was last enabled with the last auto that started, seconds; NaN if there is none. */
    private double lastAutoSecs = Double.NaN;
    /** Whether auto is still in the enable in which the last auto started. */
    private boolean sameEnable = false;
    /** Whether the last auto was on a field, and the match numbers that belong to it. */
    private boolean ranOnField = false;

    private final Set<String> ranIn = new HashSet<>();
    /** The alliance the last auto started with. */
    private Optional<Alliance> startedAs = Optional.empty();

    /**
     * Call in the loop in which auto is enabled, before its command is made.
     *
     * @param mayRepeat true for a robot that wants its auto to start over on a field too
     * @return why the auto must not run, or empty if it may
     */
    Optional<String> enabled(Loop loop, boolean mayRepeat) {
        sameEnable = false;
        noteField(loop, false); // the field can come in this very loop
        // Without the field the number can be an old one, so it says nothing.
        String matchKey = loop.onField() ? loop.matchKey() : "";
        boolean sameMatch =
                ranOnField
                        && (ranIn.isEmpty()
                                || matchKey.isEmpty()
                                || ranIn.contains(matchKey));
        if (sameMatch && (loop.onField() || justRan(loop)) && !mayRepeat) {
            return Optional.of(ALREADY_RAN);
        }
        return loop.alliance().isEmpty() ? Optional.of(NO_ALLIANCE) : Optional.empty();
    }

    /** Call when an auto really started: any other enable does not use up the match's auto. */
    void started(Loop loop) {
        sameEnable = true;
        lastAutoSecs = loop.now();
        ranOnField = false;
        ranIn.clear();
        startedAs = loop.alliance();
    }

    /**
     * Call every loop, enabled or not, before the commands run.
     *
     * @param running whether the auto's command runs. It never may outside auto.
     * @return why it must stop now, or empty
     */
    Optional<String> check(Loop loop, boolean running) {
        if (sameEnable && loop.autoEnabled()) {
            lastAutoSecs = loop.now();
        }
        noteField(loop, running);
        return running && !loop.alliance().equals(startedAs)
                ? Optional.of(ALLIANCE_CHANGED)
                : Optional.empty();
    }

    private boolean justRan(Loop loop) {
        return loop.now() - lastAutoSecs <= FIELD_SECS;
    }

    private void noteField(Loop loop, boolean running) {
        if (loop.onField() && justRan(loop)) {
            ranOnField = true;
            if (!loop.matchKey().isEmpty() && (running || ranIn.isEmpty())) {
                ranIn.add(loop.matchKey());
            }
        }
    }

    /** Call when teleop is enabled: the next auto belongs to another match. */
    void teleopStarted() {
        lastAutoSecs = Double.NaN;
        ranOnField = false;
    }
}
