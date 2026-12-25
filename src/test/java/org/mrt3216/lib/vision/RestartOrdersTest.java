// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.OptionalDouble;
import org.junit.jupiter.api.Test;

/**
 * Plays the events after a start of the robot code in every order, and compares each loop with {@link
 * Rule}, the same decision written a second time as a look back over everything that happened. {@link
 * VisionRecoveryTest} plays them on a whole drive and vision, against the same rule.
 */
class RestartOrdersTest {
    /** Who set the robot's heading since the loop before. */
    enum SetBy {
        NOBODY,
        /** The robot code's own start, or an auto. */
        CODE,
        DRIVER
    }

    /** One loop. {@code pictures} says when each picture that arrives in it was taken. */
    record Loop(
            double now,
            boolean station,
            boolean field,
            boolean enabled,
            SetBy setBy,
            boolean blocked,
            double[] pictures) {}

    /** When the heading is corrected, in the words of the class comments. */
    static final class Rule {
        private final List<Loop> loops = new ArrayList<>();
        private final boolean onlyWhileEnabled;
        private boolean corrected = false;

        Rule(boolean onlyWhileEnabled) {
            this.onlyWhileEnabled = onlyWhileEnabled;
        }

        /** Whether the heading is corrected in this loop. */
        boolean next(Loop loop) {
            loops.add(loop);
            boolean due = !corrected && isDue(loop.now());
            corrected |= due;
            return due;
        }

        private boolean isDue(double now) {
            int contact = 0;
            while (contact < loops.size() && !loops.get(contact).station()) {
                contact++;
            }
            if (contact == loops.size()) {
                return false; // nobody has said whether this is a match
            }
            Loop first = loops.get(contact);
            boolean restarted = first.field() && first.enabled();
            boolean driver = loops.stream().anyMatch(loop -> loop.setBy() == SetBy.DRIVER);
            if (!restarted || driver || now - first.now() > 30.0) {
                return false;
            }
            double fresh = first.now();
            for (Loop loop : loops) {
                if (loop.setBy() != SetBy.NOBODY || loop.blocked() || (onlyWhileEnabled && !loop.enabled())) {
                    fresh = Math.max(fresh, loop.now());
                }
            }
            List<Double> taken = new ArrayList<>();
            for (Loop loop : loops.subList(contact, loops.size())) {
                for (double stamp : loop.pictures()) {
                    if (stamp > loop.now() + 0.02) {
                        continue; // an error
                    }
                    double picture = Math.min(stamp, loop.now());
                    if (picture > fresh && now - picture <= 1.0) {
                        taken.add(picture);
                    }
                }
            }
            taken.sort(null);
            int moments = 0;
            double last = Double.NEGATIVE_INFINITY;
            for (double picture : taken) {
                if (picture - last >= 0.015) {
                    moments++;
                    last = picture;
                }
            }
            return moments >= 10 && taken.getLast() - taken.getFirst() >= 0.5;
        }
    }

    /** What happens for a third of a second. */
    private enum Phase {
        VIEWS,
        NO_VIEWS,
        /** The pictures of this phase arrive together in the next one that has views. */
        VIEWS_THAT_ARRIVE_LATE,
        /** The camera's clock is ahead by less than it may, or by more. */
        CLOCK_AHEAD,
        CLOCK_FAR_AHEAD,
        DISABLED,
        STATION_LOST,
        BLOCKED,
        DRIVER_SETS_HEADING,
        AUTO_SETS_HEADING,
        LONG_WAIT
    }

    private static final double TICK = 0.047;
    private static final int LOOPS_PER_PHASE = 7;

    /**
     * Every order of four phases, after each way to start: the station there at once or later, on a field
     * or not, enabled or not, and with a heading that was set before, by the code or by the driver.
     */
    @Test
    void everyOrderOfViewsAndEvents() {
        everyOrder(true);
        everyOrder(false);
    }

    private static void everyOrder(boolean onlyWhileEnabled) {
        Phase[] phases = Phase.values();
        int orders = (int) Math.pow(phases.length, 4);
        Map<Phase, Integer> correctedIn = new EnumMap<>(Phase.class);
        for (int start = 0; start < 24; start++) {
            boolean stationLater = start % 2 == 1;
            boolean field = start / 2 % 2 == 1;
            boolean enabled = start / 4 % 2 == 1;
            SetBy setBy = SetBy.values()[start / 8];
            for (int order = 0; order < orders; order++) {
                Player player = new Player(field, enabled, onlyWhileEnabled);
                if (stationLater) {
                    // Enough views for a correction, all on their way until the first contact.
                    player.loop(false, setBy, false, true);
                    player.playLate(14);
                    player.loop(true, SetBy.NOBODY, false, true);
                } else {
                    player.loop(true, setBy, false, true);
                }
                int rest = order;
                for (int i = 0; i < 4; i++) {
                    Phase phase = phases[rest % phases.length];
                    rest /= phases.length;
                    if (player.play(phase)) {
                        correctedIn.merge(phase, 1, Integer::sum);
                    }
                }
            }
        }
        // Views alone, or views that go on in these phases, are enough; without views never.
        assertTrue(correctedIn.get(Phase.VIEWS) > 1000, correctedIn.toString());
        assertTrue(correctedIn.get(Phase.CLOCK_AHEAD) > 1000, correctedIn.toString());
        assertEquals(onlyWhileEnabled, correctedIn.get(Phase.DISABLED) == null, correctedIn.toString());
        assertEquals(null, correctedIn.get(Phase.BLOCKED), correctedIn.toString());
    }

    /** Plays loops on {@link RestartHeading}, as {@link Vision} does. */
    private static final class Player {
        private static final double OFF_RAD = 0.7;

        private final RestartHeading restart = new RestartHeading();
        private final Rule rule;
        private final boolean onlyWhileEnabled;
        private final List<Double> onTheirWay = new ArrayList<>();
        private final boolean field;
        private boolean enabled;
        private double now = 100.0;
        /** When a picture says it was taken, against the loop in which it arrives. */
        private double stampSecs = -0.01;

        Player(boolean field, boolean enabled, boolean onlyWhileEnabled) {
            this.onlyWhileEnabled = onlyWhileEnabled;
            rule = new Rule(onlyWhileEnabled);
            this.field = field;
            this.enabled = enabled;
        }

        /** Loops without a station, whose pictures arrive later. */
        void playLate(int loops) {
            for (int i = 0; i < loops; i++) {
                onTheirWay.add(now + TICK - 0.01);
                loop(false, SetBy.NOBODY, false, false);
            }
        }

        /** Returns whether the heading was corrected. */
        boolean play(Phase phase) {
            if (phase == Phase.LONG_WAIT) {
                now += 30.0;
            }
            enabled = phase != Phase.DISABLED;
            boolean corrected = false;
            for (int i = 0; i < LOOPS_PER_PHASE; i++) {
                SetBy setBy =
                        i > 0
                                ? SetBy.NOBODY
                                : phase == Phase.DRIVER_SETS_HEADING
                                        ? SetBy.DRIVER
                                        : phase == Phase.AUTO_SETS_HEADING ? SetBy.CODE : SetBy.NOBODY;
                if (phase == Phase.VIEWS_THAT_ARRIVE_LATE) {
                    onTheirWay.add(now + TICK - 0.01);
                }
                stampSecs = phase == Phase.CLOCK_AHEAD ? 0.015 : phase == Phase.CLOCK_FAR_AHEAD ? 0.03 : -0.01;
                corrected |=
                        loop(
                                phase != Phase.STATION_LOST,
                                setBy,
                                phase == Phase.BLOCKED,
                                phase != Phase.NO_VIEWS && phase != Phase.VIEWS_THAT_ARRIVE_LATE);
            }
            return corrected;
        }

        boolean loop(boolean station, SetBy setBy, boolean blocked, boolean views) {
            now += TICK;
            List<Double> pictures = new ArrayList<>();
            if (views) {
                pictures.add(now + stampSecs);
                pictures.addAll(onTheirWay);
                onTheirWay.clear();
            }
            Loop loop =
                    new Loop(
                            now,
                            station,
                            field && station,
                            enabled && station,
                            setBy,
                            blocked,
                            pictures.stream().mapToDouble(Double::doubleValue).toArray());
            restart.update(now, loop.station(), loop.field(), loop.enabled(), onlyWhileEnabled);
            if (setBy == SetBy.DRIVER) {
                restart.driverSetHeading();
            }
            if (setBy != SetBy.NOBODY || blocked) {
                restart.startOver();
            }
            for (double picture : loop.pictures()) {
                restart.addSample(picture, OFF_RAD, 0.0);
            }
            OptionalDouble correction = restart.correction();
            if (correction.isPresent()) {
                restart.camerasSetHeading();
            }
            if (rule.next(loop) != correction.isPresent()) {
                throw new AssertionError(
                        "corrected: " + correction.isPresent() + ", against the rule, after " + rule.loops);
            }
            return correction.isPresent();
        }
    }
}
