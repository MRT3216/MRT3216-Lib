// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.OdometryGuard.Reject;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;

/**
 * Plays every mix of what the four modules can be in one sample, one after the other, and compares the
 * distance with the rule written a second time, as sets of modules: see {@link Robot#expect}.
 */
class OdometryOrdersTest {
    private static final double SAMPLE_SECS = 0.004;
    private static final double MAX_SPEED = 4.0;
    private static final Translation2d[] MODULES = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)
    };

    /** What one module can be in one sample. */
    private enum State {
        /** Good, with a new message. */
        HEARD,
        /** Good, but no message came since the last sample. */
        REPEATS,
        /** No message came in time. */
        LATE,
        /** It does not answer. */
        DEAD
    }

    private static final State[] ALL_HEARD = states(0, 3);

    /** A mix by its number: one digit for each module. */
    private static State[] states(int mix, int kinds) {
        State[] states = new State[4];
        for (int i = 0; i < 4; i++, mix /= kinds) {
            states[i] = State.values()[mix % kinds];
        }
        return states;
    }

    /** A robot that drives and turns evenly, its guard, and what the guard should say. */
    private static final class Robot {
        final OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        final double sampleSecs;
        final double[] speed = new double[4];
        final Rotation2d[] angle = new Rotation2d[4];
        final double[] reported = new double[4];
        /** Added to what a module says since its encoder started anew. */
        final double[] offset = new double[4];
        double time = 0.0;

        final boolean[] knows = new boolean[4];
        final boolean[] restarted = new boolean[4];
        double lastStep = 0.0;
        double drivenSecs = 0.0;
        double turnedRad = 0.0;
        final double turnRate;
        boolean lost = false;

        Robot(double metersPerSec, double radPerSec, double sampleSecs) {
            this.sampleSecs = sampleSecs;
            this.turnRate = radPerSec;
            for (int i = 0; i < 4; i++) {
                double x = metersPerSec - radPerSec * MODULES[i].getY();
                double y = radPerSec * MODULES[i].getX();
                speed[i] = Math.hypot(x, y);
                angle[i] = new Rotation2d(Math.atan2(y, x));
            }
        }

        /** An encoder that starts anew: the next message of the module is far from the last one. */
        void restart(int module) {
            offset[module] -= 2.0;
            restarted[module] = true;
        }

        void sample(State[] states) {
            time += sampleSecs;
            boolean[] answering = new boolean[4];
            boolean[] late = new boolean[4];
            boolean[] isNew = new boolean[4];
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            for (int i = 0; i < 4; i++) {
                answering[i] = states[i] == State.HEARD || states[i] == State.REPEATS;
                late[i] = states[i] == State.LATE;
                isNew[i] = states[i] == State.HEARD;
                if (isNew[i]) {
                    reported[i] = speed[i] * time + offset[i];
                }
                raw[i] = new SwerveModulePosition(reported[i], angle[i]);
            }
            guard.update(time, answering, late, isNew, raw);
            turnedRad += guard.headingChangeRad();
            for (int i = 0; i < 4; i++) {
                assertEquals(late[i], guard.reject(i) == Reject.LATE, "late has its own name");
            }
            expect(states);
        }

        /**
         * The rule: a module knows how far it went since the last counted step, unless it died or its
         * encoder started anew since. While two know, nothing may get lost, and a step counts as soon as
         * two of them are heard. With fewer, the time since the last step is lost, once.
         */
        void expect(State[] states) {
            int know = 0;
            int heard = 0;
            for (int i = 0; i < 4; i++) {
                boolean anew = states[i] == State.HEARD && restarted[i];
                knows[i] &= states[i] != State.DEAD && !anew;
                restarted[i] &= !anew;
                know += knows[i] ? 1 : 0;
                heard += knows[i] && states[i] == State.HEARD ? 1 : 0;
            }
            lost = know < 2;
            if (!lost && heard < 2) {
                return; // wait
            }
            drivenSecs += lost ? 0.0 : time - lastStep;
            lastStep = time;
            for (int i = 0; i < 4; i++) {
                knows[i] = (knows[i] && !lost) || states[i] == State.HEARD;
            }
        }

        void check(String what) {
            assertEquals(lost, guard.isHolding(), "the alert, " + what);
            assertEquals(turnRate * drivenSecs, turnedRad, 1e-6, "turned, " + what);
            SwerveModulePosition[] now = guard.positions();
            for (int i = 0; i < 4; i++) {
                assertEquals(speed[i] * drivenSecs, now[i].distance, 1e-6, i + ", " + what);
            }
        }

        void samples(int count, State[] states, String what) {
            for (int i = 0; i < count; i++) {
                sample(states);
                check(i + " of " + what);
            }
        }
    }

    /** Every mix of three states after every other one, straight on and while turning. */
    @Test
    void whileNoModuleDiesNothingIsLost() {
        for (double turn : new double[] {0.0, 2.0}) {
            for (int first = 1; first < 81; first++) {
                for (int second = 0; second < 81; second++) {
                    for (int length = 1; length <= 9; length++) {
                        Robot robot = new Robot(3.0, turn, SAMPLE_SECS);
                        String what = first + " for " + length + ", then " + second + ", turning " + turn;
                        robot.samples(12, ALL_HEARD, what);
                        robot.samples(length, states(first, 3), what);
                        robot.samples(2, states(second, 3), what);
                        robot.samples(3, ALL_HEARD, what);
                        double all = robot.time - SAMPLE_SECS; // the first sample is only the baseline
                        assertEquals(all, robot.drivenSecs, 1e-9, what);
                    }
                }
            }
        }
    }

    /** The same with dead modules, and with one encoder that starts anew before or during it. */
    @Test
    void onlyWithFewerThanTwoModulesIsAnythingLost() {
        for (int first = 1; first < 256; first++) {
            for (int second = 0; second < 256; second++) {
                for (int length : new int[] {1, 3, 8}) {
                    for (int anew = -1; anew < 2; anew++) {
                        Robot robot = new Robot(3.0, 2.0, SAMPLE_SECS);
                        String what = first + " for " + length + ", then " + second + ", anew " + anew;
                        robot.samples(12, ALL_HEARD, what);
                        if (anew == 0) {
                            robot.restart(1);
                        }
                        robot.samples(length, states(first, 4), what);
                        if (anew == 1) {
                            robot.restart(1);
                        }
                        robot.samples(2, states(second, 4), what);
                        robot.samples(3, ALL_HEARD, what);
                    }
                }
            }
        }
    }

    /**
     * Longer orders, at random but the same in every run, at other sample rates. Slow enough that the
     * step after a pause passes the normal limit: right after all was lost no wheel's speed is known.
     */
    @Test
    void longOrdersFollowTheRuleToo() {
        Random random = new Random(3216);
        for (int run = 0; run < 20_000; run++) {
            double sampleSecs = new double[] {0.004, 0.01, 0.02}[run % 3];
            Robot robot = new Robot(0.5 + 0.4 * (run % 4), run % 5 * 0.5 - 1.0, sampleSecs);
            StringBuilder what = new StringBuilder("run " + run + ":");
            robot.samples((int) (0.05 / sampleSecs) + 2, ALL_HEARD, what.toString());
            for (int part = 0; part < 8; part++) {
                int mix = random.nextInt(random.nextBoolean() ? 81 : 256);
                int length = 1 + random.nextInt(3);
                boolean dead = random.nextInt(4) == 0;
                State[] states = states(dead ? mix : mix % 81, dead ? 4 : 3);
                if (random.nextInt(8) == 0) {
                    robot.restart(random.nextInt(4));
                }
                what.append(' ').append(Arrays.toString(states)).append(length);
                for (int i = 0; i < length; i++) {
                    robot.sample(states);
                    if (robot.time - robot.lastStep > OdometryGuard.MAX_PAUSE_SECS - 2 * sampleSecs - 1e-9) {
                        robot.sample(ALL_HEARD); // a longer pause is marked as dead
                    }
                    robot.check(what.toString());
                }
            }
        }
    }

    /**
     * Messages that arrive late with what the wheel said some samples ago, right before a pause: the
     * distance comes with a later one. Known limit: when they say that the wheels stand still, or almost,
     * and the pause after them is long, that looks like a stop and a jump. Then the alert is on.
     */
    @Test
    void outdatedMessagesLoseNothing() {
        for (int old = 1; old <= 3; old++) {
            for (int which = 1; which < 16; which++) {
                for (int before = 0; before <= 3; before++) {
                    for (int pause = 0; pause <= 9 - before; pause++) {
                        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
                        double[] reported = new double[4];
                        int end = 20 + before + 1 + pause;
                        boolean alert = false;
                        for (int sample = 1; sample <= end + 5; sample++) {
                            boolean outdated = sample == 20 + before;
                            boolean heard = sample < 20 || sample > end;
                            boolean[] isNew = new boolean[4];
                            SwerveModulePosition[] raw = new SwerveModulePosition[4];
                            for (int i = 0; i < 4; i++) {
                                isNew[i] = heard || (outdated && (which >> i & 1) == 1);
                                if (isNew[i]) {
                                    int from = outdated ? Math.max(19, sample - old) : sample;
                                    reported[i] = 4.0 * SAMPLE_SECS * from;
                                }
                                raw[i] = new SwerveModulePosition(reported[i], Rotation2d.ZERO);
                            }
                            guard.update(
                                    sample * SAMPLE_SECS,
                                    new boolean[] {true, true, true, true},
                                    new boolean[4],
                                    isNew,
                                    raw);
                            alert |= sample > 1 && guard.isHolding();
                        }
                        // Up to 7 samples at this speed pass the normal limit, whatever the speed was
                        assertTrue(!alert || pause + 2 + old > 7, "lost: " + old + ", " + pause);
                        for (int i = 0; i < 4 && !alert; i++) {
                            assertEquals(
                                    4.0 * SAMPLE_SECS * (end + 4),
                                    guard.positions()[i].distance,
                                    1e-6,
                                    old + " old, " + which + ", " + before + ", " + pause);
                        }
                    }
                }
            }
        }
    }

    /**
     * Two modules say an old steering angle, because no message of theirs came, or only one of the drive
     * motor. Where they went is what the two others say, not what the old angle says.
     */
    @Test
    void anOldSteeringAngleMovesNothing() {
        for (boolean late : new boolean[] {false, true}) {
            OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
            for (int sample = 1; sample <= 20; sample++) {
                boolean old = sample > 10;
                SwerveModulePosition[] raw = new SwerveModulePosition[4];
                for (int i = 0; i < 4; i++) {
                    // The robot drives ahead; from sample 11 on two of them say an angle that is not true
                    Rotation2d angle = old && i >= 2 ? Rotation2d.fromDegrees(-90.0) : Rotation2d.ZERO;
                    raw[i] = new SwerveModulePosition(0.016 * (late || !old || i < 2 ? sample : 10), angle);
                }
                boolean good = !(old && late);
                guard.update(
                        sample * SAMPLE_SECS,
                        new boolean[] {true, true, good, good},
                        new boolean[] {false, false, !good, !good},
                        new boolean[] {true, true, late || !old, late || !old},
                        raw);
                assertEquals(0.0, guard.headingChangeRad(), 1e-9);
                for (int i = 0; i < 4; i++) {
                    SwerveModulePosition now = guard.positions()[i];
                    assertEquals(0.016 * (sample - 1), now.distance, 1e-9, i + " at " + sample);
                    assertEquals(0.0, now.angle.getRadians(), 1e-9, i + " at " + sample);
                }
            }
        }
    }

    /**
     * An encoder that jumps while two others are heard: what counts of it is never more than the limit
     * of a single normal step (0.12 m), whoever is silent and for how long.
     */
    @Test
    void whileTwoAreHeardAJumpGetsNoMoreRoomThanEver() {
        for (int silent = 1; silent <= 12; silent++) {
            for (double sampleSecs : new double[] {0.004, 0.01, 0.014}) {
                for (double jump : new double[] {-0.15, -0.121, -0.119, 0.119, 0.121, 0.15, 0.3}) {
                    Robot robot = new Robot(4.0, 0.0, sampleSecs);
                    for (int i = 0; i < 20; i++) {
                        robot.sample(ALL_HEARD);
                    }
                    State[] alone = {State.REPEATS, State.HEARD, State.HEARD, State.REPEATS};
                    for (int i = 0; i < silent; i++) {
                        robot.sample(alone);
                    }
                    robot.offset[0] = jump;
                    robot.sample(ALL_HEARD);
                    // The step itself, 4 m/s for one sample, is part of what may not be too long
                    double step = 4.0 * sampleSecs + jump;
                    boolean tooFar = Math.abs(step) > 0.12;
                    String what = silent + " samples of " + sampleSecs + ", " + jump;
                    assertEquals(tooFar ? Reject.JUMP : Reject.NONE, robot.guard.reject(0), what);
                    double off = robot.guard.positions()[1].distance - 4.0 * (robot.time - sampleSecs);
                    assertTrue(Math.abs(off) < 1e-6 || !tooFar, what);
                }
            }
        }
    }
}
