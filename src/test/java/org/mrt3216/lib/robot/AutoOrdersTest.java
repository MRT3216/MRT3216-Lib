// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.Command.InterruptionBehavior;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Plays the events around an auto in every order, one set per loop, and compares each loop with {@link
 * Rule}, the same decision written a second time as a look back over everything that happened.
 */
class AutoOrdersTest {
    enum Mode {
        DISABLED,
        AUTO,
        TELEOP,
        UTILITY
    }

    /** What the auto of the robot does when it is started. */
    enum Kind {
        RUNS,
        FINISHES,
        ENDS_AT_ONCE,
        REFUSED,
        NONE
    }

    private static final Optional<Alliance> RED = Optional.of(Alliance.RED);
    private static final Optional<Alliance> BLUE = Optional.of(Alliance.BLUE);

    record Step(
            double now,
            Mode mode,
            boolean onField,
            String number,
            Optional<Alliance> alliance,
            Kind kind) {}

    /** The rule for when an auto runs, in the words of the README. */
    private static final class Rule {
        private final List<Step> steps = new ArrayList<>();
        private final List<Boolean> ran = new ArrayList<>();
        private int lastStart = -1;
        private int stepsLeft = 0;
        int starts = 0;
        boolean running = false;
        String held = "";

        void next(Step step) {
            boolean enabling =
                    step.mode() == Mode.AUTO
                            && (steps.isEmpty() || steps.getLast().mode() != Mode.AUTO);
            steps.add(step);
            switch (step.mode()) {
                case AUTO -> {
                    if (enabling) {
                        running = false;
                        enable(step);
                    }
                    if (running && !step.alliance().equals(steps.get(lastStart).alliance())) {
                        running = false;
                        held = AutoGuard.ALLIANCE_CHANGED;
                    }
                }
                case DISABLED -> {
                    running = false;
                    if (held.isEmpty() || held.equals(AutoGuard.NO_ALLIANCE)) {
                        held = step.alliance().isEmpty() ? AutoGuard.NO_ALLIANCE : "";
                    }
                }
                case TELEOP -> {
                    running = false;
                    held = "";
                    lastStart = -1; // the next auto belongs to another match
                }
                case UTILITY -> {
                    running = false;
                    held = "";
                }
            }
            ran.add(running);
            if (running && steps.get(lastStart).kind() == Kind.FINISHES && --stepsLeft == 0) {
                running = false;
            }
        }

        private void enable(Step step) {
            if (alreadyRanInThisMatch(step)) {
                held = AutoGuard.ALREADY_RAN;
            } else if (step.alliance().isEmpty()) {
                held = AutoGuard.NO_ALLIANCE;
            } else if (step.kind() == Kind.REFUSED) {
                held = AutoGuard.REFUSED;
            } else {
                held = "";
                if (step.kind() != Kind.NONE) {
                    starts++;
                    lastStart = steps.size() - 1;
                    running = step.kind() != Kind.ENDS_AT_ONCE;
                    stepsLeft = 2;
                }
            }
        }

        private boolean alreadyRanInThisMatch(Step step) {
            if (lastStart < 0) {
                return false;
            }
            int end = lastStart;
            while (steps.get(end + 1).mode() == Mode.AUTO && end + 1 < steps.size() - 1) {
                end++;
            }
            double over = steps.get(end).now();
            boolean wasOnField = false;
            Set<String> whileItRan = new HashSet<>();
            String firstAfter = "";
            for (int i = lastStart; i < steps.size(); i++) {
                Step seen = steps.get(i);
                if (!seen.onField() || seen.now() - over > 30.0) {
                    continue;
                }
                wasOnField = true;
                if (i < ran.size() && ran.get(i)) {
                    whileItRan.add(seen.number());
                } else if (firstAfter.isEmpty()) {
                    firstAfter = seen.number();
                }
            }
            whileItRan.remove("");
            Set<String> numbers = whileItRan.isEmpty() ? Set.of(firstAfter) : whileItRan;
            boolean sameNumber =
                    step.number().isEmpty() || numbers.contains("") || numbers.contains(step.number());
            return wasOnField && sameNumber && (step.onField() || step.now() - over <= 30.0);
        }
    }

    // ---- every order, on the decision alone ----

    /** The robot's part of the work, as {@link MrtRobot} does it, on {@link AutoGuard} alone. */
    private static final class GuardOnly {
        private final AutoGuard guard = new AutoGuard();
        private Mode last = Mode.DISABLED;
        private Kind kind = Kind.NONE;
        private int stepsLeft = 0;
        int starts = 0;
        boolean running = false;
        String held = "";

        void next(Step step) {
            AutoGuard.Loop loop =
                    new AutoGuard.Loop(
                            step.now(),
                            step.mode() == Mode.AUTO,
                            step.onField(),
                            step.number(),
                            step.alliance());
            if (step.mode() == Mode.TELEOP) {
                guard.teleopStarted();
            }
            if (step.mode() != Mode.AUTO) {
                running = false;
            } else if (last != Mode.AUTO) {
                running = false;
                held = guard.enabled(loop, false).orElse("");
                if (held.isEmpty() && step.kind() == Kind.REFUSED) {
                    held = AutoGuard.REFUSED;
                } else if (held.isEmpty() && step.kind() != Kind.NONE) {
                    guard.started(loop);
                    kind = step.kind();
                    starts++;
                    running = kind != Kind.ENDS_AT_ONCE;
                    stepsLeft = 2;
                }
            }
            last = step.mode();
            if (guard.check(loop, running).isPresent()) {
                running = false;
                held = AutoGuard.ALLIANCE_CHANGED;
            }
            if (running && kind == Kind.FINISHES && --stepsLeft == 0) {
                running = false;
            }
        }
    }

    /** Field on or off, and the match number missing, one or another. */
    @Test
    void everyOrderOfFieldNumberAndMode() {
        everyOrder(List.of("", "Q1", "Q2"), List.of(RED));
    }

    /** Field on or off, and the alliance known, lost or another. */
    @Test
    void everyOrderOfFieldAllianceAndMode() {
        everyOrder(List.of("Q1"), List.of(RED, BLUE, Optional.empty()));
    }

    /**
     * Five loops, the first of which enables auto: in each, every combination of the given values with
     * disabled, auto or teleop; for each kind of auto, and with and without a long wait before the last.
     */
    private static void everyOrder(List<String> numbers, List<Optional<Alliance>> alliances) {
        List<Step> choices = new ArrayList<>();
        for (Mode mode : new Mode[] {Mode.AUTO, Mode.DISABLED, Mode.TELEOP}) {
            for (boolean onField : new boolean[] {false, true}) {
                for (String number : numbers) {
                    for (Optional<Alliance> alliance : alliances) {
                        choices.add(new Step(0.0, mode, onField, number, alliance, Kind.RUNS));
                    }
                }
            }
        }
        assertEquals(18, choices.size());
        for (Kind kind : Kind.values()) {
            for (double wait : new double[] {0.02, 31.0}) {
                for (Step first : choices.subList(0, 6)) { // those with auto enabled
                    for (Step second : choices) {
                        for (Step third : choices) {
                            for (Step fourth : choices) {
                                for (Step last : choices) {
                                    compare(
                                            List.of(
                                                    at(10.00, first, kind),
                                                    at(10.02, second, Kind.RUNS),
                                                    at(10.04, third, Kind.RUNS),
                                                    at(10.06, fourth, Kind.RUNS),
                                                    at(10.06 + wait, last, Kind.RUNS)));
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    private static Step at(double now, Step step, Kind kind) {
        return new Step(
                now, step.mode(), step.onField(), step.number(), step.alliance(), kind);
    }

    private static void compare(List<Step> steps) {
        Rule rule = new Rule();
        GuardOnly guard = new GuardOnly();
        for (Step step : steps) {
            rule.next(step);
            guard.next(step);
            boolean sameReason = step.mode() != Mode.AUTO || rule.held.equals(guard.held);
            if (rule.starts != guard.starts || rule.running != guard.running || !sameReason) {
                throw new AssertionError(
                        "rule: starts " + rule.starts + ", runs " + rule.running + " " + rule.held
                                + "; robot: starts " + guard.starts + ", runs " + guard.running + " "
                                + guard.held + " after " + steps);
            }
        }
    }

    // ---- many orders, on a whole robot, and the same again from its log ----

    @Test
    void aWholeRobotFollowsTheRuleAndAReplayOfItsLogDoesTheSame(@TempDir Path folder) throws Exception {
        Path log = folder.resolve("orders.wpilog");
        String text = AutoRunsOnceTest.runProcess(PlayProcess.class, "", log.toString());
        assertTrue(text.contains("followed the rule"), text);
        String replay = AutoRunsOnceTest.runProcess(ReplayProcess.class, log.toString());
        assertTrue(replay.contains("replayed the same"), replay);
    }

    static final class PlayProcess {
        private PlayProcess() {}

        public static void main(String[] args) {
            int exit = 1;
            try {
                assertTrue(HAL.initialize());
                SimHooks.pauseTiming();
                Logger.AdvancedHooks.disableRobotBaseCheck();
                Logger.addDataReceiver(new WPILOGWriter(args[0]));
                play(new AutoRunsOnceTest.TestRobot());
                Logger.end();
                System.out.println("followed the rule");
                exit = 0;
            } catch (Throwable e) {
                e.printStackTrace();
            }
            System.out.flush();
            Runtime.getRuntime().halt(exit);
        }

        private static void play(AutoRunsOnceTest.TestRobot robot) {
            DriverStationSim.setDsAttached(true);
            DriverStationSim.setMatchType(MatchType.QUALIFICATION);
            Script script = new Script();
            Auto auto = new Auto(robot);
            Rule rule = new Rule();
            Set<String> outcomes = new HashSet<>();
            double now = 0.0;
            for (int i = 0; i < LOOPS; i++) {
                Step step = script.next();
                if (step.now() - now > 1.0) {
                    SimHooks.stepTiming(LONG_WAIT_SECS);
                }
                now = step.now();
                send(step);
                rule.next(step);
                auto.kind = step.kind();
                robot.loop();
                auto.release();
                String where = "in loop " + i + ", " + step;
                assertEquals(rule.held, robot.autoHeldText(), where);
                assertEquals(rule.starts, robot.starts, where);
                assertEquals(rule.running, robot.auto != null && robot.auto.isScheduled(), where);
                outcomes.add(rule.held + (rule.running ? "runs" : ""));
            }
            // Each of the four reasons, nothing to say, and an auto that runs.
            assertEquals(6, outcomes.size(), outcomes.toString());
        }

        private static void send(Step step) {
            switch (step.mode()) {
                case DISABLED -> {}
                case AUTO -> DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                case TELEOP -> DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
                case UTILITY -> DriverStationSim.setRobotMode(RobotMode.UTILITY);
            }
            DriverStationSim.setEnabled(step.mode() != Mode.DISABLED);
            DriverStationSim.setFmsAttached(step.onField());
            DriverStationSim.setMatchNumber(
                    step.number().isEmpty() ? 0 : Integer.parseInt(step.number().substring(1)));
            DriverStationSim.setAllianceStationId(
                    step.alliance().isEmpty()
                            ? AllianceStationID.UNKNOWN
                            : step.alliance().equals(RED)
                                    ? AllianceStationID.RED_1
                                    : AllianceStationID.BLUE_1);
        }
    }

    private static final double LONG_WAIT_SECS = 31.0;

    /** The same loops every time, with several things changing in the same one. */
    private static final class Script {
        private final Random random = new Random(3216);
        private double now = 0.0;
        private Mode mode = Mode.DISABLED;
        private boolean onField = false;
        private String number = "";
        private Optional<Alliance> alliance = RED;

        Step next() {
            now += 0.02;
            if (random.nextInt(3) == 0) {
                mode = Mode.values()[pick(45, 45, 7, 3)];
            }
            if (random.nextInt(4) == 0) {
                onField = !onField;
            }
            if (random.nextInt(4) == 0) {
                number = List.of("", "Q1", "Q2").get(random.nextInt(3));
            }
            if (random.nextInt(alliance.equals(RED) ? 12 : 3) == 0) {
                alliance = List.of(RED, BLUE, Optional.<Alliance>empty()).get(pick(60, 20, 20));
            }
            if (random.nextInt(12) == 0) {
                now += LONG_WAIT_SECS;
            }
            return new Step(
                    now, mode, onField, number, alliance, Kind.values()[pick(40, 25, 10, 15, 10)]);
        }

        /** Picks an index, each as often as its share of 100. */
        private int pick(int... shares) {
            int left = random.nextInt(100);
            int index = 0;
            while (left >= shares[index]) {
                left -= shares[index++];
            }
            return index;
        }
    }

    /**
     * Gives the robot the auto of the step in which it asks for one, and for one that is refused a command
     * that is in its way. What kind it is comes out of the log in a replay, like any choice of an auto.
     */
    private static final class Auto {
        private final Command holds;
        private Kind kind = Kind.NONE;

        Auto(AutoRunsOnceTest.TestRobot robot) {
            holds =
                    Commands.idle(robot.mechanism)
                            .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING)
                            .ignoringDisable(true);
            robot.choosesAuto =
                    () -> {
                        Logger.processInputs("Test/Auto", new Chosen());
                        robot.hasAuto = kind != Kind.NONE;
                        robot.endsAtOnce = kind == Kind.ENDS_AT_ONCE;
                        robot.maxSteps = kind == Kind.FINISHES ? 2 : Integer.MAX_VALUE;
                        if (kind == Kind.REFUSED) {
                            CommandScheduler.getInstance().schedule(holds);
                        }
                    };
        }

        void release() {
            holds.cancel();
        }

        private final class Chosen implements LoggableInputs {
            @Override
            public void toLog(LogTable table) {
                table.put("Kind", kind);
            }

            @Override
            public void fromLog(LogTable table) {
                kind = table.get("Kind", Kind.NONE);
            }
        }
    }

    private static final int LOOPS = 5000;

    static final class ReplayProcess {
        private ReplayProcess() {}

        public static void main(String[] args) {
            try {
                assertTrue(HAL.initialize());
                SimHooks.pauseTiming();
                Logger.AdvancedHooks.disableRobotBaseCheck();
                Logger.addDataReceiver(new SameAsLogged());
                AutoRunsOnceTest.TestRobot robot =
                        new AutoRunsOnceTest.TestRobot(org.mrt3216.lib.robot.RobotMode.REPLAY);
                Auto auto = new Auto(robot);
                while (true) { // the logger ends the program with the log
                    robot.replayLoop();
                    auto.release();
                }
            } catch (Throwable e) {
                e.printStackTrace();
                System.out.flush();
                Runtime.getRuntime().halt(1);
            }
        }
    }

    /** Compares, loop by loop, what the replayed robot decides with what is in the log. */
    private static final class SameAsLogged implements LogDataReceiver {
        private int loops = 0;
        private int held = 0;
        private int different = 0;

        @Override
        public void putTable(LogTable table) {
            String logged = table.get("RealOutputs/Robot/AutoHeld", "");
            String replayed = table.get("ReplayOutputs/Robot/AutoHeld", "none");
            loops++;
            held += logged.isEmpty() ? 0 : 1;
            different += logged.equals(replayed) ? 0 : 1;
        }

        @Override
        public void end() {
            System.out.println(loops + " loops, " + held + " held, " + different + " different");
            if (loops > LOOPS * 0.99 && held > LOOPS / 10 && different == 0) {
                System.out.println("replayed the same");
            }
            System.out.flush();
        }
    }
}
