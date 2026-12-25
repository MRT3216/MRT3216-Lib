// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * A real {@link MrtRobot} on a simulated Driver Station and field: when its auto runs, and when it
 * stands still. Each situation plays on both alliances, with an auto that sets the robot's position to
 * the starting line first, as autos do.
 */
class AutoRunsOnceTest {
    private static final AtomicReference<LogTable> LAST_LOGGED = new AtomicReference<>();

    enum Situation {
        CUT_OFF_ON_A_FIELD {
            @Override
            void play(Field field) {
                field.robot.runsDisabled = true; // even such an auto stops at the second enable
                field.auto(5);
                Pose2d there = new Pose2d(3.0, 1.0, Rotation2d.fromDegrees(70.0));
                field.robot.pose = there;
                for (int disabledLoops : new int[] {1, 25}) {
                    field.disabled(disabledLoops);
                    // The robot is enabled first, then the field is back, then its match number.
                    DriverStationSim.setFmsAttached(false);
                    DriverStationSim.setMatchNumber(0);
                    field.auto(2);
                    field.expect(1, false, AutoGuard.ALREADY_RAN);
                    DriverStationSim.setFmsAttached(true);
                    field.auto(2);
                    DriverStationSim.setMatchNumber(field.match);
                    field.auto(3);
                    field.expect(1, false, AutoGuard.ALREADY_RAN);
                    assertEquals(there, field.robot.pose, "it keeps its position and heading");
                }
                field.disabled(2);
                field.expect(1, false, AutoGuard.ALREADY_RAN); // time to read why
                field.teleop(1);
                field.expect(1, false, "");
            }
        },
        THE_NEXT_MATCH_RUNS {
            @Override
            void play(Field field) {
                field.auto(5);
                field.disabled(5);
                DriverStationSim.setMatchNumber(field.match + 50);
                field.auto(5);
                field.expect(2, true, "");
                field.disabled(5);
                DriverStationSim.setReplayNumber(2);
                field.auto(5);
                field.expect(3, true, "");
            }
        },
        AFTER_TELEOP_THE_NEXT_AUTO_RUNS_WITHOUT_A_NEW_NUMBER {
            @Override
            void play(Field field) {
                field.auto(5);
                field.teleop(5);
                field.expect(1, false, "");
                field.disabled(5);
                field.auto(5);
                field.expect(2, true, "");
            }
        },
        PRACTICE_STARTS_OVER {
            @Override
            void play(Field field) {
                DriverStationSim.setFmsAttached(false);
                field.auto(5);
                field.disabled(5);
                field.auto(5);
                field.expect(2, true, "");
            }
        },
        CUT_OFF_BEFORE_THE_FIELD_IS_SEEN {
            @Override
            void play(Field field) {
                DriverStationSim.setFmsAttached(false);
                DriverStationSim.setMatchNumber(0);
                field.auto(5);
                // The field comes in the very loop in which the robot is disabled.
                DriverStationSim.setFmsAttached(true);
                DriverStationSim.setMatchNumber(field.match);
                field.disabled(1);
                field.auto(5);
                field.expect(1, false, AutoGuard.ALREADY_RAN);
            }
        },
        /** A known limit: until the field is seen this looks like practice. */
        CUT_OFF_BEFORE_THE_FIELD_IS_SEEN_AND_LATE_AGAIN {
            @Override
            void play(Field field) {
                DriverStationSim.setFmsAttached(false);
                DriverStationSim.setMatchNumber(0);
                field.auto(5);
                field.disabled(5);
                field.auto(1);
                field.expect(2, true, ""); // it starts over
                DriverStationSim.setFmsAttached(true);
                DriverStationSim.setMatchNumber(field.match);
                field.auto(2);
                field.disabled(2);
                field.auto(2);
                field.expect(2, false, AutoGuard.ALREADY_RAN); // but not once more
            }
        },
        REFUSED_BY_THE_SCHEDULER {
            @Override
            void play(Field field) {
                Command holds =
                        Commands.idle(field.robot.mechanism)
                                .withInterruptBehavior(Command.InterruptionBehavior.CANCEL_INCOMING)
                                .ignoringDisable(true);
                CommandScheduler.getInstance().schedule(holds);
                field.auto(5);
                field.expect(0, false, AutoGuard.REFUSED);
                holds.cancel();
                field.auto(5);
                field.expect(0, false, AutoGuard.REFUSED); // it does not start late
                field.disabled(5);
                field.expect(0, false, AutoGuard.REFUSED); // time to read why
                field.auto(5);
                field.expect(1, true, ""); // it had never run
            }
        },
        FINISHED {
            @Override
            void play(Field field) {
                field.robot.maxSteps = 3;
                field.auto(5);
                field.expect(1, false, "");
                DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
                field.auto(2);
                field.expect(1, false, ""); // nothing runs, so nothing was stopped
                DriverStationSim.setAllianceStationId(field.station);
                DriverStationSim.setMatchNumber(field.match + 50);
                field.auto(2);
                field.disabled(2);
                field.auto(2);
                field.expect(2, true, ""); // that number was another match's
                DriverStationSim.setMatchNumber(field.match + 50);
                field.disabled(2);
                field.auto(2);
                field.expect(2, false, AutoGuard.ALREADY_RAN);
            }
        },
        RUNS_WHILE_DISABLED {
            @Override
            void play(Field field) {
                for (AllianceStationID other :
                        new AllianceStationID[] {
                            field.station, field.otherStation, AllianceStationID.UNKNOWN
                        }) {
                    field.teleop(1);
                    DriverStationSim.setAllianceStationId(field.station);
                    field.disabled(2);
                    field.robot.starts = 0;
                    field.robot.runsDisabled = true;
                    field.auto(5);
                    int steps = field.robot.steps;
                    DriverStationSim.setAllianceStationId(other);
                    field.disabled(5);
                    field.expect(
                            1, false, other == AllianceStationID.UNKNOWN ? AutoGuard.NO_ALLIANCE : "");
                    assertEquals(steps, field.robot.steps, "not one more step");
                }
            }
        },
        AN_OLD_NUMBER_WHILE_THE_FIELD_IS_AWAY {
            @Override
            void play(Field field) {
                field.auto(5);
                DriverStationSim.setFmsAttached(false);
                DriverStationSim.setMatchNumber(field.match - 1);
                field.disabled(2);
                int steps = field.robot.steps;
                field.auto(2);
                field.expect(1, false, AutoGuard.ALREADY_RAN);
                DriverStationSim.setFmsAttached(true);
                DriverStationSim.setMatchNumber(field.match);
                field.auto(5);
                field.expect(1, false, AutoGuard.ALREADY_RAN);
                assertEquals(steps, field.robot.steps, "not one more step");
            }
        },
        SCHEDULED_BY_SOMEONE_ELSE_WHILE_AUTO_STANDS_STILL {
            @Override
            void play(Field field) {
                field.robot.reuses = true;
                field.robot.runsDisabled = true;
                field.robot.kept = null;
                Command auto = field.robot.body().getAutonomousCommand();
                for (String held : new String[] {AutoGuard.NO_ALLIANCE, AutoGuard.ALREADY_RAN}) {
                    boolean alreadyRan = held.equals(AutoGuard.ALREADY_RAN);
                    if (alreadyRan) {
                        DriverStationSim.setAllianceStationId(field.station);
                        field.disabled(1);
                        field.auto(2);
                        field.expect(field.robot.starts, true, "");
                    } else {
                        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
                    }
                    field.disabled(2);
                    CommandScheduler.getInstance().schedule(auto);
                    field.disabled(2);
                    int starts = field.robot.starts;
                    int steps = field.robot.steps;
                    field.auto(5);
                    field.expect(starts, false, held);
                    assertEquals(steps, field.robot.steps, "not one step, " + held);

                    // Nor later, whoever asks and when, disabled or not: it does not even begin.
                    Pose2d there = new Pose2d(3.0, 1.0, Rotation2d.fromDegrees(70.0));
                    field.robot.pose = there;
                    field.robot.otherCode = () -> CommandScheduler.getInstance().schedule(auto);
                    Command alsoSchedules =
                            Commands.run(() -> CommandScheduler.getInstance().schedule(auto))
                                    .ignoringDisable(true);
                    CommandScheduler.getInstance().schedule(alsoSchedules);
                    field.auto(3);
                    field.expect(starts, false, held);
                    field.disabled(3);
                    CommandScheduler.getInstance().schedule(auto);
                    field.expect(starts, false, held);
                    field.robot.otherCode = () -> {};
                    alsoSchedules.cancel();
                    assertEquals(steps, field.robot.steps, "not one step, " + held);
                    assertEquals(there, field.robot.pose, "it keeps its position and heading");
                }
                // With everything cancelled nothing refuses it, but it stops in the next loop.
                field.auto(1);
                int startsNow = field.robot.starts;
                int stepsNow = field.robot.steps;
                CommandScheduler.getInstance().cancelAll();
                CommandScheduler.getInstance().schedule(auto);
                field.auto(2);
                field.expect(startsNow + 1, false, AutoGuard.ALREADY_RAN); // a known limit: it begins
                assertEquals(stepsNow, field.robot.steps, "not one step");
                field.teleop(2);
                CommandScheduler.getInstance().schedule(auto);
                assertTrue(auto.isScheduled(), "after auto it is a command like any other");
                field.teleop(1);
                auto.cancel();
            }
        },
        RESTARTED_BY_SOMEONE_ELSE_WHILE_IT_RUNS {
            @Override
            void play(Field field) {
                field.robot.reuses = true;
                field.robot.kept = null;
                Command auto = field.robot.body().getAutonomousCommand();
                field.auto(5);
                auto.cancel();
                CommandScheduler.getInstance().schedule(auto);
                field.expect(2, true, ""); // that can't be refused, but it does not go on
                field.auto(2);
                field.expect(2, false, "");
                assertEquals(5, field.robot.steps, "not one step");
                CommandScheduler.getInstance().schedule(auto);
                field.auto(2);
                field.expect(2, false, ""); // and from then on it is refused
                // The same in the loop itself, before the commands run.
                field.teleop(1);
                field.auto(2);
                field.robot.otherCode =
                        () -> {
                            auto.cancel();
                            CommandScheduler.getInstance().schedule(auto);
                        };
                field.auto(1);
                field.robot.otherCode = () -> {};
                field.auto(1);
                field.expect(4, false, "");
                CommandScheduler.getInstance().schedule(auto);
                field.auto(2);
                field.expect(4, false, "");
                // Another command takes its mechanism, and something asks for the auto in that same loop.
                field.teleop(1);
                field.auto(2);
                field.expect(5, true, "");
                int[] steps = {0};
                CommandScheduler.getInstance()
                        .schedule(
                                Commands.waitSeconds(0.01)
                                        .andThen(
                                                () -> {
                                                    steps[0] = field.robot.steps;
                                                    CommandScheduler.getInstance()
                                                            .schedule(Commands.idle(field.robot.mechanism));
                                                    CommandScheduler.getInstance().schedule(auto);
                                                }));
                field.auto(3);
                assertFalse(auto.isScheduled(), "it does not go on");
                assertTrue(steps[0] > 5, "it ran until then");
                assertEquals(steps[0], field.robot.steps, "not one more step");
                int starts = field.robot.starts;
                CommandScheduler.getInstance().schedule(auto);
                field.expect(starts, false, "");
            }
        },
        THE_ONE_BEFORE_ASKED_FOR_WHILE_ANOTHER_RUNS {
            @Override
            void play(Field field) {
                field.auto(3);
                Command before = field.robot.auto;
                field.teleop(2);
                field.auto(3);
                field.robot.otherCode = () -> CommandScheduler.getInstance().schedule(before);
                field.auto(3);
                field.expect(2, true, "");
            }
        },
        ITS_REQUIREMENTS_ARE_A_FIXED_SET {
            @Override
            void play(Field field) {
                field.robot.reuses = true;
                Supplier<Set<Subsystem>> fixed = Set::of;
                Supplier<Set<Subsystem>> copied = HashSet::new;
                for (Supplier<Set<Subsystem>> requirements : List.of(fixed, copied)) {
                    int[] starts = {0};
                    int[] steps = {0};
                    Command auto =
                            new Command() {
                                @Override
                                public void initialize() {
                                    starts[0]++;
                                }

                                @Override
                                public void execute() {
                                    steps[0]++;
                                }

                                @Override
                                public Set<Subsystem> getRequirements() {
                                    return requirements.get();
                                }
                            };
                    field.robot.kept = auto;
                    field.teleop(1);
                    field.auto(5);
                    assertEquals(5, steps[0]);
                    field.disabled(1);
                    field.auto(2);
                    field.expect(0, false, AutoGuard.ALREADY_RAN);
                    assertEquals(1, starts[0]);
                    CommandScheduler.getInstance().schedule(auto);
                    field.auto(3);
                    field.expect(0, false, AutoGuard.ALREADY_RAN);
                    assertEquals(2, starts[0], "a known limit: it begins");
                    assertEquals(5, steps[0], "not one more step");
                }
            }
        },
        FINISHED_AND_SCHEDULED_AGAIN {
            @Override
            void play(Field field) {
                field.robot.reuses = true;
                field.robot.kept = null;
                field.robot.maxSteps = 3;
                Command auto = field.robot.body().getAutonomousCommand();
                Runnable asks = () -> CommandScheduler.getInstance().schedule(auto);
                // Asked for before and after it in each loop, also in the one in which it ends.
                Command before = Commands.run(asks);
                Command after = Commands.run(asks);
                for (int match = 1; match <= 2; match++) {
                    DriverStationSim.setMatchNumber(field.match + 50 * match);
                    field.robot.steps = 0;
                    field.robot.choosesAuto = () -> CommandScheduler.getInstance().schedule(before);
                    field.auto(1);
                    field.robot.choosesAuto = () -> {};
                    CommandScheduler.getInstance().schedule(after);
                    field.auto(5);
                    field.expect(match, false, "");
                    field.robot.otherCode = asks;
                    field.auto(5);
                    field.expect(match, false, "");
                    field.robot.otherCode = () -> {};
                    before.cancel();
                    after.cancel();
                    field.disabled(2);
                }
                field.robot.otherCode = asks;
                field.loops(org.wpilib.hardware.hal.RobotMode.UTILITY, true, 1);
                field.robot.otherCode = () -> {};
                CommandScheduler.getInstance().cancelAll();
                CommandScheduler.getInstance().schedule(auto);
                assertTrue(auto.isScheduled(), "utility mode may try an auto");
                auto.cancel();
            }
        },
        ALREADY_SCHEDULED_BY_SOMEONE_ELSE {
            @Override
            void play(Field field) {
                field.robot.reuses = true;
                field.robot.runsDisabled = true;
                field.robot.kept = null;
                Command auto = field.robot.body().getAutonomousCommand();
                DriverStationSim.setAllianceStationId(field.otherStation);
                field.disabled(1);
                CommandScheduler.getInstance().schedule(auto);
                field.disabled(2);
                DriverStationSim.setAllianceStationId(field.station);
                Optional<Alliance> wrong = field.robot.startedAs;
                field.auto(5);
                field.expect(2, true, ""); // from its beginning, with the alliance of now
                assertEquals(MatchState.getAlliance(), field.robot.startedAs);
                assertNotEquals(wrong, field.robot.startedAs);
                DriverStationSim.setAllianceStationId(field.otherStation);
                field.auto(1);
                field.expect(2, false, AutoGuard.ALLIANCE_CHANGED);
                DriverStationSim.setAllianceStationId(field.station);
                field.disabled(1);
                field.auto(5);
                field.expect(2, false, AutoGuard.ALREADY_RAN);
            }
        },
        ENDS_ITSELF_AT_ONCE {
            @Override
            void play(Field field) {
                field.robot.endsAtOnce = true;
                field.auto(5);
                field.expect(1, false, "");
                field.disabled(5);
                field.auto(5);
                field.expect(1, false, AutoGuard.ALREADY_RAN);
            }
        },
        NO_AUTO_THE_FIRST_TIME {
            @Override
            void play(Field field) {
                field.robot.hasAuto = false;
                field.auto(5);
                field.expect(0, false, "");
                field.disabled(5);
                field.robot.hasAuto = true;
                field.auto(5);
                field.expect(1, true, ""); // it had never run
            }
        },
        A_ROBOT_THAT_WANTS_TO_REPEAT {
            @Override
            void play(Field field) {
                field.robot.repeats = true;
                field.auto(5);
                field.disabled(5);
                field.auto(5);
                field.expect(2, true, "");
            }
        },
        NO_ALLIANCE {
            @Override
            void play(Field field) {
                DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
                field.disabled(2);
                field.expect(0, false, AutoGuard.NO_ALLIANCE);
                field.auto(5);
                field.expect(0, false, AutoGuard.NO_ALLIANCE);
                DriverStationSim.setAllianceStationId(field.station);
                field.auto(5);
                field.expect(0, false, AutoGuard.NO_ALLIANCE); // it does not start late
                field.disabled(2);
                field.expect(0, false, ""); // fixed
                field.auto(5);
                field.expect(1, true, ""); // it had never run
            }
        },
        THE_ALLIANCE_CHANGES {
            @Override
            void play(Field field) {
                for (AllianceStationID other :
                        new AllianceStationID[] {field.otherStation, AllianceStationID.UNKNOWN}) {
                    field.teleop(1);
                    field.robot.starts = 0;
                    DriverStationSim.setAllianceStationId(field.station);
                    field.disabled(2);
                    field.auto(5);
                    int steps = field.robot.steps;
                    DriverStationSim.setAllianceStationId(other);
                    field.auto(1);
                    field.expect(1, false, AutoGuard.ALLIANCE_CHANGED);
                    assertEquals(steps, field.robot.steps, "not one more step");
                    DriverStationSim.setAllianceStationId(field.station);
                    field.auto(5);
                    field.expect(1, false, AutoGuard.ALLIANCE_CHANGED);
                    field.teleop(1);
                    field.expect(1, false, "");
                }
            }
        },
        ANOTHER_STATION_OF_THE_SAME_ALLIANCE {
            @Override
            void play(Field field) {
                field.auto(5);
                DriverStationSim.setAllianceStationId(field.sameAllianceStation);
                field.auto(5);
                field.expect(1, true, "");
            }
        };

        abstract void play(Field field);
    }

    static final class TestRobot extends MrtRobot {
        Pose2d pose = Pose2d.ZERO;
        int starts = 0;
        int steps = 0;
        boolean repeats = false;
        boolean runsDisabled = false;
        boolean hasAuto = true;
        boolean endsAtOnce = false;
        boolean composed = false;
        /** Gives the same command object each time, as a chooser does. */
        boolean reuses = false;
        private Command kept;
        /** What some other code does in every loop, before the commands run. */
        Runnable otherCode = () -> {};
        /** The alliance when the auto began. */
        Optional<Alliance> startedAs = Optional.empty();
        int maxSteps = Integer.MAX_VALUE;
        /** Runs when the robot asks for its auto. */
        Runnable choosesAuto = () -> {};
        final Subsystem mechanism = new Subsystem() {};
        Subsystem[] needs = {mechanism};
        Command auto;

        TestRobot() {
            this(RobotMode.SIM);
        }

        TestRobot(RobotMode mode) {
            super(new RobotSetup("Test", mode, false, "", new BuildInfo("", "", "", "", "", 0)));
            CommandScheduler.getInstance()
                    .registerSubsystem(
                            new Subsystem() {
                                @Override
                                public void periodic() {
                                    otherCode.run();
                                }
                            });
        }

        @Override
        protected RobotBody createBody() {
            return new RobotBody() {
                @Override
                public Command getAutonomousCommand() {
                    choosesAuto.run();
                    if (!hasAuto) {
                        auto = null;
                        return null;
                    }
                    if (reuses && kept != null) {
                        auto = kept;
                        return kept;
                    }
                    int stepsBefore = steps;
                    auto =
                            Commands.startRun(
                                    () -> {
                                        starts++;
                                        startedAs = MatchState.getAlliance();
                                        pose = Pose2d.ZERO;
                                        if (endsAtOnce) {
                                            auto.cancel();
                                        }
                                    },
                                    () -> steps++,
                                    needs)
                                    .until(() -> steps - stepsBefore >= maxSteps)
                                    .ignoringDisable(runsDisabled);
                    if (composed) {
                        auto = Commands.sequence(auto, Commands.idle(needs)).ignoringDisable(runsDisabled);
                    }
                    if (reuses) {
                        kept = auto;
                    }
                    return auto;
                }

                @Override
                public boolean repeatsAutoInMatch() {
                    return repeats;
                }
            };
        }

        void loop() {
            DriverStationSim.notifyNewData();
            loopWithoutPacket();
        }

        /** The log says what the Driver Station sent. */
        void replayLoop() {
            Logger.AdvancedHooks.invokePeriodicBeforeUser();
            loopFunc();
            Logger.recordOutput("Test/Starts", starts);
            Logger.recordOutput("Test/Steps", steps);
            Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        }

        void loopWithoutPacket() {
            replayLoop();
            SimHooks.stepTiming(0.02);
        }
    }

    private static final class Field {
        final TestRobot robot;
        final int match;
        final AllianceStationID station;
        final AllianceStationID otherStation;
        final AllianceStationID sameAllianceStation;
        String lastHeld = "";
        int lastTimesHeld = 0;

        Field(TestRobot robot, int match, boolean red) {
            this.robot = robot;
            this.match = match;
            station = red ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1;
            otherStation = red ? AllianceStationID.BLUE_1 : AllianceStationID.RED_1;
            sameAllianceStation = red ? AllianceStationID.RED_3 : AllianceStationID.BLUE_3;
            teleop(1); // whatever was before is over
            robot.starts = 0;
            robot.steps = 0;
            robot.repeats = false;
            robot.runsDisabled = false;
            robot.hasAuto = true;
            robot.endsAtOnce = false;
            robot.reuses = false;
            robot.maxSteps = Integer.MAX_VALUE;
            robot.otherCode = () -> {};
            DriverStationSim.setDsAttached(true);
            DriverStationSim.setFmsAttached(true);
            DriverStationSim.setAllianceStationId(station);
            DriverStationSim.setMatchType(MatchType.QUALIFICATION);
            DriverStationSim.setMatchNumber(match);
            DriverStationSim.setReplayNumber(1);
            disabled(5);
            lastTimesHeld = timesHeld();
            expect(0, false, "");
        }

        private void loops(org.wpilib.hardware.hal.RobotMode mode, boolean enabled, int count) {
            if (mode != null) {
                DriverStationSim.setRobotMode(mode);
            }
            DriverStationSim.setEnabled(enabled);
            for (int i = 0; i < count; i++) {
                robot.loop();
            }
        }

        void auto(int count) {
            loops(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS, true, count);
        }

        void teleop(int count) {
            loops(org.wpilib.hardware.hal.RobotMode.TELEOPERATED, true, count);
        }

        void disabled(int count) {
            loops(null, false, count);
        }

        /** The log is written by a thread of its own, so it gets a moment to show what is wanted. */
        private static String logged(String wanted) {
            String seen = null;
            for (int i = 0; i < 200 && !wanted.equals(seen); i++) {
                LogTable table = LAST_LOGGED.get();
                seen = table == null ? null : table.get("RealOutputs/Robot/AutoHeld", "not there");
                try {
                    Thread.sleep(i == 0 ? 0 : 10);
                } catch (InterruptedException e) {
                    throw new IllegalStateException(e);
                }
            }
            return seen;
        }

        private static int timesHeld() {
            Matcher count =
                    Pattern.compile("\"Robot/AutoHeld\":(\\d+)").matcher(MatchSummary.shared().toJson());
            return count.find() ? Integer.parseInt(count.group(1)) : 0;
        }

        void expect(int starts, boolean running, String held) {
            assertEquals(starts, robot.starts, "starts of the auto");
            assertEquals(running, robot.auto != null && robot.auto.isScheduled(), "the auto runs");
            assertEquals(held, robot.autoHeldText());
            assertEquals(held, logged(held), "in the log");
            // The summary counts how often the alert came on.
            int count = timesHeld();
            if (!held.isEmpty() && lastHeld.isEmpty()) {
                assertTrue(count > lastTimesHeld, "in the match summary");
            } else if (held.isEmpty() && lastHeld.isEmpty()) {
                assertEquals(lastTimesHeld, count, "in the match summary");
            }
            lastHeld = held;
            lastTimesHeld = count;
        }
    }

    @ParameterizedTest
    @EnumSource
    void autoRunsOrStandsStill(Situation situation) throws Exception {
        String text = runProcess(RobotProcess.class, "", situation.name());
        assertTrue(text.contains("played blue and red"), text);
    }

    /**
     * Runs a robot in its own JVM: AdvantageKit's logger starts only once per JVM.
     *
     * @param replayLog the log to replay, or empty
     * @return what it printed
     */
    static String runProcess(Class<?> main, String replayLog, String... args) throws Exception {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        command.addAll(List.of("-cp", System.getProperty("java.class.path"), main.getName()));
        command.addAll(List.of(args));
        Path output = Files.createTempFile("auto-runs-once", ".txt");
        try {
            ProcessBuilder builder =
                    new ProcessBuilder(command)
                            .redirectErrorStream(true)
                            .redirectOutput(output.toFile());
            if (!replayLog.isEmpty()) {
                builder.environment().put("AKIT_LOG_PATH", replayLog);
            }
            Process process = builder.start();
            boolean exited = process.waitFor(60, TimeUnit.SECONDS);
            if (!exited) {
                process.destroyForcibly().waitFor();
            }
            String text = Files.readString(output);
            assertTrue(exited, "the robot process did not end:\n" + text);
            assertEquals(0, process.exitValue(), text);
            return text;
        } finally {
            Files.deleteIfExists(output);
        }
    }

    static final class RobotProcess {
        private RobotProcess() {}

        public static void main(String[] args) {
            int exit = 1;
            try {
                assertTrue(HAL.initialize());
                SimHooks.pauseTiming();
                Logger.AdvancedHooks.disableRobotBaseCheck();
                Logger.addDataReceiver(LAST_LOGGED::set);
                TestRobot robot = new TestRobot();
                // No laptop yet, so nobody can say which alliance it is, and that is no fault.
                robot.loopWithoutPacket();
                assertFalse(RobotState.isDSAttached());
                assertEquals(Optional.empty(), MatchState.getAlliance());
                assertEquals("", robot.autoHeldText());
                Situation situation = Situation.valueOf(args[0]);
                situation.play(new Field(robot, 11, false));
                situation.play(new Field(robot, 12, true));
                System.out.println("played blue and red");
                exit = 0;
            } catch (Throwable e) {
                e.printStackTrace();
            }
            System.out.flush();
            System.err.flush();
            Runtime.getRuntime().halt(exit);
        }
    }
}
