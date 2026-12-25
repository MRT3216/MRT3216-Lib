// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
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
                field.robot.position = 3.0;
                for (int disabledLoops : new int[] {1, 25}) {
                    field.disabled(disabledLoops);
                    // The field is back, its match number only later.
                    DriverStationSim.setMatchNumber(0);
                    field.auto(2);
                    DriverStationSim.setMatchNumber(field.match);
                    field.auto(3);
                    field.expect(1, false, AutoGuard.ALREADY_RAN);
                    assertEquals(3.0, field.robot.position, "it keeps its position");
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

    private static final class TestRobot extends MrtRobot {
        double position = 0.0;
        int starts = 0;
        int steps = 0;
        boolean repeats = false;
        boolean runsDisabled = false;
        private Command auto;

        TestRobot() {
            super(new RobotSetup("Test", RobotMode.SIM, false, "", new BuildInfo("", "", "", "", "", 0)));
        }

        @Override
        protected RobotBody createBody() {
            return new RobotBody() {
                @Override
                public Command getAutonomousCommand() {
                    auto =
                            Commands.startRun(
                                    () -> {
                                        starts++;
                                        position = 0.0;
                                    },
                                    () -> steps++)
                                    .ignoringDisable(runsDisabled);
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

        void loopWithoutPacket() {
            Logger.AdvancedHooks.invokePeriodicBeforeUser();
            loopFunc();
            Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
            SimHooks.stepTiming(0.02);
        }
    }

    private static final class Field {
        final TestRobot robot;
        final int match;
        final AllianceStationID station;
        final AllianceStationID otherStation;
        final AllianceStationID sameAllianceStation;

        Field(TestRobot robot, int match, boolean red) {
            this.robot = robot;
            this.match = match;
            station = red ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1;
            otherStation = red ? AllianceStationID.BLUE_1 : AllianceStationID.RED_1;
            sameAllianceStation = red ? AllianceStationID.RED_3 : AllianceStationID.BLUE_3;
            robot.starts = 0;
            robot.steps = 0;
            robot.repeats = false;
            robot.runsDisabled = false;
            DriverStationSim.setDsAttached(true);
            DriverStationSim.setFmsAttached(true);
            DriverStationSim.setAllianceStationId(station);
            DriverStationSim.setMatchType(MatchType.QUALIFICATION);
            DriverStationSim.setMatchNumber(match);
            DriverStationSim.setReplayNumber(1);
            disabled(5);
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

        void expect(int starts, boolean running, String held) {
            assertEquals(starts, robot.starts, "starts of the auto");
            assertEquals(running, robot.auto != null && robot.auto.isScheduled(), "the auto runs");
            assertEquals(held, robot.autoHeldText());
            assertEquals(held, logged(held), "in the log");
            if (!held.isEmpty()) {
                assertTrue(
                        MatchSummary.shared().toJson().contains("Robot/AutoHeld"), "in the match summary");
            }
        }
    }

    @ParameterizedTest
    @EnumSource
    void autoRunsOrStandsStill(Situation situation) throws Exception {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        command.addAll(
                List.of(
                        "-cp",
                        System.getProperty("java.class.path"),
                        RobotProcess.class.getName(),
                        situation.name()));
        Path output = Files.createTempFile("auto-runs-once", ".txt");
        try {
            // Its own JVM: AdvantageKit's logger starts only once per JVM.
            Process process =
                    new ProcessBuilder(command)
                            .redirectErrorStream(true)
                            .redirectOutput(output.toFile())
                            .start();
            boolean exited = process.waitFor(60, TimeUnit.SECONDS);
            if (!exited) {
                process.destroyForcibly().waitFor();
            }
            String text = Files.readString(output);
            assertTrue(exited, "the robot process did not end:\n" + text);
            assertEquals(0, process.exitValue(), text);
            assertTrue(text.contains("played blue and red"), text);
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
