// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;
import org.wpilib.util.Alert;
import org.mrt3216.lib.util.PhoenixUtil;
import org.mrt3216.lib.mechanisms.MotorResetMonitor;
import com.ctre.phoenix6.StatusCode;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.MatchType;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SimHooks;

/**
 * What {@link MrtRobot} does in each loop and at each mode change, on a hand-stepped clock: it reads
 * the battery and the driver station, runs the commands and the robot body, and feeds the log, the
 * alerts and the match summary.
 */
class MrtRobotLoopTest {
    /** Battery settings that differ from the defaults, so a default in their place is seen. */
    private static final double LOW_VOLTS = 10.0;

    private static final double HOLD_SECS = 3.0;
    private static final double HYSTERESIS_VOLTS = 1.0;

    private enum Scenario {
        START_UP(MrtRobotLoopTest::startUp),
        COMMANDS(MrtRobotLoopTest::commands),
        MODES(MrtRobotLoopTest::modes),
        LOW_BATTERY(MrtRobotLoopTest::lowBattery),
        MATCH(MrtRobotLoopTest::match),
        DRIVER_STATION(MrtRobotLoopTest::driverStation),
        SYSTEM_LOAD(MrtRobotLoopTest::systemLoad),
        NO_AUTO(MrtRobotLoopTest::noAuto),
        ALERTS(MrtRobotLoopTest::alerts);

        private final SeparateJvm.Check check;

        Scenario(SeparateJvm.Check check) {
            this.check = check;
        }
    }

    @ParameterizedTest
    @EnumSource(Scenario.class)
    void aSimulatedRobotDoesItsPartEveryLoop(Scenario scenario, @TempDir Path directory)
            throws Exception {
        SeparateJvm.assertPasses(ScenarioProcess.class, directory, Map.of(), scenario.name());
    }

    static final class ScenarioProcess {
        private ScenarioProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(Scenario.valueOf(args[0]).check);
        }
    }

    /** A robot in simulation whose loops the test runs one by one. */
    private static final class TestRobot extends MrtRobot {
        /** Commands and calls in the order they ran, cleared by each {@link #loop}. */
        static final List<String> calls = new ArrayList<>();

        static Command auto = null;

        /** How long the robot body's part of a loop takes. */
        static double bodySecs = 0.0;

        final LogCapture log;

        private TestRobot(LogCapture log) {
            super(
                    new RobotSetup(
                            "Bench",
                            org.mrt3216.lib.robot.RobotMode.SIM,
                            true,
                            "", // not recorded, which a real robot warns about
                            new BuildInfo("project", "built", "robot sha", "committed", "branch", 1),
                            LOW_VOLTS,
                            HOLD_SECS,
                            HYSTERESIS_VOLTS));
            this.log = log;
        }

        static TestRobot start() {
            HAL.initialize();
            SimHooks.pauseTiming();
            RoboRioSim.setSerialNumber("OTHER");
            RoboRioSim.setVInVoltage(12.5);
            DriverStationSim.setDsAttached(true);
            DriverStationSim.notifyNewData();
            LogCapture log = new LogCapture();
            Logger.addDataReceiver(log);
            return new TestRobot(log);
        }

        @Override
        protected RobotBody createBody() {
            return new RobotBody() {
                @Override
                public void periodic() {
                    calls.add("body");
                    SimHooks.stepTiming(bodySecs);
                }

                @Override
                public Command getAutonomousCommand() {
                    return auto;
                }
            };
        }

        void loop() {
            loop(0.02);
        }

        void loop(double stepSecs) {
            calls.clear();
            SimHooks.stepTiming(stepSecs);
            log.loop(this::loopFunc);
        }

        void loops(int count) {
            for (int i = 0; i < count; i++) {
                loop();
            }
        }
    }

    private static void mode(RobotMode mode, boolean enabled) {
        DriverStationSim.setRobotMode(mode);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    private static String summary() {
        return MatchSummary.shared().toJson();
    }

    private static void assertSummary(String part) {
        assertTrue(summary().contains(part), () -> "expected " + part + " in " + summary());
    }

    private static void startUp() {
        TestRobot robot = TestRobot.start();
        robot.loop();

        // The log says which code ran.
        String metadata = "RealMetadata/";
        assertEquals("Bench", robot.log.text(metadata + "RobotName"));
        assertEquals("project", robot.log.text(metadata + "ProjectName"));
        assertEquals("built", robot.log.text(metadata + "BuildDate"));
        assertEquals("robot sha", robot.log.text(metadata + "GitSHA"));
        assertEquals("committed", robot.log.text(metadata + "GitDate"));
        assertEquals("branch", robot.log.text(metadata + "GitBranch"));
        assertEquals("Uncommitted changes", robot.log.text(metadata + "GitDirty"));
        LibVersion lib = LibVersion.load();
        assertEquals(lib.sha(), robot.log.text(metadata + "LibGitSHA"));
        assertEquals(lib.date(), robot.log.text(metadata + "LibGitDate"));
        assertEquals(lib.dirty(), robot.log.text(metadata + "LibGitDirty"));
        assertEquals("true", robot.log.text(metadata + "TuningMode"));

        assertTrue(LoggedTunableNumber.isTuningMode(), "the setup turned tuning on");
        assertFalse(
                LogCapture.alertOn("RobotIdentity/WrongRobot")
                        || LogCapture.alertOn("RobotIdentity/SerialNotSet"),
                "a simulator is no robot's controller");
        assertFalse(
                NetworkTableInstance.getDefault().getTopics("/AdvantageKit/").length == 0,
                "a simulated robot publishes its log to NetworkTables");

        // A new simulator has an alliance.
        DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
        DriverStationSim.notifyNewData();
        long[] newData = {0};
        try (var callback =
                DriverStationSim.registerAllianceStationIdCallback((name, value) -> newData[0]++, false)) {
            robot.simulationInit();
        }
        assertEquals(1, newData[0]);
        assertEquals(AllianceStationID.BLUE_1, DriverStationSim.getAllianceStationId());

        robot.loop();
        assertEquals(Alliance.BLUE, MatchState.getAlliance().orElseThrow());

        // The stage times start over each loop, so a second between loops does not count.
        TestRobot.bodySecs = 0.005;
        robot.loop(1.0);
        assertEquals(0.0, robot.log.number("RealOutputs/LoggedTracer/CommandsMS"), 1e-6);
        assertEquals(5.0, robot.log.number("RealOutputs/LoggedTracer/RobotContainerMS"), 1e-3);
    }

    private static void commands() {
        TestRobot robot = TestRobot.start();
        SubsystemBase subsystem =
                new SubsystemBase() {
                    @Override
                    public void periodic() {
                        TestRobot.calls.add("subsystem");
                    }
                };
        robot.loop();
        assertEquals(List.of("subsystem", "body"), TestRobot.calls, "the body runs after the subsystems");

        Command first = Commands.idle().withName("Spin").ignoringDisable(true);
        boolean[] done = {false};
        Command second = Commands.waitUntil(() -> done[0]).withName("Spin").ignoringDisable(true);
        String all = "RealOutputs/CommandsAll/Spin";
        String firstKey = "RealOutputs/CommandsUnique/Spin_" + Integer.toHexString(first.hashCode());
        String secondKey = "RealOutputs/CommandsUnique/Spin_" + Integer.toHexString(second.hashCode());

        CommandScheduler.getInstance().schedule(first);
        robot.loop();
        assertTrue(robot.log.flag(all));
        assertTrue(robot.log.flag(firstKey));

        CommandScheduler.getInstance().schedule(second);
        robot.loop();
        assertTrue(robot.log.flag(secondKey));

        done[0] = true;
        robot.loop();
        assertFalse(robot.log.flag(secondKey), "this one finished");
        assertTrue(robot.log.flag(firstKey));
        assertTrue(robot.log.flag(all), "the other command with that name still runs");

        first.cancel();
        robot.loop();
        assertFalse(robot.log.flag(firstKey), "this one was cancelled");
        assertFalse(robot.log.flag(all));
        subsystem.getName();
    }

    private static void modes() {
        TestRobot robot = TestRobot.start();
        mode(RobotMode.AUTONOMOUS, false);
        robot.loop();
        // No auto chosen: auto and teleop still start.
        mode(RobotMode.AUTONOMOUS, true);
        robot.loop();
        mode(RobotMode.TELEOPERATED, true);
        robot.loop();
        mode(RobotMode.AUTONOMOUS, false);
        robot.loop();

        Command auto = Commands.idle().withName("Auto");
        TestRobot.auto = auto;
        assertFalse(auto.isScheduled());
        mode(RobotMode.AUTONOMOUS, true);
        robot.loop();
        assertTrue(auto.isScheduled(), "autonomous starts the chosen command");
        mode(RobotMode.TELEOPERATED, true);
        robot.loop();
        assertFalse(auto.isScheduled(), "teleop stops the auto");

        Command teleop = Commands.idle().withName("Teleop");
        CommandScheduler.getInstance().schedule(teleop);
        robot.loop();
        assertTrue(teleop.isScheduled());
        mode(RobotMode.UTILITY, true);
        robot.loop();
        assertFalse(teleop.isScheduled(), "utility mode starts with nothing running");
    }

    private static void noAuto() throws InterruptedException {
        TestRobot robot = TestRobot.start();
        String practice = "Auto/NoneChosen";
        String field = "Auto/NoneChosenOnField";
        robot.loop();
        assertFalse(LogCapture.alertOn(practice), "no chooser, no alert");

        LoggedNetworkChooser<Command> chooser = new LoggedNetworkChooser<>("Auto Choices");
        chooser.addDefault("None", Commands.none());
        Command drive = Commands.idle().withName("Auto");
        chooser.add("Drive", drive);
        NoAutoAlert.watch(chooser);
        robot.loop();
        assertTrue(LogCapture.alertOn(practice));
        assertFalse(LogCapture.alertOn(field));

        DriverStationSim.setFmsAttached(true);
        mode(RobotMode.AUTONOMOUS, false);
        robot.loop();
        assertTrue(LogCapture.alertOn(field), "stronger on the field");
        assertFalse(LogCapture.alertOn(practice));

        mode(RobotMode.AUTONOMOUS, true);
        robot.loop();
        assertFalse(LogCapture.alertOn(field), "too late to choose once enabled");
        mode(RobotMode.AUTONOMOUS, false);
        robot.loop();
        assertTrue(LogCapture.alertOn(field));

        // Picked on the dashboard. It arrives in the chooser a loop or so later.
        try (var dashboard =
                NetworkTableInstance.getDefault().getStringTopic("/Auto Choices/selected/tune").publish()) {
            dashboard.set("Drive");
            long deadline = System.nanoTime() + 10_000_000_000L;
            while (chooser.get() != drive) {
                assertTrue(System.nanoTime() < deadline, "the choice never arrived");
                Thread.sleep(5);
                robot.loop();
            }
            assertFalse(LogCapture.alertOn(field), "an auto is chosen");

            TestRobot.auto = chooser.get();
            mode(RobotMode.AUTONOMOUS, true);
            robot.loop();
            assertTrue(drive.isScheduled(), "the chosen auto still runs");

            // "None" on purpose still works, and warns again while disabled.
            mode(RobotMode.TELEOPERATED, false);
            dashboard.set("None");
            while (chooser.get() == drive) {
                assertTrue(System.nanoTime() < deadline, "the choice never arrived");
                Thread.sleep(5);
                robot.loop();
            }
            assertTrue(LogCapture.alertOn(field));
        }
    }

    private static void lowBattery() {
        TestRobot robot = TestRobot.start();
        String alert = "Robot/LowBattery";
        String output = "RealOutputs/Battery/LowBatteryAlert";
        mode(RobotMode.TELEOPERATED, true);
        RoboRioSim.setVInVoltage(10.5);
        robot.loop();
        assertEquals(10.5, robot.log.number("RealOutputs/Battery/Voltage"), 1e-9);

        // Above this robot's 10 V, though under the default 11.8 V.
        mode(RobotMode.TELEOPERATED, false);
        robot.loop();
        robot.loop(10.0);
        assertFalse(LogCapture.alertOn(alert));

        // The hold starts when the robot is disabled, and is this robot's 3 s.
        RoboRioSim.setVInVoltage(9.0);
        mode(RobotMode.TELEOPERATED, true);
        robot.loop(5.0);
        assertFalse(LogCapture.alertOn(alert), "a sag while driving is not a low battery");
        mode(RobotMode.TELEOPERATED, false);
        robot.loop(2.9);
        assertFalse(LogCapture.alertOn(alert));
        assertFalse(robot.log.flag(output));
        robot.loop(0.2);
        assertTrue(LogCapture.alertOn(alert));
        assertTrue(robot.log.flag(output));
        assertSummary("\"minBatteryVolts\":9.0");
        assertSummary("\"alertsRaised\":{\"Robot/LowBattery\":1}");

        // It clears more than 1 V above the threshold.
        RoboRioSim.setVInVoltage(10.9);
        robot.loop();
        assertTrue(LogCapture.alertOn(alert));
        RoboRioSim.setVInVoltage(11.1);
        robot.loop();
        assertFalse(LogCapture.alertOn(alert));
        assertFalse(robot.log.flag(output));
    }

    /**
     * Issue #188: the summary has every alert that is on, without being told about any: the Lib's, a
     * robot's own, and one raised in the very loop the summary is read.
     */
    private static void alerts() {
        TestRobot robot = TestRobot.start();
        Alert own = new Alert("Testy/Own", "A robot's own alert.", Alert.Level.LOW);
        Alert grouped = new Alert("Shooter", "Jammed", "A grouped alert.", Alert.Level.MEDIUM);
        robot.loop();
        assertSummary("\"alertsRaised\":{}");

        MotorResetMonitor rebooted = new MotorResetMonitor("Test/Pivot");
        MotorResetMonitor lost = new MotorResetMonitor("Test/Hood");
        SubsystemBase mechanism =
                new SubsystemBase() {
                    @Override
                    public void periodic() {
                        own.set(true);
                        grouped.set(true);
                        rebooted.markHomed();
                        rebooted.update(true);
                        lost.markLost();
                        PhoenixUtil.tryUntilOk("Test config", 1, () -> StatusCode.GeneralError);
                    }
                };
        robot.loop();
        String raised =
                "\"alertsRaised\":{\"PhoenixConfig/Test config\":1,\"Shooter/Jammed\":1,"
                        + "\"Test/Hood/Reset\":1,\"Test/Pivot/Reset\":1,\"Testy/Own\":1}";
        assertSummary(raised);
        robot.loops(3);
        assertSummary(raised); // still on is not raised again
        mechanism.getName();
    }

    /** Files the match summary was asked to write, name then content. */
    private static List<String[]> captureSummaries() {
        List<String[]> files = new ArrayList<>();
        MatchSummary.shared().setOutput((name, json) -> files.add(new String[] {name, json}), "none");
        return files;
    }

    private static void match() {
        TestRobot robot = TestRobot.start();
        int[] accepted = {0};
        SubsystemBase camera =
                new SubsystemBase() {
                    @Override
                    public void periodic() {
                        MatchSummary.shared().recordVision("front", accepted[0], 0);
                    }
                };
        robot.loop();
        assertSummary("\"worstLoopSecs\":0.0"); // one loop has no period yet
        robot.loop(0.02);
        robot.loop(0.05);
        robot.loop(0.04); // 1.5 loop periods is the limit
        robot.loop(0.02);
        assertEquals(0.05, worstLoopSecs(), 1e-6);
        assertSummary("\"loopOverruns\":2");

        // Practice keeps its totals while the match details change.
        DriverStationSim.setMatchNumber(3);
        DriverStationSim.setMatchType(MatchType.PRACTICE);
        robot.loop();
        assertSummary("\"loopOverruns\":2");

        // A match starts clean, but the first loop's own reports count.
        List<String[]> files = captureSummaries();
        accepted[0] = 1;
        DriverStationSim.setFmsAttached(true);
        DriverStationSim.setEventName("EVENT");
        DriverStationSim.setMatchType(MatchType.QUALIFICATION);
        DriverStationSim.setMatchNumber(12);
        DriverStationSim.setReplayNumber(1);
        mode(RobotMode.AUTONOMOUS, true);
        robot.loop();
        assertSummary("\"loopOverruns\":0");
        assertSummary("\"front\":{\"accepted\":1,");
        assertEquals("EVENT_QUALIFICATION12_1", robot.log.text("Summary/Inputs/MatchKey"));
        assertTrue(files.isEmpty());

        mode(RobotMode.TELEOPERATED, true);
        robot.loop();
        assertEquals(1, files.size());
        assertEquals("EVENT_QUALIFICATION12_1.summary.json", files.get(0)[0]);
        assertTrue(files.get(0)[1].contains("\"writtenAt\":\"auto end\""), files.get(0)[1]);
        assertSummary("\"front\":{\"accepted\":2,");

        // No event name, as on a practice field.
        DriverStationSim.setEventName("");
        robot.loop();
        assertEquals("match_QUALIFICATION12_1", robot.log.text("Summary/Inputs/MatchKey"));
        assertSummary("\"front\":{\"accepted\":1,");
        robot.loop(1.0);
        assertTrue(robot.log.text("RealOutputs/Summary/Json").contains("\"front\""));
        camera.getName();
    }

    private static double worstLoopSecs() {
        String json = summary();
        String key = "\"worstLoopSecs\":";
        int start = json.indexOf(key) + key.length();
        return Double.parseDouble(json.substring(start, json.indexOf(',', start)));
    }

    private static void driverStation() {
        TestRobot robot = TestRobot.start();
        List<String[]> files = captureSummaries();
        DriverStationSim.setFmsAttached(true);
        mode(RobotMode.TELEOPERATED, true);
        robot.loops(2);
        String inputs = "Summary/Inputs/";
        assertTrue(robot.log.flag(inputs + "FmsAttached"));
        assertTrue(robot.log.flag(inputs + "DsAttached"));
        assertTrue(robot.log.flag(inputs + "Enabled"));
        assertFalse(robot.log.flag(inputs + "Autonomous"));
        assertFalse(robot.log.flag(inputs + "EStopped"));
        assertEquals(12.5, robot.log.number(inputs + "BatteryVolts"), 1e-9);

        mode(RobotMode.TELEOPERATED, false);
        robot.loop();
        assertWritten(files, 1, "teleop end");

        // Not followed by notifyNewData(): new data means the driver station is there.
        DriverStationSim.setDsAttached(false);
        robot.loop();
        assertFalse(robot.log.flag(inputs + "DsAttached"));
        assertWritten(files, 2, "DS disconnect");

        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
        robot.loop();
        DriverStationSim.setEStop(true);
        DriverStationSim.notifyNewData();
        robot.loop();
        assertWritten(files, 3, "E-stop");
        robot.loops(3);
        assertEquals(3, files.size(), "one write per event");

        // Without the test's own writer, a simulated robot writes no files.
        assertNull(
                Thread.getAllStackTraces().keySet().stream()
                        .filter(thread -> thread.getName().equals("MatchSummaryWriter"))
                        .findAny()
                        .orElse(null));
    }

    private static void assertWritten(List<String[]> files, int count, String reason) {
        assertEquals(count, files.size(), reason);
        String json = files.get(count - 1)[1];
        assertTrue(json.contains("\"writtenAt\":\"" + reason + "\""), json);
    }

    /** This part runs on the real clock and judges once a second. */
    private static void systemLoad() throws InterruptedException {
        TestRobot robot = TestRobot.start();
        String share = "RealOutputs/SystemLoad/OverrunShare";
        robot.loop();
        Thread.sleep(150);
        loopUntil(robot, () -> robot.log.has(share) && robot.log.number(share) >= 0.2);
        // Late for longer than the 5 s the overrun alert waits for, so that counting disabled time
        // would show.
        long late = System.nanoTime();
        loopUntil(robot, () -> System.nanoTime() - late > 7_000_000_000L);
        assertFalse(LogCapture.alertOn("Robot/LoopOverruns"), "nobody drives a disabled robot");
        assertFalse(LogCapture.alertOn("Robot/LoopStall"), "nobody drives a disabled robot");

        mode(RobotMode.TELEOPERATED, true);
        robot.loop();
        Thread.sleep(150);
        loopUntil(robot, () -> LogCapture.alertOn("Robot/LoopStall"));
        loopUntil(robot, () -> LogCapture.alertOn("Robot/LoopOverruns"));
    }

    /** Every loop is a late one: over 30 ms. */
    private static void loopUntil(TestRobot robot, BooleanSupplier done) throws InterruptedException {
        long deadline = System.nanoTime() + 60_000_000_000L;
        while (!done.getAsBoolean()) {
            assertTrue(System.nanoTime() < deadline, "the load was not judged");
            robot.loop();
            Thread.sleep(35);
        }
    }
}
