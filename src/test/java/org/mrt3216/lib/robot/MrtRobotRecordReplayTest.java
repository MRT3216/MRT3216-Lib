// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.TimeUnit;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SimHooks;

/**
 * {@link MrtRobot} in its other two modes. In {@code REAL} it writes a log file, checks which robot it
 * is on and writes match summaries. In {@code REPLAY} it runs through that file, and what it computes
 * comes from the file, not from the computer the replay runs on.
 */
class MrtRobotRecordReplayTest {
    private static final String RECORDING = "browned_out";
    private static final double RECORDED_VOLTS = 9.0;
    private static final double REPLAY_COMPUTER_VOLTS = 12.5;
    private static final int LOOPS_BEFORE_DISABLED = 4;
    private static final int LOOPS_DISABLED = 10;

    /** Fewer than were recorded: the process ends with the log, and the log ends a little early. */
    private static final int LOOPS_REPLAYED = 11;

    /** Seconds between loops in the recording, so the low-battery hold is over within it. */
    private static final double RECORDED_LOOP_SECS = 0.5;

    @Test
    void aReplayComputesFromTheRecordingAndNotFromThisComputer(@TempDir Path directory)
            throws Exception {
        SeparateJvm.assertPasses(RealProcess.class, directory, Map.of());
        try (Stream<Path> files = Files.list(directory.resolve("logs"))) {
            assertTrue(
                    files.anyMatch(file -> file.toString().endsWith(".wpilog")), "a real robot writes a log");
        }

        SeparateJvm.assertPasses(
                ReplayProcess.class,
                directory,
                Map.of("AKIT_LOG_PATH", directory.resolve(RECORDING + ".wpilog").toString()));
        assertTrue(
                Files.exists(directory.resolve(RECORDING + "_sim.wpilog")), "a replay writes its own log");
    }

    private static class TestRobot extends MrtRobot {
        TestRobot(RobotMode mode) {
            super(
                    new RobotSetup(
                            "Bench",
                            mode,
                            false,
                            "EXPECTED",
                            new BuildInfo("project", "", "", "", "", 0)));
        }

        @Override
        protected RobotBody createBody() {
            return new RobotBody() {
                @Override
                public Command getAutonomousCommand() {
                    return null;
                }
            };
        }

        void loop() {
            loopFunc();
        }
    }

    static final class RealProcess {
        private RealProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(RealProcess::record);
        }

        private static void record() {
            HAL.initialize();
            SimHooks.pauseTiming();
            RoboRioSim.setSerialNumber("OTHER");
            RoboRioSim.setVInVoltage(RECORDED_VOLTS);
            DriverStationSim.setFmsAttached(true);
            DriverStationSim.setEventName("EVENT");
            DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            LogCapture log = new LogCapture();
            Logger.addDataReceiver(log);
            Logger.addDataReceiver(new BrownedOutLog());
            TestRobot robot = new TestRobot(RobotMode.REAL);

            assertFalse(LoggedTunableNumber.isTuningMode(), "the setup left tuning off");
            for (int i = 0; i < LOOPS_BEFORE_DISABLED; i++) {
                SimHooks.stepTiming(RECORDED_LOOP_SECS);
                log.loop(robot::loop);
            }
            String serial = log.text("RealMetadata/RobotSerial");
            assertTrue(LogCapture.alertOn("RobotIdentity/WrongRobot"));
            String text =
                    Arrays.stream(AlertSim.getActive())
                            .filter(alert -> alert.id.equals("RobotIdentity/WrongRobot"))
                            .findFirst()
                            .orElseThrow()
                            .text;
            assertTrue(text.contains("Bench's (serial EXPECTED)"), text);
            assertTrue(text.contains("this controller is serial " + serial + "."), text);

            // The end of auto writes a summary, on the writer's own thread. There is no log folder of
            // a robot here, so nothing reaches the disk.
            assertFalse(summaryWriterRan());
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            for (int i = 0; i < LOOPS_DISABLED; i++) {
                SimHooks.stepTiming(RECORDED_LOOP_SECS);
                log.loop(robot::loop);
            }
            assertTrue(summaryWriterRan());
            assertTrue(LogCapture.alertOn("Robot/LowBattery"));
            Logger.end();
        }

        /** The robot's log with one change: a brownout, which the simulator cannot make. */
        private static final class BrownedOutLog implements LogDataReceiver {
            private final WPILOGWriter writer = new WPILOGWriter(RECORDING + ".wpilog");

            @Override
            public void start() {
                writer.start();
            }

            @Override
            public void end() {
                writer.end();
            }

            @Override
            public void putTable(LogTable table) throws InterruptedException {
                LogTable changed = LogTable.clone(table);
                changed.put("Summary/Inputs/BrownedOut", true);
                writer.putTable(changed);
            }
        }

        private static boolean summaryWriterRan() {
            return Thread.getAllStackTraces().keySet().stream()
                    .anyMatch(thread -> thread.getName().equals("MatchSummaryWriter"));
        }
    }

    static final class ReplayProcess {
        private ReplayProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(ReplayProcess::replay);
        }

        private static void replay() throws Exception {
            HAL.initialize();
            // A replay that waited for the clock would wait for ever.
            SimHooks.pauseTiming();
            RoboRioSim.setVInVoltage(REPLAY_COMPUTER_VOLTS);
            CompletableFuture<Throwable> result = new CompletableFuture<>();
            LogCapture log = new LogCapture();
            Logger.addDataReceiver(log);
            TestRobot robot =
                    new TestRobot(RobotMode.REPLAY) {
                        private int loops = 0;

                        @Override
                        public void robotPeriodic() {
                            super.robotPeriodic();
                            loops++;
                            pause(LOOPS_REPLAYED);
                            if (loops == 1) {
                                // No serial was read here, so none is compared.
                                assertFalse(LogCapture.alertOn("RobotIdentity/WrongRobot"));
                                assertFalse(LogCapture.alertOn("Robot/LowBattery"));
                            }
                            if (loops == LOOPS_REPLAYED) {
                                assertFalse(
                                        log.has("ReplayOutputs/SystemLoad/OverrunShare"),
                                        "the load of this computer is not the robot's");
                                checkSummary();
                                result.complete(null);
                            }
                        }
                    };
            Thread thread = new Thread(robot::startCompetition, "robot");
            thread.setDaemon(true);
            thread.setUncaughtExceptionHandler((t, failure) -> result.complete(failure));
            thread.start();
            Throwable failure = result.get(60, TimeUnit.SECONDS);
            if (failure != null) {
                throw new AssertionError("the replay failed", failure);
            }
        }

        /** Together the loops take more than a second, after which a load monitor would report. */
        private static void pause(int loops) {
            try {
                Thread.sleep(1500 / loops);
            } catch (InterruptedException e) {
                throw new IllegalStateException(e);
            }
        }

        private static void checkSummary() {
            String json = MatchSummary.shared().toJson();
            for (String part :
                    List.of(
                            "\"minBatteryVolts\":" + RECORDED_VOLTS,
                            "\"brownouts\":1",
                            "\"worstLoopSecs\":" + RECORDED_LOOP_SECS,
                            "\"Robot/LowBattery\":1",
                            // Raised on the robot only: no replay compares serial numbers.
                            "\"RobotIdentity/WrongRobot\":1")) {
                assertTrue(json.contains(part), () -> "expected " + part + " in " + json);
            }
            assertTrue(LogCapture.alertOn("Robot/LowBattery"));
            assertEquals(
                    0,
                    Thread.getAllStackTraces().keySet().stream()
                            .filter(thread -> thread.getName().equals("MatchSummaryWriter"))
                            .count(),
                    "a replay writes no summary files");
        }
    }
}
