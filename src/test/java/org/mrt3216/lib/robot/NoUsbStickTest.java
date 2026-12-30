// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Map;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.command3.Command;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.HALUtil;
import org.wpilib.hardware.hal.simulation.SimulatorJNI;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** A whole robot that believes it is a SystemCore, on a computer with no USB stick at {@code /U}. */
class NoUsbStickTest {
    @Test
    void theLogAndTheMatchSummaryAreSavedOnTheRobot(@TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(RobotProcess.class, directory, Map.of());
        try (Stream<Path> files = Files.list(directory.resolve("onboard"))) {
            Path log = files.filter(file -> file.toString().endsWith(".wpilog")).findFirst().orElseThrow();
            assertTrue(Files.size(log) > 1000, "the log has data in it");
        }
    }

    static final class RobotProcess {
        private RobotProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(RobotProcess::run);
        }

        private static void run() throws Exception {
            HAL.initialize();
            SimulatorJNI.setRuntimeType(HALUtil.RUNTIME_SYSTEMCORE);
            SimHooks.pauseTiming();
            Path folder = Path.of("onboard").toAbsolutePath();
            // Match summaries are only for matches on a field.
            DriverStationSim.setFmsAttached(true);
            DriverStationSim.setEventName("EVENT");
            LogCapture log = new LogCapture();
            Logger.addDataReceiver(log);
            TestRobot robot = new TestRobot();
            // Past the 15 seconds AdvantageKit waits for a stick.
            for (int i = 0; i < 40; i++) {
                DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
                DriverStationSim.setEnabled(i < 20);
                DriverStationSim.notifyNewData();
                SimHooks.stepTiming(0.5);
                log.loop(robot::loop);
            }
            boolean alertOn = LogCapture.alertOn("Robot/NoUsbStick");
            Logger.end();
            // The summary has its own thread.
            for (int i = 0; i < 200 && !saved(folder, ".summary.json"); i++) {
                Thread.sleep(20);
            }
            assertAll(
                    () -> assertTrue(saved(folder, ".wpilog"), "no log was saved"),
                    () -> assertTrue(saved(folder, ".summary.json"), "no match summary was saved"),
                    () -> assertTrue(alertOn, "the drive team was not told"));
        }

        private static boolean saved(Path folder, String ending) {
            String[] names = folder.toFile().list();
            return names != null && Arrays.stream(names).anyMatch(name -> name.endsWith(ending));
        }
    }

    private static final class TestRobot extends MrtRobot {
        TestRobot() {
            super(
                    new RobotSetup(
                            "Bench", RobotMode.REAL, false, "", new BuildInfo("project", "", "", "", "", 0)));
        }

        /** The test's folder in place of the robot's. */
        @Override
        Path storageLogFolder() {
            return Path.of("onboard").toAbsolutePath();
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
}
