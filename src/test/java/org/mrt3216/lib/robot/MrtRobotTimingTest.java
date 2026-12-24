// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;

/**
 * Starts a real {@link MrtRobot} in simulation and checks its clock against the wall clock: the loop
 * times in the match summary and the low-battery hold both come from AdvantageKit's timestamp, whose
 * unit has changed between versions (issue #142).
 */
class MrtRobotTimingTest {
    /** Shorter than the low-battery hold below, so the alert must still be off when the run ends. */
    private static final double RUN_SECS = 2.0;

    private static final double LOW_BATTERY_HOLD_SECS = 60.0;

    private static final class MinimalRobot extends MrtRobot {
        volatile int loops = 0;
        volatile boolean alertSeen = false;

        MinimalRobot() {
            super(
                    new RobotSetup(
                            "Test",
                            RobotMode.SIM,
                            false,
                            "",
                            new BuildInfo("test", "", "", "", "", 0),
                            11.8,
                            LOW_BATTERY_HOLD_SECS,
                            0.5));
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

        @Override
        public void robotPeriodic() {
            super.robotPeriodic();
            loops++;
            alertSeen |= lowBatteryAlertOn();
        }
    }

    /**
     * Runs the robot in its own JVM: AdvantageKit's logger starts only once per JVM, and another test
     * class starts it too.
     */
    @Test
    void loopTimesAndTheLowBatteryHoldAreInSeconds() throws Exception {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        command.addAll(
                List.of("-cp", System.getProperty("java.class.path"), RobotProcess.class.getName()));
        Path output = Files.createTempFile("mrt-robot-timing", ".txt");
        try {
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

            double wallSecs = number(text, "wallSecs");
            double volts = number(text, "batteryVolts");
            double worstLoopSecs = number(text, "worstLoopSecs");
            assertTrue(number(text, "loops") > 10, text);
            assertEquals(11.0, volts, 0.01, "the simulated battery is low");
            assertAll(
                    () -> assertTrue(worstLoopSecs > 0.0, "a loop time was recorded"),
                    () ->
                            assertTrue(
                                    worstLoopSecs < wallSecs,
                                    "one loop took " + worstLoopSecs + " s in a run of " + wallSecs + " s"),
                    () ->
                            assertEquals(
                                    0.0,
                                    number(text, "alertSeen"),
                                    "the alert came on before " + LOW_BATTERY_HOLD_SECS + " s disabled"));
        } finally {
            Files.deleteIfExists(output);
        }
    }

    /** Runs the robot for {@link #RUN_SECS} and prints what the test checks. */
    static final class RobotProcess {
        private RobotProcess() {}

        public static void main(String[] args) throws InterruptedException {
            HAL.initialize();
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            RoboRioSim.setVInVoltage(11.0); // low, so only the hold time keeps the alert off

            long start = System.nanoTime();
            MinimalRobot robot = new MinimalRobot();
            Thread thread = new Thread(robot::startCompetition, "robot");
            thread.setDaemon(true);
            thread.start();
            Thread.sleep((long) (RUN_SECS * 1000));
            robot.endCompetition();
            thread.join(5000);
            System.out.println("\"wallSecs\":" + (System.nanoTime() - start) / 1e9);
            System.out.println("\"batteryVolts\":" + RobotController.getBatteryVoltage());
            System.out.println("\"loops\":" + robot.loops);
            System.out.println("\"alertSeen\":" + (robot.alertSeen ? 1 : 0));
            System.out.println(MatchSummary.shared().toJson());
            System.out.flush();
            Runtime.getRuntime().halt(0);
        }
    }

    private static double number(String text, String key) {
        Matcher matcher = Pattern.compile("\"" + key + "\":([0-9.eE+-]+)").matcher(text);
        assertTrue(matcher.find(), "no " + key + " in:\n" + text);
        return Double.parseDouble(matcher.group(1));
    }
}
