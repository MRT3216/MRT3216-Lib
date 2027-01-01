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
import java.util.concurrent.atomic.AtomicReference;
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
    private static final double LOW_BATTERY_HOLD_SECS = 1.0;

    /** Longest wait for the low-battery alert, seconds. */
    private static final double ALERT_TIMEOUT_SECS = 10.0;

    /** Shortest worst loop a robot with a 20 ms loop can have, seconds. */
    private static final double LEAST_WORST_LOOP_SECS = 0.015;

    /** Argument that makes the robot in {@link RobotProcess} crash after some loops. */
    private static final String CRASH = "crash";

    private static final int LOOPS_BEFORE_CRASH = 11;

    private static final class MinimalRobot extends MrtRobot {
        private final boolean crash;
        private double firstLoopStart = Double.NaN;
        volatile int loops = 0;

        /** Wall-clock seconds from the start of the first loop to the alert; NaN until it is on. */
        volatile double alertSecs = Double.NaN;

        MinimalRobot(boolean crash) {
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
            this.crash = crash;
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
            if (loops == 0) {
                firstLoopStart = System.nanoTime() / 1e9;
            }
            super.robotPeriodic();
            loops++;
            if (Double.isNaN(alertSecs) && lowBatteryAlertOn()) {
                alertSecs = System.nanoTime() / 1e9 - firstLoopStart;
            }
            if (crash && loops >= LOOPS_BEFORE_CRASH) {
                throw new IllegalStateException("simulated robot crash");
            }
        }
    }

    @Test
    void aLogTimestampIsInNanoseconds() {
        assertEquals(1.0, MrtRobot.logTimestampSecs(1_000_000_000L), 1e-12);
        assertEquals(0.02, MrtRobot.logTimestampSecs(20_000_000L), 1e-12);
    }

    @Test
    void loopTimesAndTheLowBatteryHoldAreInSeconds() throws Exception {
        ProcessResult result = runRobot();
        String text = result.output();
        assertEquals(0, result.exitCode(), "the robot crashed or did not stop:\n" + text);

        double wallSecs = number(text, "wallSecs");
        double worstLoopSecs = number(text, "worstLoopSecs");
        double alertSecs = number(text, "alertSecs");
        assertEquals(11.0, number(text, "batteryVolts"), 0.01, "the simulated battery is low");
        assertAll(
                () ->
                        assertTrue(
                                worstLoopSecs > LEAST_WORST_LOOP_SECS && worstLoopSecs < wallSecs,
                                "the longest loop took "
                                        + worstLoopSecs
                                        + " s in a run of "
                                        + wallSecs
                                        + " s"),
                // The hold counts from the first loop's timestamp, taken just before this clock starts.
                () ->
                        assertTrue(
                                alertSecs > 0.5 * LOW_BATTERY_HOLD_SECS,
                                "the alert came on after only " + alertSecs + " s"),
                () ->
                        assertTrue(
                                alertSecs < 3.0 * LOW_BATTERY_HOLD_SECS,
                                "the alert took " + alertSecs + " s to come on"));
    }

    /** Otherwise the test above could pass on a robot that died after a few good loops. */
    @Test
    void aCrashInTheRobotFailsItsProcess() throws Exception {
        ProcessResult result = runRobot(CRASH);
        assertEquals(1, result.exitCode(), result.output());
        assertTrue(result.output().contains("simulated robot crash"), result.output());
    }

    private record ProcessResult(int exitCode, String output) {}

    /**
     * Runs the robot in its own JVM: AdvantageKit's logger starts only once per JVM, and another test
     * class starts it too.
     */
    private static ProcessResult runRobot(String... args) throws Exception {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        command.addAll(
                List.of("-cp", System.getProperty("java.class.path"), RobotProcess.class.getName()));
        command.addAll(List.of(args));
        Path output = Files.createTempFile("mrt-robot-timing", ".txt");
        try {
            Process process =
                    new ProcessBuilder(command)
                            .redirectErrorStream(true)
                            .redirectOutput(output.toFile())
                            .start();
            boolean exited;
            try {
                exited = process.waitFor(60, TimeUnit.SECONDS);
                if (!exited) {
                    process.destroyForcibly().waitFor();
                }
            } finally {
                process.destroyForcibly(); // also when the wait was interrupted; harmless if it ended
            }
            String text = Files.readString(output);
            assertTrue(exited, "the robot process did not end:\n" + text);
            return new ProcessResult(process.exitValue(), text);
        } finally {
            Files.deleteIfExists(output);
        }
    }

    /**
     * Runs the robot until its low-battery alert comes on and prints what the test checks. Exits with
     * 1 if the robot crashed, or did not stop when told to.
     */
    static final class RobotProcess {
        private RobotProcess() {}

        public static void main(String[] args) throws InterruptedException {
            HAL.initialize();
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            RoboRioSim.setVInVoltage(11.0); // low, so only the hold time keeps the alert off

            long start = System.nanoTime();
            MinimalRobot robot = new MinimalRobot(List.of(args).contains(CRASH));
            AtomicReference<Throwable> crash = new AtomicReference<>();
            Thread thread = new Thread(robot::startCompetition, "robot");
            thread.setDaemon(true);
            thread.setUncaughtExceptionHandler((t, e) -> crash.set(e));
            thread.start();
            boolean toCrash = List.of(args).contains(CRASH);
            long timeout = (long) (ALERT_TIMEOUT_SECS * 1e9);
            // A robot that is to crash runs until it does: on a slow computer the alert could come on
            // first, and stop it cleanly. The times are subtracted, which holds when nanoTime wraps.
            while (thread.isAlive()
                    && (toCrash || Double.isNaN(robot.alertSecs))
                    && System.nanoTime() - start < timeout) {
                Thread.sleep(10);
            }
            boolean stoppedByItself = !thread.isAlive();
            robot.endCompetition();
            thread.join(5000);
            boolean ok = !stoppedByItself && !thread.isAlive() && crash.get() == null;
            if (crash.get() != null) {
                crash.get().printStackTrace();
            }
            System.out.println("\"wallSecs\":" + (System.nanoTime() - start) / 1e9);
            System.out.println("\"batteryVolts\":" + RobotController.getBatteryVoltage());
            System.out.println("\"alertSecs\":" + robot.alertSecs);
            System.out.println("robot thread stopped: " + !thread.isAlive());
            System.out.println(MatchSummary.shared().toJson());
            System.out.flush();
            System.err.flush();
            Runtime.getRuntime().halt(ok ? 0 : 1);
        }
    }

    private static double number(String text, String key) {
        Matcher matcher = Pattern.compile("\"" + key + "\":([0-9.eE+-]+|NaN)").matcher(text);
        assertTrue(matcher.find(), "no " + key + " in:\n" + text);
        return Double.parseDouble(matcher.group(1));
    }
}
