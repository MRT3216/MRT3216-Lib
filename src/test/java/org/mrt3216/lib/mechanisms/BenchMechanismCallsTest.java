// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.util.Alert;

/**
 * Every call {@link BenchMechanism} makes to its IO, in order. The simulated motor shows only the
 * last one before each of its steps; a real motor acts on all of them.
 */
class BenchMechanismCallsTest {
    private static final double TOLERANCE = 0.02;
    private static final double HOTTEST_SO_FAR = 61.5;

    /** A motor that writes down what it is told and reads whatever the test sets. */
    private static final class RecordingIO implements MechanismIO {
        final List<String> calls = new ArrayList<>();
        double position = 0.0;
        double temperature = 0.0;
        double confirmedReset = Double.NaN;
        boolean fresh = true;
        boolean timed = true;
        boolean externalEncoder = false;

        @Override
        public void updateInputs(MotorInputs inputs) {
            calls.add("read");
            inputs.positionRotations = position;
            inputs.statorCurrentAmps = 80.0;
            inputs.temperatureCelsius = temperature;
            inputs.confirmedResetRotations = confirmedReset;
            inputs.positionFresh = fresh;
            inputs.positionTimed = timed;
            inputs.externalEncoder = externalEncoder;
        }

        @Override
        public void setPosition(double rotations) {
            calls.add("position " + rotations);
        }

        @Override
        public void setVoltage(double volts) {
            calls.add("volts " + volts);
        }

        @Override
        public void stop() {
            calls.add("stop");
        }

        @Override
        public void resetPosition(double rotations) {
            calls.add("reset " + rotations);
        }

        @Override
        public void periodic() {
            calls.add("periodic");
        }
    }

    private final RecordingIO io = new RecordingIO();
    private BenchMechanism mechanism;

    @BeforeEach
    void enable() {
        assertTrue(HAL.initialize());
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        mechanism = new BenchMechanism("Test/Calls", owner -> io, TOLERANCE);
    }

    @AfterEach
    void disable() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterSubsystem(mechanism);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            CommandScheduler.getInstance().run();
        }
    }

    /** The IO steps the YAMS simulation and sends the telemetry there. */
    @Test
    void theIoGetsItsOwnTurnAtTheEndOfEveryLoop() {
        loops(3);
        assertEquals(List.of("read", "periodic", "read", "periodic", "read", "periodic"), io.calls);
    }

    /** A stop in between would switch a real motor off and on again in every loop. */
    @Test
    void openLoopSendsNothingButItsVoltage() {
        Command volts = mechanism.runVoltsCommand(6.0);
        CommandScheduler.getInstance().schedule(volts);
        loops(1);
        io.calls.clear();
        loops(3);
        assertEquals(
                List.of(
                        "read", "periodic", "volts 6.0",
                        "read", "periodic", "volts 6.0",
                        "read", "periodic", "volts 6.0"),
                io.calls);
    }

    /** Voltage is the only way to move it, so the refusals must not get in its way. */
    @Test
    void anEncoderOutsideTheMotorDoesNotInterruptTheVoltage() {
        io.externalEncoder = true;
        CommandScheduler.getInstance().schedule(mechanism.runVoltsCommand(6.0));
        loops(1);
        io.calls.clear();
        loops(2);
        assertEquals(
                List.of("read", "periodic", "volts 6.0", "read", "periodic", "volts 6.0"), io.calls);
    }

    /** The same on the way to a goal, and while it is held with no command left. */
    @Test
    void aGoalIsNeverInterruptedByAStop() {
        Command goTo = mechanism.goToCommand(2.0);
        CommandScheduler.getInstance().schedule(goTo);
        loops(3);
        io.position = 2.0;
        loops(5);
        assertFalse(CommandScheduler.getInstance().isScheduled(goTo));
        loops(5);
        assertTrue(mechanism.atSetpoint());
        assertEquals("position 2.0", io.calls.stream().filter(call -> call.startsWith("p")).toList().get(1));
        assertFalse(io.calls.contains("stop"), io.calls.toString());
    }

    /** The new command takes over the hold before its own first goal, so nothing lets go in between. */
    @Test
    void aNewGoalTakesOverAHeldOneWithoutAStop() {
        holdAt(2.0);
        io.calls.clear();
        CommandScheduler.getInstance().schedule(mechanism.goToCommand(1.0));
        loops(2);
        assertEquals(List.of("read", "periodic", "position 1.0", "read", "periodic", "position 1.0"), io.calls);
    }

    private void holdAt(double rotations) {
        io.position = rotations;
        Command goTo = mechanism.goToCommand(rotations);
        CommandScheduler.getInstance().schedule(goTo);
        loops(5);
        assertFalse(CommandScheduler.getInstance().isScheduled(goTo));
        assertTrue(mechanism.atSetpoint());
    }

    /** In a group the hold is the group's own, so only the voltage itself can end it. */
    @Test
    void openLoopAfterAGoalInTheSameGroupEndsTheGoalAtOnce() {
        io.position = 2.0;
        boolean[] arrived = {false};
        Command group =
                Commands.sequence(
                        mechanism.goToCommand(2.0),
                        Commands.runOnce(() -> arrived[0] = mechanism.atSetpoint()),
                        mechanism.runVoltsCommand(3.0));
        CommandScheduler.getInstance().schedule(group);
        for (int i = 0; i < 20 && !io.calls.contains("volts 3.0"); i++) {
            loops(1);
        }
        assertTrue(arrived[0], "it held the goal before");
        assertTrue(io.calls.contains("volts 3.0"), io.calls.toString());
        assertFalse(mechanism.atSetpoint(), "in the loop of the voltage");
        assertTrue(Double.isNaN(mechanism.getGoalRotations()));
        loops(5);
        assertTrue(CommandScheduler.getInstance().isScheduled(group));
        assertFalse(mechanism.atSetpoint(), "still right where the goal was");
    }

    /** Two quiet loops are a hiccup. After the third, the motor has to show twice that it is there. */
    @Test
    void theThirdQuietLoopStartsTheArrivalOver() {
        for (int quiet : new int[] {2, 3}) {
            holdAt(2.0);
            io.fresh = false;
            loops(quiet);
            io.fresh = true;
            loops(1);
            assertEquals(quiet == 2, mechanism.atSetpoint(), "one position after " + quiet + " quiet loops");
            loops(1);
            assertTrue(mechanism.atSetpoint(), "two positions");
        }
    }

    /** With no times to go by, where the motor says it is still decides. */
    @Test
    void aMotorWhosePositionsHaveNoTimeIsNotAtAGoalItIsAwayFrom() {
        io.fresh = false;
        io.timed = false;
        loops(1);
        assertFalse(mechanism.atSetpoint(), "no goal");
        Command goTo = mechanism.goToCommand(2.0);
        CommandScheduler.getInstance().schedule(goTo);
        io.position = 1.0;
        loops(5);
        assertFalse(mechanism.atSetpoint(), "a rotation away");
        assertTrue(CommandScheduler.getInstance().isScheduled(goTo));
        io.position = 2.0;
        loops(1);
        assertFalse(CommandScheduler.getInstance().isScheduled(goTo));
    }

    /** Such a motor needs no new readings to be there, but it does need one since the goal was set. */
    @Test
    void aNewGoalIsNotReachedJustBecauseTheOldOneWas() {
        io.fresh = false;
        io.timed = false;
        holdAt(2.0);
        Command next = mechanism.goToCommand(1.0);
        CommandScheduler.getInstance().schedule(next);
        for (int loop = 0; loop < 5; loop++) {
            loops(1);
            assertFalse(mechanism.atSetpoint(), "still a rotation away, loop " + loop);
            assertTrue(CommandScheduler.getInstance().isScheduled(next), "loop " + loop);
        }
        io.position = 1.0;
        loops(1);
        assertFalse(CommandScheduler.getInstance().isScheduled(next));
    }

    @Test
    void everyWayToStopReachesTheMotor() {
        io.calls.clear();
        mechanism.stop();
        assertEquals(List.of("stop"), io.calls, "stop() with nothing running");

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        io.calls.clear();
        mechanism.periodic();
        assertTrue(io.calls.contains("stop"), "disabled");
    }

    @Test
    void exactlyTheToleranceAwayStillCounts() {
        MotorInputs inputs = new MotorInputs();
        for (double away : new double[] {0.25, -0.25}) { // exact in binary, unlike 0.02
            inputs.positionRotations = 2.0 + away;
            assertTrue(BenchMechanism.isAtSetpoint(2.0, inputs, 0.25), "at " + inputs.positionRotations);
            inputs.positionRotations = 2.0 + 1.01 * away;
            assertFalse(BenchMechanism.isAtSetpoint(2.0, inputs, 0.25), "at " + inputs.positionRotations);
        }
    }

    /** Homing at start-up is normal. Only a homing that failed is a fault for the drivers to see. */
    @Test
    void theAlertStaysOffWhileHomingAndComesOnWhenItFails() {
        String lost =
                "Test/Calls lost its position (motor reboot or failed homing). It stays stopped until homed.";
        mechanism.periodic();
        mechanism.setHome(0.5); // the motor never confirms it
        for (int i = 1; i < 25; i++) {
            mechanism.periodic();
            assertTrue(mechanism.positionLost(), "no goals yet, loop " + i);
            assertFalse(isAlertOn(lost), "loop " + i);
        }
        mechanism.periodic();
        assertTrue(isAlertOn(lost), "half a second is over");

        mechanism.setHome(0.0);
        io.confirmedReset = 0.0;
        for (int i = 0; i < 5; i++) {
            mechanism.periodic();
        }
        assertFalse(mechanism.positionLost());
        assertFalse(isAlertOn(lost));
    }

    /** The crew has to know which one it is. */
    @Test
    void theAlertsNameTheMechanismThatHasTheProblem() {
        String silent = " motor answers but its position is not updating. No goal counts as reached.";
        String outside =
                " will not home or go to a position. Its encoder is outside the motor,"
                        + " and how fast the motor notices a dead one is not measured yet.";
        RecordingIO otherIo = new RecordingIO();
        BenchMechanism other = new BenchMechanism("Test/OtherCalls", owner -> otherIo, TOLERANCE);
        try {
            otherIo.fresh = false;
            for (int i = 0; i < BenchMechanism.DISCONNECTED_ALERT_LOOPS; i++) {
                mechanism.periodic();
                other.periodic();
            }
            assertTrue(isAlertOn("Test/OtherCalls" + silent));
            assertFalse(isAlertOn("Test/Calls" + silent));
            otherIo.externalEncoder = true;
            mechanism.periodic();
            other.periodic();
            assertTrue(isAlertOn("Test/OtherCalls" + outside));
            assertFalse(isAlertOn("Test/Calls" + outside));
            otherIo.externalEncoder = false;
            otherIo.fresh = true;
            other.periodic(); // alerts outlive the mechanism
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(other);
        }
    }

    private static boolean isAlertOn(String text) {
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.level == Alert.Level.HIGH && alert.text.equals(text));
    }

    @Test
    void theMatchSummaryKeepsTheMotorsHighestTemperature() {
        for (double celsius : new double[] {40.0, HOTTEST_SO_FAR, 55.0}) {
            io.temperature = celsius;
            mechanism.periodic();
        }
        String summary = MatchSummary.shared().toJson();
        assertTrue(summary.contains("\"Test/Calls\":" + HOTTEST_SO_FAR), summary);
    }
}
