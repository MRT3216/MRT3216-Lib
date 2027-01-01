// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;

/**
 * The bench mechanism against the plain-WPILib sim IO: it reaches a setpoint, holds it, releases the
 * hold on a stop or a disable, its commands behave, and (the replay check) fed only the recorded
 * inputs it makes the same decisions. The robot is enabled for every test unless a test disables
 * it, because a disabled mechanism drops its goal.
 */
class BenchMechanismTest {
    private static final double TOLERANCE = 0.02;
    private static final int LOOPS = 200; // four seconds

    @BeforeAll
    static void initHal() {
        HAL.initialize();
    }

    @BeforeEach
    void enable() {
        setEnabled(true);
    }

    /**
     * Every mechanism a test made. A subsystem registers itself with the scheduler, so one left
     * registered would run its periodic in a later test's scheduler loop (a replay IO then reads past
     * its recording).
     */
    private static final List<BenchMechanism> CREATED = new ArrayList<>();

    private static BenchMechanism track(BenchMechanism mechanism) {
        CREATED.add(mechanism);
        return mechanism;
    }

    @AfterEach
    void disable() {
        CommandScheduler scheduler = CommandScheduler.getInstance();
        scheduler.cancelAll();
        for (BenchMechanism mechanism : CREATED) {
            scheduler.unregisterSubsystem(mechanism);
        }
        CREATED.clear();
        setEnabled(false);
    }

    private static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    private static MechanismIOSim newSimIO() {
        return new MechanismIOSim(DCMotor.getKrakenX60(1), 10.0, 0.05, 5.0);
    }

    private static BenchMechanism simMechanism() {
        return track(new BenchMechanism("Test/Bench", owner -> newSimIO(), TOLERANCE));
    }

    private static BenchMechanism simMechanism(SpyIO io) {
        return track(new BenchMechanism("Test/Bench", owner -> io, TOLERANCE));
    }

    /**
     * The sim IO with a window on what reached the motor: the applied volts and position setpoint of
     * the last update, so a test can check the output itself and not only the subsystem's state.
     */
    private static final class SpyIO implements MechanismIO {
        final MechanismIOSim sim = newSimIO();
        double lastAppliedVolts = Double.NaN;
        double lastSetpointRotations = Double.NaN;
        boolean rebootNow = false;
        boolean connected = true;
        /** Position resets still to come that change nothing in the motor. */
        int resetsToLose = 0;
        /** Whether the motor says it took a reset, one that changed nothing included. */
        boolean acknowledges = true;
        /** Whether each loop brings a new position. */
        boolean fresh = true;
        /** Whether the IO can tell. */
        boolean timed = true;
        /** Whether the motor takes the shortest way round. */
        boolean wraps = false;
        boolean externalEncoder = false;
        int stops = 0;
        double confirmedReset = Double.NaN;
        /** What the motor says its position is; NaN for where the sim is. */
        double reads = Double.NaN;
        /** When set, gets a copy of every loop's inputs, as a log would hold them. */
        List<MotorInputsAutoLogged> log = null;

        @Override
        public void updateInputs(MotorInputs inputs) {
            sim.updateInputs(inputs);
            inputs.resetOccurred = rebootNow;
            if (rebootNow) {
                sim.resetPosition(0.0); // it counts from zero again, wherever the mechanism is
                confirmedReset = Double.NaN;
                rebootNow = false;
            }
            if (!Double.isNaN(reads)) {
                inputs.positionRotations = reads;
            }
            inputs.connected = connected;
            inputs.confirmedResetRotations = confirmedReset;
            inputs.positionFresh = fresh;
            inputs.positionTimed = timed;
            inputs.continuousWrap = wraps;
            inputs.externalEncoder = externalEncoder;
            lastAppliedVolts = inputs.appliedVolts;
            lastSetpointRotations = inputs.setpointRotations;
            if (log != null) {
                MotorInputsAutoLogged logged = new MotorInputsAutoLogged();
                copyThroughLog((MotorInputsAutoLogged) inputs, logged);
                log.add(logged);
            }
        }

        @Override
        public void setPosition(double rotations) {
            sim.setPosition(rotations);
        }

        @Override
        public void setVelocity(double rotationsPerSec) {
            sim.setVelocity(rotationsPerSec);
        }

        @Override
        public void setVoltage(double volts) {
            sim.setVoltage(volts);
        }

        @Override
        public void stop() {
            stops++;
            sim.stop();
        }

        @Override
        public void setPid(double kP, double kI, double kD) {
            sim.setPid(kP, kI, kD);
        }

        @Override
        public void resetPosition(double rotations) {
            confirmedReset = acknowledges ? rotations : Double.NaN;
            if (resetsToLose > 0) {
                resetsToLose--;
                return;
            }
            sim.resetPosition(rotations);
        }

        @Override
        public void periodic() {
            sim.periodic();
        }
    }

    /** Runs goToCommand to its goal and ends it normally, as the scheduler does on arrival. */
    private static void driveToAndFinish(BenchMechanism mechanism, double rotations) {
        Command command = mechanism.goToCommand(rotations);
        command.initialize();
        for (int loops = 0; loops < LOOPS && !command.isFinished(); loops++) {
            loop(mechanism, command);
        }
        assertTrue(command.isFinished(), "did not reach " + rotations + " in " + LOOPS + " loops");
        command.end(false);
    }

    /** Asserts the motor got no output on the last update: no position setpoint and zero volts. */
    private static void assertMotorStopped(SpyIO io, String when) {
        assertTrue(Double.isNaN(io.lastSetpointRotations), when + ": no position setpoint");
        assertEquals(0.0, io.lastAppliedVolts, when + ": zero applied volts");
    }

    /** One robot loop: subsystem periodic first, then the command. */
    private static void loop(BenchMechanism mechanism, Command command) {
        mechanism.periodic();
        command.execute();
    }

    @Test
    void startsWithNoGoalAndNotAtSetpoint() {
        BenchMechanism mechanism = simMechanism();
        mechanism.periodic();
        assertFalse(mechanism.atSetpoint());
        assertTrue(Double.isNaN(mechanism.getGoalRotations()));
    }

    @Test
    void goToCommandDrivesToTheSetpointAndFinishes() {
        BenchMechanism mechanism = simMechanism();
        Command command = mechanism.goToCommand(2.0);
        command.initialize();
        int loops = 0;
        while (loops < LOOPS) {
            loop(mechanism, command);
            loops++;
            if (command.isFinished()) {
                break;
            }
        }

        assertTrue(command.isFinished(), "did not reach the setpoint in " + LOOPS + " loops");
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
        assertTrue(mechanism.atSetpoint());

        // A normal finish keeps the goal (issue #124).
        command.end(false);
        assertEquals(2.0, mechanism.getGoalRotations());
    }

    /**
     * With continuous wrapping the motor turns from 0.4 on to 0.6 for a goal of -0.4: the same angle, a
     * whole rotation away.
     */
    @Test
    void aGoalAcrossTheWrapPointIsReached() {
        double[][] goalAndStop = {{-0.4, 0.6}, {0.4, -0.6}, {0.0, 1.0}, {0.0, -3.0}, {-0.4, -0.4}};
        for (double[] c : goalAndStop) {
            for (double off : new double[] {0.0, 0.9 * TOLERANCE, -0.9 * TOLERANCE}) {
                SpyIO io = new SpyIO();
                io.wraps = true;
                io.reads = c[1] + off;
                BenchMechanism mechanism = simMechanism(io);
                Command command = mechanism.goToCommand(c[0]);
                command.initialize();
                for (int i = 0; i < 5; i++) {
                    loop(mechanism, command);
                }
                String what = "goal " + c[0] + ", at " + io.reads;
                assertTrue(command.isFinished(), what);
                assertEquals(io.reads, mechanism.getPositionRotations(), 0.0, "logged as it is");
                CommandScheduler.getInstance().unregisterSubsystem(mechanism);
            }
        }
    }

    @Test
    void onlyTheSameAngleCountsAndOnlyWhenItWraps() {
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        double[] notThere = {0.1, 0.5, 0.6 + 1.5 * TOLERANCE, 0.6 - 1.5 * TOLERANCE, 0.4, Double.NaN};
        inputs.continuousWrap = true;
        inputs.connected = true;
        for (double position : notThere) {
            inputs.positionRotations = position;
            assertFalse(BenchMechanism.isAtSetpoint(-0.4, inputs, TOLERANCE), "at " + position);
        }
        inputs.positionRotations = 0.6;
        assertFalse(BenchMechanism.isAtSetpoint(Double.NaN, inputs, TOLERANCE), "no goal");
        assertTrue(BenchMechanism.isAtSetpoint(-0.4, inputs, TOLERANCE));
        inputs.connected = false;
        assertFalse(BenchMechanism.isAtSetpoint(-0.4, inputs, TOLERANCE), "a silent motor");
        inputs.connected = true;
        // An arm or an elevator that is a rotation off is somewhere else.
        inputs.continuousWrap = false;
        assertFalse(BenchMechanism.isAtSetpoint(-0.4, inputs, TOLERANCE));
    }

    /** The motor was told to count from 0, so 1 is not the answer, whether it wraps or not. */
    @Test
    void aHomePositionAWholeRotationOffIsNotConfirmed() {
        SpyIO io = new SpyIO();
        io.wraps = true;
        io.reads = 1.0;
        BenchMechanism mechanism = simMechanism(io);
        mechanism.setHome(0.0);
        for (int i = 0; i < BenchMechanism.HOME_CONFIRM_LOOPS; i++) {
            mechanism.periodic();
        }
        assertTrue(mechanism.positionLost());

        // The same setup with the readings at 0 does confirm it, so nothing else held it back.
        io.reads = 0.0;
        mechanism.setHome(0.0);
        for (int i = 0; i < BenchMechanism.HOME_CONFIRM_LOOPS; i++) {
            mechanism.periodic();
        }
        assertFalse(mechanism.positionLost());
    }

    /** Values that are exact in binary, so the limit itself is tried: 0.25 off still counts. */
    @Test
    void exactlyTheToleranceAwayCounts() {
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        inputs.connected = true;
        inputs.positionRotations = 0.75;
        assertTrue(BenchMechanism.isAtSetpoint(0.5, inputs, 0.25));
        inputs.positionRotations = 1.75;
        assertFalse(BenchMechanism.isAtSetpoint(0.5, inputs, 0.25), "a rotation and 0.25 off");
        inputs.continuousWrap = true;
        assertTrue(BenchMechanism.isAtSetpoint(0.5, inputs, 0.25));
    }

    @Test
    void finishedGoToCommandHoldsAgainstADisplacement() {
        // An unloaded sim would sit at 2.0 even with the motor stopped, so push it off the goal
        // and check that periodic alone (no command) drives it back: only a held goal does that.
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);

        io.resetPosition(1.8);
        mechanism.periodic();
        assertFalse(mechanism.atSetpoint(), "displaced off the goal");
        assertEquals(2.0, io.lastSetpointRotations, "the position setpoint is still 2.0");
        assertTrue(io.lastAppliedVolts > 0.0, "driving back toward the goal");
        for (int i = 0; i < LOOPS; i++) {
            mechanism.periodic();
        }
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
        assertTrue(mechanism.atSetpoint(), "back at the held goal with no command running");
    }

    @Test
    void interruptedGoToCommandStopsTheMotor() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Command command = mechanism.goToCommand(2.0);
        command.initialize();
        for (int i = 0; i < 5; i++) {
            loop(mechanism, command);
        }
        assertFalse(command.isFinished(), "still on the way to the goal");
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal before the interrupt");

        command.end(true);
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "interrupted: no goal");
        assertFalse(mechanism.atSetpoint());
        // Through the IO: the controller lost its setpoint and the motor gets zero volts.
        mechanism.periodic();
        assertMotorStopped(io, "after the interrupt");
    }

    @Test
    void stopReleasesTheHoldAfterTheCommandFinished() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);
        assertTrue(mechanism.atSetpoint(), "holding before the stop");

        mechanism.stop();
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "stop clears the goal");
        assertFalse(mechanism.atSetpoint(), "stop clears atSetpoint at once");
        mechanism.periodic();
        assertMotorStopped(io, "after stop()");

        // Released: a displacement stays put instead of being driven back to 2.0.
        io.resetPosition(1.8);
        for (int i = 0; i < 50; i++) {
            mechanism.periodic();
        }
        assertEquals(1.8, mechanism.getPositionRotations(), 0.05);
        assertMotorStopped(io, "still released");
    }

    @Test
    void stopCommandRequiresTheMechanismAndReleasesTheHold() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);

        Command stop = mechanism.stopCommand();
        // Requiring the subsystem is what lets it interrupt a goToCommand that is still running.
        assertTrue(stop.hasRequirement(mechanism), "stopCommand takes the subsystem");
        stop.initialize();
        assertTrue(stop.isFinished(), "a one-shot command");
        stop.end(false);

        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "stopCommand clears the goal");
        assertFalse(mechanism.atSetpoint());
        mechanism.periodic();
        assertMotorStopped(io, "after stopCommand");
    }

    @Test
    void disableDropsTheHoldAndReEnableDoesNotResumeIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);
        assertTrue(mechanism.atSetpoint(), "holding before the disable");

        setEnabled(false);
        mechanism.periodic();
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "disable clears the goal");
        assertFalse(mechanism.atSetpoint(), "no setpoint while disabled");
        mechanism.periodic();
        assertMotorStopped(io, "while disabled");

        // Re-enabled with the mechanism moved off the old goal: it must not jump back to 2.0.
        setEnabled(true);
        io.resetPosition(1.8);
        for (int i = 0; i < 50; i++) {
            mechanism.periodic();
        }
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "re-enable sets no goal by itself");
        assertEquals(1.8, mechanism.getPositionRotations(), 0.05);
        assertMotorStopped(io, "after re-enable, before any new command");

        // A new command after re-enable works as before.
        driveToAndFinish(mechanism, 2.0);
        assertTrue(mechanism.atSetpoint(), "a new goal after re-enable is reached and held");
    }

    @Test
    void interruptedCommandStopsTheMotor() {
        BenchMechanism mechanism = simMechanism();
        Command command = mechanism.runVoltsCommand(6.0);
        command.initialize();
        for (int i = 0; i < 10; i++) {
            loop(mechanism, command);
        }
        double spinning = mechanism.getPositionRotations();
        assertTrue(spinning > 0.0);

        command.end(true);
        // Coasting stops at 0 V; after a few loops the position barely changes.
        for (int i = 0; i < 100; i++) {
            mechanism.periodic();
        }
        double settled = mechanism.getPositionRotations();
        for (int i = 0; i < 10; i++) {
            mechanism.periodic();
        }
        assertEquals(settled, mechanism.getPositionRotations(), 1e-3);
    }

    @Test
    void goToCommandRejectsAGoalThatIsNotARealNumber() {
        BenchMechanism mechanism = simMechanism();
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> mechanism.goToCommand(bad));
        }
    }

    @Test
    void stoppingClearsAtSetpointImmediately() {
        BenchMechanism mechanism = simMechanism();
        Command command = mechanism.goToCommand(0.0);
        command.initialize();
        for (int i = 0; i < 5; i++) {
            loop(mechanism, command);
        }
        assertTrue(mechanism.atSetpoint(), "already at zero");
        command.end(true);
        assertFalse(mechanism.atSetpoint());
    }

    @Test
    void simVelocityModeSettlesNearTheTarget() {
        MechanismIOSim io = new MechanismIOSim(DCMotor.getKrakenX60(1), 10.0, 0.05, 5.0);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.setVelocity(1.0);
        for (int i = 0; i < 150; i++) {
            io.updateInputs(inputs);
        }
        assertEquals(1.0, inputs.velocityRotationsPerSec, 0.05);
        assertTrue(Double.isNaN(inputs.setpointRotations), "no position setpoint in velocity mode");
    }

    @Test
    void simResetPositionAndPidTakeEffect() {
        MechanismIOSim io = new MechanismIOSim(DCMotor.getKrakenX60(1), 10.0, 0.05, 5.0);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.resetPosition(3.0);
        io.updateInputs(inputs);
        assertEquals(3.0, inputs.positionRotations, 0.01);

        // With zero gains the position loop applies no voltage, so the mechanism stays put.
        io.setPid(0.0, 0.0, 0.0);
        io.setPosition(0.0);
        for (int i = 0; i < 50; i++) {
            io.updateInputs(inputs);
        }
        assertEquals(3.0, inputs.positionRotations, 0.01);
        assertEquals(0.0, inputs.setpointRotations);
    }

    @Test
    void atSetpointIsDecidedFromLoggedInputsOnly() {
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        inputs.positionRotations = 1.99;
        assertTrue(BenchMechanism.isAtSetpoint(2.0, inputs, TOLERANCE));
        inputs.positionRotations = 1.9;
        assertFalse(BenchMechanism.isAtSetpoint(2.0, inputs, TOLERANCE));
        assertFalse(BenchMechanism.isAtSetpoint(Double.NaN, inputs, TOLERANCE));
    }

    /** Replays a list of recorded inputs, ignoring every command, as the empty IO does in replay. */
    private static final class ReplayIO implements MechanismIO {
        private final List<MotorInputsAutoLogged> recorded;
        private int index = 0;

        ReplayIO(List<MotorInputsAutoLogged> recorded) {
            this.recorded = recorded;
        }

        @Override
        public void updateInputs(MotorInputs inputs) {
            copyThroughLog(recorded.get(index++), (MotorInputsAutoLogged) inputs);
        }
    }

    /** Every field, the way AdvantageKit writes it to a log and reads it back in replay. */
    private static void copyThroughLog(MotorInputsAutoLogged from, MotorInputsAutoLogged to) {
        LogTable table = new LogTable(0);
        from.toLog(table);
        to.fromLog(table);
    }

    /**
     * A goal, a reboot, a motor that stops answering and comes back, homing and a goal again. The same
     * loops live and in replay: {@code io} is null in replay, where only the recorded inputs tell.
     */
    private static void rebootScenario(BenchMechanism mechanism, SpyIO io, Runnable afterLoop) {
        Command first = mechanism.goToCommand(1.0);
        first.initialize();
        commandLoops(mechanism, first, 100, afterLoop);
        first.end(false);
        if (io != null) {
            io.rebootNow = true;
        }
        periodicLoops(mechanism, 5, afterLoop);
        if (io != null) {
            io.connected = false;
        }
        periodicLoops(mechanism, 5, afterLoop);
        if (io != null) {
            io.connected = true;
        }
        periodicLoops(mechanism, 5, afterLoop);
        mechanism.setHome(0.5);
        periodicLoops(mechanism, 10, afterLoop);
        Command second = mechanism.goToCommand(1.0);
        second.initialize();
        commandLoops(mechanism, second, 100, afterLoop);
        second.end(false);
    }

    private static void commandLoops(
            BenchMechanism mechanism, Command command, int count, Runnable afterLoop) {
        for (int i = 0; i < count; i++) {
            loop(mechanism, command);
            afterLoop.run();
        }
    }

    private static void periodicLoops(BenchMechanism mechanism, int count, Runnable afterLoop) {
        for (int i = 0; i < count; i++) {
            mechanism.periodic();
            afterLoop.run();
        }
    }

    private static String decisions(BenchMechanism mechanism) {
        return "goal "
                + mechanism.getGoalRotations()
                + ", at setpoint "
                + mechanism.atSetpoint()
                + ", position lost "
                + mechanism.positionLost();
    }

    @Test
    void recordedInputsReplayThroughARebootAReconnectionAndHoming() {
        SpyIO io = new SpyIO();
        io.log = new ArrayList<>();
        BenchMechanism live = simMechanism(io);
        List<String> recorded = new ArrayList<>();
        rebootScenario(live, io, () -> recorded.add(decisions(live)));
        assertTrue(recorded.stream().anyMatch(d -> d.endsWith("position lost true")), "the reboot");
        assertTrue(live.atSetpoint(), "homed, and at the second goal");

        BenchMechanism replayed =
                track(new BenchMechanism("Test/BenchReplay", owner -> new ReplayIO(io.log), TOLERANCE));
        List<String> again = new ArrayList<>();
        rebootScenario(replayed, null, () -> again.add(decisions(replayed)));
        assertEquals(recorded, again);
    }

    @Test
    void recordedInputsReplayToTheSameDecisions() {
        // Record: a sim run to a setpoint. Capture each loop's inputs and decisions.
        BenchMechanism live = simMechanism();
        Command command = live.goToCommand(2.0);
        command.initialize();
        List<MotorInputsAutoLogged> recordedInputs = new ArrayList<>();
        List<Boolean> recordedAtSetpoint = new ArrayList<>();
        List<Double> recordedGoal = new ArrayList<>();
        for (int i = 0; i < 100; i++) {
            loop(live, command);
            // BenchMechanism keeps its inputs private; the sim position is its public view of them.
            MotorInputsAutoLogged snapshot = new MotorInputsAutoLogged();
            snapshot.positionRotations = live.getPositionRotations();
            snapshot.positionFresh = true; // as the sim says in every loop
            snapshot.positionTimed = true;
            recordedInputs.add(snapshot);
            recordedAtSetpoint.add(live.atSetpoint());
            recordedGoal.add(live.getGoalRotations());
        }
        assertTrue(recordedAtSetpoint.contains(true), "the recording should reach the setpoint");

        // Replay: a mechanism with no hardware, the same commands, only the recorded inputs.
        BenchMechanism replayed =
                track(new BenchMechanism("Test/BenchReplay", owner -> new ReplayIO(recordedInputs), TOLERANCE));
        Command replayCommand = replayed.goToCommand(2.0);
        replayCommand.initialize();
        for (int i = 0; i < 100; i++) {
            loop(replayed, replayCommand);
            assertEquals(recordedAtSetpoint.get(i), replayed.atSetpoint(), "atSetpoint, loop " + i);
            assertEquals(recordedGoal.get(i), replayed.getGoalRotations(), "goal, loop " + i);
            assertEquals(
                    recordedInputs.get(i).positionRotations,
                    replayed.getPositionRotations(),
                    "position, loop " + i);
        }
    }

    // --- Through the command scheduler, as on the robot (Codex's review of 9fa0651) ---

    /** Runs scheduler loops (subsystem periodic, then commands) until {@code done}, at most LOOPS. */
    private static void runUntil(BooleanSupplier done) {
        CommandScheduler scheduler = CommandScheduler.getInstance();
        for (int loops = 0; loops < LOOPS && !done.getAsBoolean(); loops++) {
            scheduler.run();
        }
        assertTrue(done.getAsBoolean(), "did not happen in " + LOOPS + " scheduler loops");
    }

    private static void runLoops(int loops) {
        for (int i = 0; i < loops; i++) {
            CommandScheduler.getInstance().run();
        }
    }

    @Test
    void anotherCommandTakingTheSubsystemEndsTheHoldEvenWithoutOutput() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runUntil(() -> !scheduler.isScheduled(goTo));
        assertEquals(2.0, mechanism.getGoalRotations(), "holding after a normal finish");

        // Requires the mechanism, never sets an output (like an empty default command).
        Command quiet = Commands.run(() -> {}, mechanism);
        scheduler.schedule(quiet);
        scheduler.run();
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "the new owner ended the hold");
        assertFalse(mechanism.atSetpoint());
        scheduler.run();
        assertMotorStopped(io, "while the other command owns the subsystem");
    }

    @Test
    void theHoldStaysWhileTheGroupThatSetItStillRuns() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        // The group owns the subsystem the whole time, so the hold is its own after the go-to ends.
        Command group = Commands.sequence(mechanism.goToCommand(2.0), Commands.run(() -> {}));
        scheduler.schedule(group);
        runUntil(mechanism::atSetpoint);
        runLoops(10);
        assertTrue(scheduler.isScheduled(group));
        assertEquals(2.0, mechanism.getGoalRotations(), "still holding inside the group");
        io.resetPosition(1.8);
        runLoops(LOOPS);
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
    }

    @Test
    void scheduledStopCommandInterruptsARunningGoToAndItsGoalNeverComesBack() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runLoops(5);
        assertTrue(scheduler.isScheduled(goTo), "still on the way");
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal");

        scheduler.schedule(mechanism.stopCommand());
        assertFalse(scheduler.isScheduled(goTo), "stopCommand interrupted the go-to command");
        for (int i = 0; i < 50; i++) {
            scheduler.run();
            assertTrue(Double.isNaN(mechanism.getGoalRotations()), "goal reasserted at loop " + i);
        }
        assertMotorStopped(io, "after the scheduled stop");
    }

    @Test
    void disablingDuringARunningGoToStopsItAndReEnableDoesNotResumeIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runLoops(5);
        assertTrue(scheduler.isScheduled(goTo));

        setEnabled(false);
        scheduler.run();
        assertFalse(scheduler.isScheduled(goTo), "the scheduler cancels it when disabled");
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "disable cleared the goal");
        scheduler.run();
        assertMotorStopped(io, "while disabled");

        setEnabled(true);
        for (int i = 0; i < 50; i++) {
            scheduler.run();
            assertTrue(Double.isNaN(mechanism.getGoalRotations()), "resumed a goal at loop " + i);
        }
        assertMotorStopped(io, "after re-enable, with no new command");
    }

    /** The goal is gone, stays gone for 50 loops, and the motor gets nothing. */
    private static void assertStaysStopped(BenchMechanism mechanism, SpyIO io, String when) {
        for (int i = 0; i < 50; i++) {
            CommandScheduler.getInstance().run();
            assertTrue(Double.isNaN(mechanism.getGoalRotations()), when + ": goal back at loop " + i);
            assertFalse(mechanism.atSetpoint(), when + ": atSetpoint at loop " + i);
            assertMotorStopped(io, when + ", loop " + i);
        }
    }

    @Test
    void stopDuringARunningGoToEndsTheCommandAndTheMotorStaysStopped() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runLoops(5);
        assertTrue(scheduler.isScheduled(goTo), "still on the way");
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal");

        mechanism.stop();
        assertFalse(scheduler.isScheduled(goTo), "stop() ended the command");
        assertStaysStopped(mechanism, io, "after stop()");

        // Nothing is left behind: the same command works again.
        scheduler.schedule(goTo);
        runUntil(() -> !scheduler.isScheduled(goTo));
        assertEquals(2.0, mechanism.getGoalRotations(), "a new go-to reaches and holds its goal");
        assertTrue(mechanism.atSetpoint());
    }

    @Test
    void stopFromInsideTheSchedulerLoopEndsARunningGoTo() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        boolean[] stopNow = {false};
        // A command of something else, one before and one after the go-to in the loop, calls stop().
        for (boolean stopperFirst : new boolean[] {true, false}) {
            stopNow[0] = false;
            Command stopper =
                    Commands.run(
                            () -> {
                                if (stopNow[0]) {
                                    mechanism.stop();
                                }
                            });
            Command goTo = mechanism.goToCommand(mechanism.getPositionRotations() + 2.0);
            scheduler.schedule(stopperFirst ? stopper : goTo);
            scheduler.schedule(stopperFirst ? goTo : stopper);
            runLoops(5);
            assertTrue(scheduler.isScheduled(goTo), "still on the way");

            stopNow[0] = true;
            scheduler.run();
            assertFalse(scheduler.isScheduled(goTo), "stop() ended the command");
            stopNow[0] = false; // one call has to be enough
            assertStaysStopped(mechanism, io, "stopperFirst=" + stopperFirst);
            scheduler.cancel(stopper);
        }
    }

    @Test
    void stopDuringAGroupEndsTheWholeGroup() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command group = Commands.sequence(mechanism.goToCommand(2.0), mechanism.goToCommand(3.0));
        scheduler.schedule(group);
        runLoops(5);

        mechanism.stop();
        assertFalse(scheduler.isScheduled(group), "stop() ended the group");
        assertStaysStopped(mechanism, io, "the group's next step never runs");
    }

    @Test
    void stopDuringRunVoltsEndsTheCommand() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command volts = mechanism.runVoltsCommand(6.0);
        scheduler.schedule(volts);
        runLoops(5);
        assertEquals(6.0, io.lastAppliedVolts, "running open loop");

        mechanism.stop();
        assertFalse(scheduler.isScheduled(volts), "stop() ended the command");
        assertStaysStopped(mechanism, io, "after stop()");
    }

    @Test
    void aGoToThatRunsWhileDisabledStillFinishesAfterReEnable() {
        // Each disabled loop clears the goal and its owner under a command that keeps running; the
        // command has to own the goal it sets again, or periodic clears it forever.
        BenchMechanism mechanism = simMechanism();
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0).ignoringDisable(true);
        setEnabled(false);
        scheduler.schedule(goTo);
        runLoops(5);
        assertTrue(scheduler.isScheduled(goTo), "runs while disabled");

        setEnabled(true);
        runUntil(() -> !scheduler.isScheduled(goTo));
        assertEquals(2.0, mechanism.getGoalRotations());
        assertTrue(mechanism.atSetpoint());
    }

    @Test
    void aNewGoToReplacesAHeldGoalInItsFirstLoop() {
        BenchMechanism mechanism = simMechanism();
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command first = mechanism.goToCommand(2.0);
        scheduler.schedule(first);
        runUntil(() -> !scheduler.isScheduled(first));
        assertTrue(mechanism.atSetpoint(), "holding the first goal");

        scheduler.schedule(mechanism.goToCommand(1.0));
        scheduler.run();
        assertEquals(1.0, mechanism.getGoalRotations(), "the new goal, with no loop in between");
        assertFalse(mechanism.atSetpoint(), "no longer at the old goal");
    }

    @Test
    void aReusedConditionalCommandEndsItsEarlierHold() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        boolean[] drive = {true};
        // One command object, as on a button binding: drives on the first press, quiet on the next.
        Command reused =
                Commands.either(
                        mechanism.goToCommand(2.0), Commands.run(() -> {}, mechanism), () -> drive[0]);
        scheduler.schedule(reused);
        runUntil(() -> !scheduler.isScheduled(reused));
        runLoops(5);
        assertEquals(2.0, mechanism.getGoalRotations(), "still holding with no owner");
        assertTrue(mechanism.atSetpoint());

        drive[0] = false;
        scheduler.schedule(reused);
        scheduler.run();
        assertTrue(scheduler.isScheduled(reused), "the quiet branch owns the subsystem");
        assertStaysStopped(mechanism, io, "under the quiet branch");
    }

    private enum Phase {
        FIRST_GO_TO,
        HOLDING,
        DISABLED,
        RE_ENABLED,
        SECOND_GO_TO
    }

    /**
     * One scripted run, the same live and in replay: a go-to command that finishes and holds, a
     * disable, a re-enable, then a new go-to command. {@code afterLoop} gets the phase after every
     * loop.
     */
    private static void disableScenario(BenchMechanism mechanism, Consumer<Phase> afterLoop) {
        goToPhase(mechanism, 2.0, Phase.FIRST_GO_TO, afterLoop);
        idlePhase(mechanism, Phase.HOLDING, afterLoop);
        setEnabled(false);
        idlePhase(mechanism, Phase.DISABLED, afterLoop);
        setEnabled(true);
        idlePhase(mechanism, Phase.RE_ENABLED, afterLoop);
        goToPhase(mechanism, 1.0, Phase.SECOND_GO_TO, afterLoop);
    }

    private static void goToPhase(
            BenchMechanism mechanism, double rotations, Phase phase, Consumer<Phase> afterLoop) {
        Command command = mechanism.goToCommand(rotations);
        command.initialize();
        for (int i = 0; i < LOOPS && !command.isFinished(); i++) {
            loop(mechanism, command);
            afterLoop.accept(phase);
        }
        assertTrue(command.isFinished(), phase + " did not finish");
        command.end(false);
    }

    private static void idlePhase(
            BenchMechanism mechanism, Phase phase, Consumer<Phase> afterLoop) {
        for (int i = 0; i < 10; i++) {
            mechanism.periodic();
            afterLoop.accept(phase);
        }
    }

    @Test
    void recordedInputsReplayToTheSameDecisionsAcrossADisableAndReEnable() {
        // Record: the sim run. The enabled state is the Driver Station's, which AdvantageKit logs and
        // replays; the scenario sets it the same way both times.
        BenchMechanism live = simMechanism();
        List<MotorInputsAutoLogged> recordedInputs = new ArrayList<>();
        List<Boolean> recordedAtSetpoint = new ArrayList<>();
        List<Double> recordedGoal = new ArrayList<>();
        disableScenario(
                live,
                phase -> {
                    MotorInputsAutoLogged snapshot = new MotorInputsAutoLogged();
                    snapshot.positionRotations = live.getPositionRotations();
                    snapshot.positionFresh = true; // as the sim says in every loop
                    snapshot.positionTimed = true;
                    recordedInputs.add(snapshot);
                    recordedAtSetpoint.add(live.atSetpoint());
                    recordedGoal.add(live.getGoalRotations());

                    // The recording itself is right in every phase, not only the same in replay.
                    double goal =
                            switch (phase) {
                                case FIRST_GO_TO, HOLDING -> 2.0;
                                case DISABLED, RE_ENABLED -> Double.NaN;
                                case SECOND_GO_TO -> 1.0;
                            };
                    assertEquals(goal, live.getGoalRotations(), "goal while " + phase);
                    switch (phase) {
                        case HOLDING -> assertTrue(live.atSetpoint(), "at the goal while holding");
                        case DISABLED, RE_ENABLED ->
                                assertFalse(live.atSetpoint(), "no setpoint while " + phase);
                        case FIRST_GO_TO, SECOND_GO_TO -> {} // on the way; goToPhase checks arrival
                    }
                });
        assertTrue(live.atSetpoint(), "the second command finished at its goal");
        assertEquals(1.0, live.getPositionRotations(), TOLERANCE);

        // Replay: no hardware, the same script, only the recorded inputs.
        BenchMechanism replayed =
                track(new BenchMechanism("Test/BenchReplay", owner -> new ReplayIO(recordedInputs), TOLERANCE));
        int[] loop = {0};
        disableScenario(
                replayed,
                phase -> {
                    int i = loop[0]++;
                    assertEquals(recordedAtSetpoint.get(i), replayed.atSetpoint(), "atSetpoint, loop " + i);
                    assertEquals(recordedGoal.get(i), replayed.getGoalRotations(), "goal, loop " + i);
                });
        assertEquals(recordedInputs.size(), loop[0], "the replay ran the same loops");
    }

    // --- A motor that reboots or stops answering (issues #120 and #125) ---

    @Test
    void aRebootEndsAHoldAndRefusesGoalsUntilHomed() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runUntil(() -> !scheduler.isScheduled(goTo));
        assertFalse(mechanism.positionLost());
        assertFalse(isAlertOn(LOST));

        io.rebootNow = true;
        scheduler.run();
        assertTrue(mechanism.positionLost());
        assertTrue(isAlertOn(LOST));
        runLoops(5);
        assertTrue(isAlertOn(LOST), "it stays on until homing, not for one loop");
        assertStaysStopped(mechanism, io, "after the reboot");

        // A new goal is measured from the wrong zero: nothing may move, and it may not finish.
        Command refused = mechanism.goToCommand(1.0);
        scheduler.schedule(refused);
        assertStaysStopped(mechanism, io, "a goal while the position is lost");
        assertTrue(scheduler.isScheduled(refused), "a sequence waits here");
        scheduler.cancel(refused);

        // Homing can still move it, and makes goals work again.
        Command homing = mechanism.runVoltsCommand(-1.0);
        scheduler.schedule(homing);
        runLoops(3);
        assertEquals(-1.0, io.lastAppliedVolts, "open loop still works for homing");
        scheduler.cancel(homing);
        mechanism.setHome(0.5);
        assertTrue(mechanism.positionLost(), "not trusted before the motor reports it");
        scheduler.schedule(goTo);
        runUntil(() -> !mechanism.positionLost());
        assertFalse(isAlertOn(LOST), "confirmed homing clears it");
        runUntil(() -> !scheduler.isScheduled(goTo));
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
    }

    /** Homing tells the motor its new count, and drops a goal measured from the old one. */
    @Test
    void homingSetsTheMotorsCountAndDropsTheGoal() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);

        mechanism.setHome(0.5);
        assertTrue(Double.isNaN(mechanism.getGoalRotations()));
        assertFalse(mechanism.atSetpoint());
        mechanism.periodic();
        assertEquals(0.5, mechanism.getPositionRotations(), TOLERANCE);
        assertStaysStopped(mechanism, io, "after homing");
        assertEquals(0.5, mechanism.getPositionRotations(), 0.05);
    }

    /**
     * A rebooted mechanism at 0 in the motor's count, really at 0.5. The motor says it took the home
     * position, but its count does not change.
     */
    private static BenchMechanism rebootedAndWriteLost(SpyIO io) {
        BenchMechanism mechanism = simMechanism(io);
        mechanism.periodic();
        io.rebootNow = true;
        mechanism.periodic();
        assertTrue(mechanism.positionLost());
        io.resetsToLose = 1;
        mechanism.setHome(0.5);
        return mechanism;
    }

    @Test
    void aHomePositionTheMotorNeverTakesOnKeepsItLocked() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = rebootedAndWriteLost(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        assertStaysStopped(mechanism, io, "with the write lost");
        assertTrue(mechanism.positionLost());
        assertTrue(isAlertOn(LOST));

        // Too late, even with everything a homing needs.
        io.sim.resetPosition(0.5);
        assertEquals(0.5, io.confirmedReset);
        assertStaysStopped(mechanism, io, "after the time to confirm is over");
        assertTrue(mechanism.positionLost());

        // Homed again, with a write that works, the waiting command goes on.
        mechanism.setHome(0.5);
        runUntil(() -> !scheduler.isScheduled(goTo));
        assertFalse(mechanism.positionLost());
        assertFalse(isAlertOn(LOST));
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
    }

    /** The empty IO: every command does nothing, and the position reads zero. */
    @Test
    void anIoThatCannotResetThePositionIsNeverHomed() {
        BenchMechanism mechanism =
                track(new BenchMechanism("Test/NoReset", owner -> new MechanismIO() {}, TOLERANCE));
        mechanism.setHome(0.5);
        for (int i = 0; i < 50; i++) {
            mechanism.periodic();
            assertTrue(mechanism.positionLost(), "loop " + i);
        }
        assertTrue(
                isAlertOn(
                        "Test/NoReset lost its position (motor reboot or failed homing). It stays stopped until homed."));
    }

    /** The write reaches the motor late: half a second is allowed, and no more. */
    @Test
    void aHomePositionIsWaitedForHalfASecond() {
        for (int late : new int[] {20, 21}) {
            SpyIO io = new SpyIO();
            BenchMechanism mechanism = rebootedAndWriteLost(io);
            for (int i = 0; i < late; i++) {
                mechanism.periodic();
                assertTrue(mechanism.positionLost());
            }
            io.sim.resetPosition(0.5);
            for (int i = 0; i < 5; i++) {
                assertTrue(mechanism.positionLost());
                mechanism.periodic();
            }
            assertEquals(late == 21, mechanism.positionLost(), late + " loops late");
        }
    }

    /**
     * A mechanism whose motor already counts {@code rotations}, with a reading that shows it: the
     * position alone never says whether a home position written now was taken.
     */
    private static BenchMechanism alreadyReading(SpyIO io, double rotations) {
        BenchMechanism mechanism = simMechanism(io);
        io.sim.resetPosition(rotations);
        mechanism.periodic();
        assertEquals(rotations, mechanism.getPositionRotations(), 1e-9);
        assertFalse(mechanism.positionLost());
        return mechanism;
    }

    private static void assertNeverHomed(BenchMechanism mechanism, double rotations) {
        for (int i = 0; i < 60; i++) {
            mechanism.periodic();
            assertEquals(rotations, mechanism.getPositionRotations(), TOLERANCE, "it reads home");
            assertTrue(mechanism.positionLost(), "loop " + i);
        }
        assertTrue(isAlertOn(LOST));
    }

    @Test
    void aResetThatDidNothingIsNotHomedByAnOldPositionThatMatches() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = alreadyReading(io, 0.5);
        io.resetsToLose = 1;
        io.acknowledges = false;
        mechanism.setHome(0.5);
        assertNeverHomed(mechanism, 0.5);
    }

    @Test
    void aFrozenOldPositionThatMatchesDoesNotHome() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = alreadyReading(io, 0.5);
        io.fresh = false; // the motor said yes, but nothing has arrived since
        mechanism.setHome(0.5);
        assertNeverHomed(mechanism, 0.5);
    }

    @Test
    void aConfirmationOfAnotherPositionDoesNotHome() {
        for (double other : new double[] {-0.5, 0.0, 0.51}) { // 0.51 is within the tolerance of 0.5
            SpyIO io = new SpyIO();
            BenchMechanism mechanism = alreadyReading(io, 0.5);
            mechanism.setHome(0.5);
            io.confirmedReset = other;
            assertNeverHomed(mechanism, 0.5);
        }
    }

    @Test
    void homingTakesFiveNewReadingsInARow() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        mechanism.setHome(0.5);
        periodicStillLost(mechanism, 4);
        io.fresh = false;
        periodicStillLost(mechanism, 3); // an old reading neither counts nor starts it over
        io.fresh = true;

        io.sim.resetPosition(0.6); // one reading somewhere else does
        periodicStillLost(mechanism, 1);
        io.sim.resetPosition(0.5);
        periodicStillLost(mechanism, 4);

        io.confirmedReset = Double.NaN; // and so does losing the motor's word
        periodicStillLost(mechanism, 1);
        io.confirmedReset = 0.5;
        periodicStillLost(mechanism, 4);
        mechanism.periodic();
        assertFalse(mechanism.positionLost());
        assertFalse(isAlertOn(LOST));
    }

    @Test
    void homingAgainStartsTheReadingsOver() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        mechanism.setHome(0.5);
        periodicStillLost(mechanism, 4);
        mechanism.setHome(0.5);
        periodicStillLost(mechanism, 4);
        mechanism.periodic();
        assertFalse(mechanism.positionLost());
    }

    /** The simulation robots use, with nothing of the test in between. */
    @Test
    void thePlainSimulationCanBeHomed() {
        MechanismIOSim io = newSimIO();
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        assertTrue(Double.isNaN(inputs.confirmedResetRotations), "nothing was reset yet");

        BenchMechanism mechanism =
                track(new BenchMechanism("Test/Bench", owner -> io, TOLERANCE));
        for (double home : new double[] {0.5, -1.25}) {
            mechanism.setHome(home);
            periodicStillLost(mechanism, 4);
            mechanism.periodic();
            assertFalse(mechanism.positionLost());
            assertEquals(home, mechanism.getPositionRotations(), TOLERANCE);
        }
    }

    private static void periodicStillLost(BenchMechanism mechanism, int loops) {
        for (int i = 0; i < loops; i++) {
            mechanism.periodic();
            assertTrue(mechanism.positionLost(), "loop " + i);
        }
    }

    @Test
    void aMotorThatStopsAnsweringDuringHomingIsNotHomed() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        mechanism.setHome(0.5);
        io.connected = false; // everything else still looks right
        assertNeverHomed(mechanism, 0.5);
    }

    @Test
    void aRebootDuringHomingFailsIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        mechanism.setHome(0.5);
        io.rebootNow = true; // this loop still reads the new position, the motor has already lost it
        mechanism.periodic();
        assertTrue(mechanism.positionLost());
        mechanism.periodic();
        assertTrue(mechanism.positionLost());
        assertTrue(isAlertOn(LOST));
    }

    /** Driven by voltage, the old count can pass the home position by itself. */
    @Test
    void drivingTheMechanismBeforeHomingIsConfirmedFailsIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = rebootedAndWriteLost(io);
        Command volts = mechanism.runVoltsCommand(6.0);
        volts.initialize();
        for (int i = 0; i < 20; i++) {
            loop(mechanism, volts);
            assertTrue(mechanism.positionLost(), "at " + mechanism.getPositionRotations());
        }
        assertTrue(mechanism.getPositionRotations() > 0.5, "it passed the home position");
        volts.end(true);
    }

    /** Too little voltage to move it, so every reading stays at the home position. */
    @Test
    void anyVoltageBeforeHomingIsConfirmedFailsIt() {
        for (double tiny : new double[] {0.001, -0.001}) {
            SpyIO io = new SpyIO();
            BenchMechanism mechanism = simMechanism(io);
            mechanism.setHome(0.5);
            Command volts = mechanism.runVoltsCommand(tiny);
            volts.initialize();
            loop(mechanism, volts);
            volts.end(true);
            assertNeverHomed(mechanism, 0.5);
        }
    }

    @Test
    void drivingAHomedMechanismByVoltageKeepsItsPosition() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command volts = mechanism.runVoltsCommand(6.0);
        scheduler.schedule(volts);
        runLoops(5);
        assertEquals(6.0, io.lastAppliedVolts);
        scheduler.cancel(volts);
        assertFalse(mechanism.positionLost());
        driveToAndFinish(mechanism, 2.0);
    }

    @Test
    void aHomePositionThatIsNotARealNumberIsRefused() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            SpyIO io = new SpyIO();
            BenchMechanism mechanism = simMechanism(io);
            mechanism.setHome(bad);
            assertTrue(mechanism.positionLost());
            mechanism.periodic();
            assertTrue(mechanism.positionLost());
            assertTrue(isAlertOn(LOST));
            assertEquals(0.0, mechanism.getPositionRotations(), "the motor was not told");
        }
    }

    @Test
    void aToleranceThatIsNotAboveZeroIsRefused() {
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, 0.0, -0.02}) {
            assertThrows(
                    IllegalArgumentException.class,
                    () -> new BenchMechanism("Test/Bench", owner -> new MechanismIO() {}, bad));
        }
    }

    @Test
    void aDisconnectedMotorRaisesAnAlertAndCountsInTheMatchSummary() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = track(new BenchMechanism("Test/Unplugged", owner -> io, TOLERANCE));
        String alert = "Test/Unplugged motor is disconnected.";
        mechanism.periodic();
        assertFalse(isAlertOn(alert));

        for (int outage = 0; outage < 2; outage++) { // a second hiccup does not add to the first
            io.connected = false;
            for (int i = 0; i < 24; i++) {
                mechanism.periodic();
                assertFalse(isAlertOn(alert), "a short hiccup, loop " + i);
            }
            io.connected = true;
            mechanism.periodic();
        }
        assertFalse(MatchSummary.shared().toJson().contains("\"Test/Unplugged\":1"));

        io.connected = false;
        for (int i = 0; i < 25; i++) {
            mechanism.periodic();
        }
        assertTrue(isAlertOn(alert));
        String summary = MatchSummary.shared().toJson();
        assertTrue(summary.contains("\"Test/Unplugged\":1"), summary);

        io.connected = true;
        mechanism.periodic();
        assertFalse(isAlertOn(alert));
    }

    private static final String LOST =
            "Test/Bench lost its position (motor reboot or failed homing). It stays stopped until homed.";

    private static boolean isAlertOn(String text) {
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.text.equals(text));
    }

    @Test
    void aRebootDuringAGroupEndsTheWholeGroup() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        boolean[] nextStepRan = {false};
        Command group =
                Commands.sequence(
                        mechanism.goToCommand(2.0), Commands.runOnce(() -> nextStepRan[0] = true));
        scheduler.schedule(group);
        runLoops(5);
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal");

        io.rebootNow = true;
        scheduler.run();
        assertFalse(scheduler.isScheduled(group));
        assertFalse(nextStepRan[0], "not in the loop of the reboot either");
        assertStaysStopped(mechanism, io, "after the reboot");
        assertFalse(nextStepRan[0], "the group does not go on without the mechanism");
    }

    /** The step would have ended in this very loop, and the next one begun. */
    @Test
    void aRebootInTheLoopOfTheArrivalDoesNotStartTheNextStep() {
        CommandScheduler scheduler = CommandScheduler.getInstance();
        int arrival = 0;
        for (boolean reboot : new boolean[] {false, true}) {
            SpyIO io = new SpyIO();
            BenchMechanism mechanism = simMechanism(io);
            boolean[] nextStepRan = {false};
            Command group =
                    Commands.sequence(
                            mechanism.goToCommand(2.0),
                            Commands.run(() -> nextStepRan[0] = true));
            scheduler.schedule(group);
            if (!reboot) {
                while (!mechanism.atSetpoint() && arrival < LOOPS) {
                    scheduler.run();
                    arrival++;
                }
                assertTrue(mechanism.atSetpoint());
                scheduler.run();
                assertTrue(nextStepRan[0]);
                scheduler.cancel(group);
                scheduler.unregisterSubsystem(mechanism);
                continue;
            }
            runLoops(arrival - 1);
            assertFalse(mechanism.atSetpoint(), "one loop to go");
            io.rebootNow = true;
            scheduler.run();
            assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE, "the reading is at the goal");
            assertFalse(scheduler.isScheduled(group));
            assertFalse(nextStepRan[0]);
            runLoops(10);
            assertFalse(nextStepRan[0]);
        }
    }

    /** Everything else says yes: only no position has come since the goal, or just one. */
    @Test
    void aGoalIsReachedOnlyOnTwoPositionsSentAfterIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        for (int again = 0; again < 2; again++) { // the goal still held from last time counts anew
            Command goTo = mechanism.goToCommand(0.0);
            io.fresh = true;
            for (int i = 0; i < 5; i++) {
                mechanism.periodic(); // from before the goal
            }
            goTo.initialize();
            goTo.execute();
            assertFalse(goTo.isFinished(), "in the loop of the goal");
            boolean[] fresh = {false, false, true, false, false, true}; // two in a row are not needed
            for (int i = 0; i < fresh.length; i++) {
                io.fresh = fresh[i];
                loop(mechanism, goTo);
                assertEquals(i == 5, goTo.isFinished(), "loop " + i);
                assertEquals(i == 5, mechanism.atSetpoint(), "loop " + i);
            }
            goTo.end(false);
        }
    }

    /** It passes the goal, and right after one position there the motor goes quiet, still "connected". */
    @Test
    void onePositionAtTheGoalAfterOthersAwayFromItDoesNotReachIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Command goTo = mechanism.goToCommand(2.0);
        goTo.initialize();
        goTo.execute();
        for (int i = 0; i < 4; i++) { // away, at it, away, at it: never two in a row
            io.reads = i % 2 == 0 ? 1.0 : 2.0;
            loop(mechanism, goTo);
            assertFalse(goTo.isFinished(), "loop " + i);
        }
        io.fresh = false;
        for (int i = 0; i < 10; i++) {
            loop(mechanism, goTo);
            assertFalse(goTo.isFinished(), "quiet, loop " + i);
        }
        io.fresh = true;
        for (int i = 0; i < 2; i++) {
            loop(mechanism, goTo);
        }
        assertTrue(goTo.isFinished());
    }

    private static final String NO_POSITION =
            "Test/Bench motor answers but its position is not updating."
                    + " No goal counts as reached.";

    /**
     * The position stops arriving while it holds a goal; the motor itself still answers. It no longer
     * counts as there, the crew is told, and the goal stays with the motor.
     */
    @Test
    void aMotorWhosePositionStopsArrivingIsNotAtItsGoalAndSaysSo() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);
        assertTrue(mechanism.atSetpoint());
        int stopsBefore = io.stops;

        io.reads = mechanism.getPositionRotations(); // the last one stays
        io.fresh = false;
        for (int i = 1; i < BenchMechanism.DISCONNECTED_ALERT_LOOPS; i++) {
            mechanism.periodic();
            assertEquals(i < BenchMechanism.GOAL_STALE_LOOPS, mechanism.atSetpoint(), "loop " + i);
            assertFalse(isAlertOn(NO_POSITION), "a short hiccup, loop " + i);
        }
        mechanism.periodic();
        assertTrue(isAlertOn(NO_POSITION));
        assertEquals(2.0, io.lastSetpointRotations, "still held by the motor");
        assertEquals(stopsBefore, io.stops, "and never told to stop");

        io.connected = false;
        mechanism.periodic();
        assertFalse(isAlertOn(NO_POSITION), "a silent motor has its own alert");
        io.connected = true;
        mechanism.periodic();
        assertTrue(isAlertOn(NO_POSITION));
        io.fresh = true;
        mechanism.periodic();
        assertFalse(isAlertOn(NO_POSITION));
    }

    private static final String EXTERNAL_ENCODER =
            "Test/Bench will not home or go to a position. Its encoder is outside the motor,"
                    + " and how fast the motor notices a dead one is not measured yet.";

    /**
     * An encoder outside the motor can repeat an old position, so nothing may move or end on it: not
     * even when every reading looks new and is just where the mechanism should be.
     */
    @Test
    void aMechanismWithAnEncoderOutsideItsMotorRefusesGoalsAndHoming() {
        for (boolean timed : new boolean[] {true, false}) {
            SpyIO io = new SpyIO();
            io.externalEncoder = true;
            io.timed = timed;
            io.reads = 2.0;
            BenchMechanism mechanism = simMechanism(io);
            mechanism.periodic();
            assertTrue(isAlertOn(EXTERNAL_ENCODER), "from the start, before anyone tries");
            assertTrue(mechanism.positionLost());

            Command goTo = mechanism.goToCommand(2.0);
            goTo.initialize();
            for (int i = 0; i < 100; i++) {
                loop(mechanism, goTo);
                assertFalse(goTo.isFinished(), "loop " + i);
                assertFalse(mechanism.atSetpoint());
                assertTrue(Double.isNaN(mechanism.getGoalRotations()));
                assertTrue(Double.isNaN(io.lastSetpointRotations), "the motor is told nothing");
            }
            goTo.end(true);

            mechanism.setHome(2.0);
            assertTrue(Double.isNaN(io.confirmedReset), "nor its position");
            for (int i = 0; i < 100; i++) {
                mechanism.periodic();
                assertTrue(mechanism.positionLost(), "never homed, loop " + i);
            }
            io.fresh = false; // as MechanismIOYams reports it
            for (int i = 0; i < 100; i++) {
                mechanism.periodic();
            }
            assertTrue(isAlertOn(EXTERNAL_ENCODER));
            assertFalse(isAlertOn(NO_POSITION), "one alert is enough");
        }
    }

    /** Before the first loop the mechanism does not know its encoder yet. What it took then, it drops. */
    @Test
    void aGoalOrHomePositionFromBeforeTheFirstLoopIsDropped() {
        SpyIO io = new SpyIO();
        io.externalEncoder = true;
        BenchMechanism mechanism = simMechanism(io);
        Command goTo = mechanism.goToCommand(2.0);
        goTo.initialize();
        goTo.execute();
        mechanism.periodic();
        assertTrue(Double.isNaN(mechanism.getGoalRotations()));
        mechanism.periodic();
        assertTrue(Double.isNaN(io.lastSetpointRotations), "the motor was stopped again");
        assertFalse(goTo.isFinished());

        io = new SpyIO();
        io.externalEncoder = true;
        mechanism = simMechanism(io);
        io.reads = 0.0;
        mechanism.setHome(0.0);
        for (int i = 0; i < 2 * BenchMechanism.HOME_CONFIRM_LOOPS; i++) {
            mechanism.periodic();
            assertTrue(mechanism.positionLost());
            assertFalse(isAlertOn(LOST), "homing again would not help, loop " + i);
        }
    }

    /** After a reboot too: only the alert that names the real reason is on. */
    @Test
    void aRebootWithAnEncoderOutsideTheMotorAsksForNoHoming() {
        SpyIO io = new SpyIO();
        io.externalEncoder = true;
        BenchMechanism mechanism = simMechanism(io);
        mechanism.periodic();
        io.rebootNow = true;
        mechanism.periodic();
        assertFalse(isAlertOn(LOST));
        assertTrue(isAlertOn(EXTERNAL_ENCODER));
    }

    /** It can still be moved by hand, and a motor with its own sensor has no such alert. */
    @Test
    void anEncoderOutsideTheMotorStillAllowsVoltage() {
        SpyIO io = new SpyIO();
        io.externalEncoder = true;
        BenchMechanism mechanism = simMechanism(io);
        mechanism.periodic();
        Command volts = mechanism.runVoltsCommand(3.0);
        volts.initialize();
        volts.execute();
        mechanism.periodic();
        assertEquals(3.0, io.lastAppliedVolts, 1e-9);
        mechanism.setHome(0.0);
        mechanism.periodic();
        assertEquals(0.0, io.lastAppliedVolts, 1e-9, "a refused homing leaves it stopped");

        io.externalEncoder = false;
        mechanism.periodic();
        assertFalse(isAlertOn(EXTERNAL_ENCODER));
        driveToAndFinish(mechanism, 1.0);
    }

    @Test
    void anIoThatCannotTimeItsPositionsRaisesNoPositionAlert() {
        SpyIO io = new SpyIO();
        io.fresh = false;
        io.timed = false;
        BenchMechanism mechanism = simMechanism(io);
        for (int i = 0; i < 2 * BenchMechanism.DISCONNECTED_ALERT_LOOPS; i++) {
            mechanism.periodic();
        }
        assertFalse(isAlertOn(NO_POSITION));
    }

    /** One position at the goal, ten quiet loops, one more: who knows where it was in between. */
    @Test
    void positionsAtTheGoalOnBothSidesOfASilenceAreNotInARow() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Command goTo = mechanism.goToCommand(2.0);
        goTo.initialize();
        goTo.execute();
        io.reads = 2.0;
        for (int time = 0; time < 2; time++) {
            io.fresh = true;
            loop(mechanism, goTo);
            assertFalse(goTo.isFinished(), "one position, time " + time);
            io.fresh = false;
            for (int i = 0; i < 10; i++) {
                loop(mechanism, goTo);
                assertFalse(goTo.isFinished(), "quiet, loop " + i);
            }
        }
        io.fresh = true;
        loop(mechanism, goTo);
        assertFalse(goTo.isFinished());
        loop(mechanism, goTo);
        assertTrue(goTo.isFinished());
    }

    /** The motor goes quiet after it arrived, while it still counts as connected. */
    @Test
    void aReachedGoalStopsCountingAfterThreeLoopsWithoutANewPosition() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);
        for (int time = 0; time < 2; time++) { // one that comes back needs two positions again
            mechanism.periodic();
            assertEquals(time == 0, mechanism.atSetpoint());
            mechanism.periodic();
            assertTrue(mechanism.atSetpoint());
            io.fresh = false;
            for (int i = 1; i <= 10; i++) {
                mechanism.periodic();
                assertEquals(i < 3, mechanism.atSetpoint(), "loop " + i);
                assertEquals(2.0, mechanism.getGoalRotations(), "still held");
            }
            io.fresh = true;
        }
    }

    /** The dropped goal is set again when the motor is back, and needs positions of its own. */
    @Test
    void aGoalSetAgainAfterAnOutageNeedsNewPositionsToo() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Command goTo = mechanism.goToCommand(0.5); // not there yet, so it keeps running
        goTo.initialize();
        goTo.execute();
        loop(mechanism, goTo);
        loop(mechanism, goTo);
        io.connected = false;
        loop(mechanism, goTo);
        io.sim.resetPosition(0.5);
        io.connected = true;
        loop(mechanism, goTo); // sets the goal again
        io.fresh = false;
        for (int i = 0; i < 10; i++) {
            io.sim.resetPosition(0.5);
            loop(mechanism, goTo);
            assertFalse(goTo.isFinished(), "loop " + i);
        }
        io.fresh = true;
        loop(mechanism, goTo);
        loop(mechanism, goTo);
        assertTrue(goTo.isFinished());
    }

    @Test
    void theSimSaysHowNewItsPositionsAre() {
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        newSimIO().updateInputs(inputs);
        assertTrue(inputs.positionTimed);
        assertTrue(inputs.positionFresh);
    }

    @Test
    void aMotorWhosePositionsHaveNoTimeStillArrives() {
        SpyIO io = new SpyIO();
        io.fresh = false;
        io.timed = false;
        driveToAndFinish(simMechanism(io), 2.0);
    }

    @Test
    void aHeldGoalIsDroppedInTheFirstLoopWithoutAnAnswer() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);
        mechanism.periodic();
        assertTrue(mechanism.atSetpoint());
        io.connected = false;
        mechanism.periodic();
        assertFalse(mechanism.atSetpoint());
        assertTrue(Double.isNaN(mechanism.getGoalRotations()));
    }

    @Test
    void aMotorThatStopsAnsweringIsNeverAtTheSetpoint() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runUntil(mechanism::atSetpoint);

        // Its last position is still right at the goal.
        io.connected = false;
        scheduler.schedule(goTo);
        runLoops(10);
        assertFalse(mechanism.atSetpoint());
        assertTrue(scheduler.isScheduled(goTo), "still waiting");
        assertMotorStopped(io, "no goal left for the motor to act on when it returns");

        io.connected = true;
        runUntil(() -> !scheduler.isScheduled(goTo));
        assertTrue(mechanism.atSetpoint(), "back without a reboot: no homing needed");
    }
}
