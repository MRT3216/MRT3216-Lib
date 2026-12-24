// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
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

    @AfterEach
    void disable() {
        Scheduler.getDefault().cancelAll();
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
        return new BenchMechanism("Test/Bench", owner -> newSimIO(), TOLERANCE);
    }

    private static BenchMechanism simMechanism(SpyIO io) {
        return new BenchMechanism("Test/Bench", owner -> io, TOLERANCE);
    }

    /**
     * The sim IO with a window on what reached the motor: the applied volts and position setpoint of
     * the last update, so a test can check the output itself and not only the mechanism's state.
     */
    private static final class SpyIO implements MechanismIO {
        final MechanismIOSim sim = newSimIO();
        double lastAppliedVolts = Double.NaN;
        double lastSetpointRotations = Double.NaN;

        @Override
        public void updateInputs(MotorInputs inputs) {
            sim.updateInputs(inputs);
            lastAppliedVolts = inputs.appliedVolts;
            lastSetpointRotations = inputs.setpointRotations;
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
            sim.stop();
        }

        @Override
        public void setPid(double kP, double kI, double kD) {
            sim.setPid(kP, kI, kD);
        }

        @Override
        public void resetPosition(double rotations) {
            sim.resetPosition(rotations);
        }

        @Override
        public void periodic() {
            sim.periodic();
        }
    }

    /** Schedules a go-to command and runs the loop until it ends by itself at its goal. */
    private static void driveToAndFinish(BenchMechanism mechanism, double rotations) {
        Command command = mechanism.goToCommand(rotations);
        Scheduler.getDefault().schedule(command);
        runUntil(() -> !isRunning(command));
    }

    /**
     * Runs robot loops: every mechanism's periodic first, then the commands. Commands v3 cannot
     * unregister a mechanism, so the ones earlier tests made still run here too, without commands.
     */
    private static void runLoops(int loops) {
        for (int i = 0; i < loops; i++) {
            Scheduler.getDefault().run();
        }
    }

    /** Runs robot loops until {@code done}, at most LOOPS. */
    private static void runUntil(BooleanSupplier done) {
        for (int loops = 0; loops < LOOPS && !done.getAsBoolean(); loops++) {
            runLoops(1);
        }
        assertTrue(done.getAsBoolean(), "did not happen in " + LOOPS + " loops");
    }

    /** Running, or waiting for the next loop to start. */
    private static boolean isRunning(Command command) {
        return Scheduler.getDefault().isScheduledOrRunning(command);
    }

    /** Asserts the motor got no output on the last update: no position setpoint and zero volts. */
    private static void assertMotorStopped(SpyIO io, String when) {
        assertTrue(Double.isNaN(io.lastSetpointRotations), when + ": no position setpoint");
        assertEquals(0.0, io.lastAppliedVolts, when + ": zero applied volts");
    }

    @Test
    void startsWithNoGoalAndNotAtSetpoint() {
        BenchMechanism mechanism = simMechanism();
        runLoops(1);
        assertFalse(mechanism.atSetpoint());
        assertTrue(Double.isNaN(mechanism.getGoalRotations()));
    }

    @Test
    void goToCommandDrivesToTheSetpointAndFinishes() {
        BenchMechanism mechanism = simMechanism();
        Command command = mechanism.goToCommand(2.0);
        Scheduler.getDefault().schedule(command);
        runUntil(() -> !isRunning(command));

        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
        assertTrue(mechanism.atSetpoint());

        // A normal finish keeps the goal (issue #124).
        assertEquals(2.0, mechanism.getGoalRotations());
    }

    @Test
    void finishedGoToCommandHoldsAgainstADisplacement() {
        // An unloaded sim would sit at 2.0 even with the motor stopped, so push it off the goal
        // and check that periodic alone (no command) drives it back: only a held goal does that.
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);

        io.resetPosition(1.8);
        runLoops(1);
        assertFalse(mechanism.atSetpoint(), "displaced off the goal");
        assertEquals(2.0, io.lastSetpointRotations, "the position setpoint is still 2.0");
        assertTrue(io.lastAppliedVolts > 0.0, "driving back toward the goal");
        runLoops(LOOPS);
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
        assertTrue(mechanism.atSetpoint(), "back at the held goal with no command running");
    }

    @Test
    void interruptedGoToCommandStopsTheMotor() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Command command = mechanism.goToCommand(2.0);
        Scheduler.getDefault().schedule(command);
        runLoops(5);
        assertTrue(isRunning(command), "still on the way to the goal");
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal before the interrupt");

        Scheduler.getDefault().cancel(command);
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "interrupted: no goal");
        assertFalse(mechanism.atSetpoint());
        // Through the IO: the controller lost its setpoint and the motor gets zero volts.
        runLoops(1);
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
        runLoops(1);
        assertMotorStopped(io, "after stop()");

        // Released: a displacement stays put instead of being driven back to 2.0.
        io.resetPosition(1.8);
        runLoops(50);
        assertEquals(1.8, mechanism.getPositionRotations(), 0.05);
        assertMotorStopped(io, "still released");
    }

    @Test
    void stopCommandRequiresTheMechanismAndReleasesTheHold() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);

        Command stop = mechanism.stopCommand();
        // Requiring the mechanism is what lets it interrupt a goToCommand that is still running.
        assertTrue(stop.requires(mechanism), "stopCommand takes the mechanism");
        Scheduler.getDefault().schedule(stop);
        runLoops(1);
        assertFalse(isRunning(stop), "a one-shot command");

        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "stopCommand clears the goal");
        assertFalse(mechanism.atSetpoint());
        runLoops(1);
        assertMotorStopped(io, "after stopCommand");
    }

    @Test
    void disableDropsTheHoldAndReEnableDoesNotResumeIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        driveToAndFinish(mechanism, 2.0);
        assertTrue(mechanism.atSetpoint(), "holding before the disable");

        setEnabled(false);
        runLoops(1);
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "disable clears the goal");
        assertFalse(mechanism.atSetpoint(), "no setpoint while disabled");
        runLoops(1);
        assertMotorStopped(io, "while disabled");

        // Re-enabled with the mechanism moved off the old goal: it must not jump back to 2.0.
        setEnabled(true);
        io.resetPosition(1.8);
        runLoops(50);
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
        Scheduler.getDefault().schedule(command);
        runLoops(10);
        double spinning = mechanism.getPositionRotations();
        assertTrue(spinning > 0.0);

        Scheduler.getDefault().cancel(command);
        // Coasting stops at 0 V; after a few loops the position barely changes.
        runLoops(100);
        double settled = mechanism.getPositionRotations();
        runLoops(10);
        assertEquals(settled, mechanism.getPositionRotations(), 1e-3);
    }

    @Test
    void goToCommandRejectsNaN() {
        assertThrows(
                IllegalArgumentException.class, () -> simMechanism().goToCommand(Double.NaN));
    }

    @Test
    void stoppingClearsAtSetpointImmediately() {
        BenchMechanism mechanism = simMechanism();
        Command command = mechanism.goToCommand(0.0);
        Scheduler.getDefault().schedule(command);
        runLoops(5);
        assertTrue(mechanism.atSetpoint(), "already at zero");
        mechanism.stop();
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

    /**
     * Replays a list of recorded inputs, ignoring every command, as the empty IO does in replay. It
     * stays on the last one afterwards, because later tests keep running its mechanism.
     */
    private static final class ReplayIO implements MechanismIO {
        private final List<MotorInputsAutoLogged> recorded;
        private int index = 0;

        ReplayIO(List<MotorInputsAutoLogged> recorded) {
            this.recorded = recorded;
        }

        @Override
        public void updateInputs(MotorInputs inputs) {
            MotorInputsAutoLogged source = recorded.get(Math.min(index++, recorded.size() - 1));
            inputs.positionRotations = source.positionRotations;
            inputs.velocityRotationsPerSec = source.velocityRotationsPerSec;
            inputs.setpointRotations = source.setpointRotations;
            inputs.appliedVolts = source.appliedVolts;
            inputs.statorCurrentAmps = source.statorCurrentAmps;
            inputs.supplyCurrentAmps = source.supplyCurrentAmps;
            inputs.temperatureCelsius = source.temperatureCelsius;
        }
    }

    @Test
    void recordedInputsReplayToTheSameDecisions() {
        // Record: a sim run to a setpoint. Capture each loop's inputs and decisions.
        BenchMechanism live = simMechanism();
        Command command = live.goToCommand(2.0);
        Scheduler.getDefault().schedule(command);
        List<MotorInputsAutoLogged> recordedInputs = new ArrayList<>();
        List<Boolean> recordedAtSetpoint = new ArrayList<>();
        List<Double> recordedGoal = new ArrayList<>();
        for (int i = 0; i < 100; i++) {
            runLoops(1);
            // BenchMechanism keeps its inputs private; the sim position is its public view of them.
            MotorInputsAutoLogged snapshot = new MotorInputsAutoLogged();
            snapshot.positionRotations = live.getPositionRotations();
            recordedInputs.add(snapshot);
            recordedAtSetpoint.add(live.atSetpoint());
            recordedGoal.add(live.getGoalRotations());
        }
        assertTrue(recordedAtSetpoint.contains(true), "the recording should reach the setpoint");

        // Replay: a mechanism with no hardware, the same commands, only the recorded inputs.
        BenchMechanism replayed =
                new BenchMechanism("Test/BenchReplay", owner -> new ReplayIO(recordedInputs), TOLERANCE);
        Command replayCommand = replayed.goToCommand(2.0);
        Scheduler.getDefault().schedule(replayCommand);
        for (int i = 0; i < 100; i++) {
            runLoops(1);
            assertEquals(recordedAtSetpoint.get(i), replayed.atSetpoint(), "atSetpoint, loop " + i);
            assertEquals(recordedGoal.get(i), replayed.getGoalRotations(), "goal, loop " + i);
            assertEquals(
                    recordedInputs.get(i).positionRotations,
                    replayed.getPositionRotations(),
                    "position, loop " + i);
        }
    }

    @Test
    void anotherCommandTakingTheMechanismEndsTheHoldEvenWithoutOutput() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runUntil(() -> !isRunning(goTo));
        assertEquals(2.0, mechanism.getGoalRotations(), "holding after a normal finish");

        // Requires the mechanism, never sets an output (like an empty default command).
        Command quiet = mechanism.run(Coroutine::park).named("Quiet");
        scheduler.schedule(quiet);
        runLoops(2); // v3 starts it after this loop's periodic, so the hold ends in the next one
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "the new owner ended the hold");
        assertFalse(mechanism.atSetpoint());
        runLoops(1);
        assertMotorStopped(io, "while the other command owns the mechanism");
    }

    @Test
    void theHoldStaysWhileTheGroupThatSetItStillRuns() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        // The group owns the mechanism the whole time, so the hold is its own after the go-to ends.
        Command group = 
                Command.sequence(
                                mechanism.goToCommand(2.0),
                                Command.noRequirements(Coroutine::park).named("Wait"))
                        .named("Group");
        scheduler.schedule(group);
        runUntil(mechanism::atSetpoint);
        runLoops(10);
        assertTrue(isRunning(group));
        assertEquals(2.0, mechanism.getGoalRotations(), "still holding inside the group");
        io.resetPosition(1.8);
        runLoops(LOOPS);
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
    }

    @Test
    void scheduledStopCommandInterruptsARunningGoToAndItsGoalNeverComesBack() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runLoops(5);
        assertTrue(isRunning(goTo), "still on the way");
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal");

        scheduler.schedule(mechanism.stopCommand());
        runLoops(1);
        assertFalse(isRunning(goTo), "stopCommand interrupted the go-to command");
        for (int i = 0; i < 50; i++) {
            runLoops(1);
            assertTrue(Double.isNaN(mechanism.getGoalRotations()), "goal reasserted at loop " + i);
        }
        assertMotorStopped(io, "after the scheduled stop");
    }

    @Test
    void disablingDuringARunningGoToStopsItAndReEnableDoesNotResumeIt() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runLoops(5);
        assertTrue(isRunning(goTo));

        setEnabled(false);
        runLoops(1);
        assertFalse(isRunning(goTo), "the scheduler cancels it when disabled");
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "disable cleared the goal");
        runLoops(1);
        assertMotorStopped(io, "while disabled");

        setEnabled(true);
        for (int i = 0; i < 50; i++) {
            runLoops(1);
            assertTrue(Double.isNaN(mechanism.getGoalRotations()), "resumed a goal at loop " + i);
        }
        assertMotorStopped(io, "after re-enable, with no new command");
    }

    /** The goal is gone, stays gone for 50 loops, and the motor gets nothing. */
    private static void assertStaysStopped(BenchMechanism mechanism, SpyIO io, String when) {
        for (int i = 0; i < 50; i++) {
            runLoops(1);
            assertTrue(Double.isNaN(mechanism.getGoalRotations()), when + ": goal back at loop " + i);
            assertFalse(mechanism.atSetpoint(), when + ": atSetpoint at loop " + i);
            assertMotorStopped(io, when + ", loop " + i);
        }
    }

    @Test
    void stopDuringARunningGoToEndsTheCommandAndTheMotorStaysStopped() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        Command goTo = mechanism.goToCommand(2.0);
        scheduler.schedule(goTo);
        runLoops(5);
        assertTrue(isRunning(goTo), "still on the way");
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal");

        mechanism.stop();
        assertFalse(isRunning(goTo), "stop() ended the command");
        assertStaysStopped(mechanism, io, "after stop()");

        // Nothing is left behind: the same command works again.
        scheduler.schedule(goTo);
        runUntil(() -> !isRunning(goTo));
        assertEquals(2.0, mechanism.getGoalRotations(), "a new go-to reaches and holds its goal");
        assertTrue(mechanism.atSetpoint());
    }

    @Test
    void stopFromInsideTheSchedulerLoopEndsARunningGoTo() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        boolean[] stopNow = {false};
        // A command of something else, one before and one after the go-to in the loop, calls stop().
        for (boolean stopperFirst : new boolean[] {true, false}) {
            stopNow[0] = false;
            Command stopper =
                    Command.noRequirements(
                                    co -> {
                                        while (true) {
                                            if (stopNow[0]) {
                                                mechanism.stop();
                                            }
                                            co.yield();
                                        }
                                    })
                            .named("Stopper");
            Command goTo = mechanism.goToCommand(mechanism.getPositionRotations() + 2.0);
            scheduler.schedule(stopperFirst ? stopper : goTo);
            scheduler.schedule(stopperFirst ? goTo : stopper);
            runLoops(5);
            assertTrue(isRunning(goTo), "still on the way");

            stopNow[0] = true;
            runLoops(1);
            assertFalse(isRunning(goTo), "stop() ended the command");
            stopNow[0] = false; // one call has to be enough
            assertStaysStopped(mechanism, io, "stopperFirst=" + stopperFirst);
            scheduler.cancel(stopper);
        }
    }

    @Test
    void stopDuringAGroupEndsTheWholeGroup() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        Command group = 
                Command.sequence(mechanism.goToCommand(2.0), mechanism.goToCommand(3.0))
                        .named("Group");
        scheduler.schedule(group);
        runLoops(5);

        mechanism.stop();
        assertFalse(isRunning(group), "stop() ended the group");
        assertStaysStopped(mechanism, io, "the group's next step never runs");
    }

    @Test
    void stopDuringRunVoltsEndsTheCommand() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        Command volts = mechanism.runVoltsCommand(6.0);
        scheduler.schedule(volts);
        runLoops(5);
        assertEquals(6.0, io.lastAppliedVolts, "running open loop");

        mechanism.stop();
        assertFalse(isRunning(volts), "stop() ended the command");
        assertStaysStopped(mechanism, io, "after stop()");
    }

    @Test
    void stopDuringAnAutoThatOnlyAwaitsTheGoToEndsTheWholeAuto() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        // In v3 a command can run steps on a mechanism without requiring it itself.
        Command auto =
                Command.noRequirements(
                                co -> {
                                    co.await(mechanism.goToCommand(2.0));
                                    co.await(mechanism.goToCommand(3.0));
                                })
                        .named("Auto");
        Scheduler.getDefault().schedule(auto);
        runLoops(5);
        assertTrue(io.lastAppliedVolts > 0.0, "driving toward the goal");

        mechanism.stop();
        assertFalse(isRunning(auto), "stop() ended the auto");
        assertStaysStopped(mechanism, io, "the auto's next step never runs");
    }

    @Test
    void stopAlsoDropsACommandThatHasNotStartedYet() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Command goTo = mechanism.goToCommand(2.0);
        Scheduler.getDefault().schedule(goTo); // v3 starts it in the next loop

        mechanism.stop();
        assertFalse(isRunning(goTo));
        assertStaysStopped(mechanism, io, "after stop()");
    }

    @Test
    void aGoToScheduledWhileDisabledIsRefusedAndDoesNotStartOnEnable() {
        // Commands v2 could run a go-to while disabled (ignoringDisable). In v3 the mechanism
        // decides that, and this one does not allow it.
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Command goTo = mechanism.goToCommand(2.0);
        setEnabled(false);
        Scheduler.getDefault().schedule(goTo);
        assertFalse(isRunning(goTo), "refused while disabled");
        runLoops(5);

        setEnabled(true);
        assertStaysStopped(mechanism, io, "after enabling");
        driveToAndFinish(mechanism, 2.0);
        assertTrue(mechanism.atSetpoint(), "a go-to scheduled while enabled works");
    }

    @Test
    void aNewGoToReplacesAHeldGoalInItsFirstLoop() {
        BenchMechanism mechanism = simMechanism();
        Scheduler scheduler = Scheduler.getDefault();
        Command first = mechanism.goToCommand(2.0);
        scheduler.schedule(first);
        runUntil(() -> !isRunning(first));
        assertTrue(mechanism.atSetpoint(), "holding the first goal");

        scheduler.schedule(mechanism.goToCommand(1.0));
        runLoops(1);
        assertEquals(1.0, mechanism.getGoalRotations(), "the new goal, with no loop in between");
        assertFalse(mechanism.atSetpoint(), "no longer at the old goal");
    }

    @Test
    void aReusedConditionalCommandEndsItsEarlierHold() {
        SpyIO io = new SpyIO();
        BenchMechanism mechanism = simMechanism(io);
        Scheduler scheduler = Scheduler.getDefault();
        boolean[] drive = {true};
        // One command object, as on a button binding: drives on the first press, quiet on the next.
        Command reused =
                mechanism
                        .run(
                                co -> {
                                    if (drive[0]) {
                                        co.await(mechanism.goToCommand(2.0));
                                    } else {
                                        co.park();
                                    }
                                })
                        .named("Reused");
        scheduler.schedule(reused);
        runUntil(() -> !isRunning(reused));
        runLoops(5);
        assertEquals(2.0, mechanism.getGoalRotations(), "still holding with no owner");
        assertTrue(mechanism.atSetpoint());

        drive[0] = false;
        scheduler.schedule(reused);
        runLoops(1);
        assertTrue(isRunning(reused), "the quiet branch owns the mechanism");
        runLoops(2); // the hold ends in the loop after the command starts, the output one later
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
        Scheduler.getDefault().schedule(command);
        for (int i = 0; i < LOOPS && isRunning(command); i++) {
            runLoops(1);
            afterLoop.accept(phase);
        }
        assertFalse(isRunning(command), phase + " did not finish");
    }

    private static void idlePhase(
            BenchMechanism mechanism, Phase phase, Consumer<Phase> afterLoop) {
        for (int i = 0; i < 10; i++) {
            runLoops(1);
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
                new BenchMechanism("Test/BenchReplay", owner -> new ReplayIO(recordedInputs), TOLERANCE);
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
}
