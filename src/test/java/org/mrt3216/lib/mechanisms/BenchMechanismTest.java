// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;

/**
 * The bench mechanism against the plain-WPILib sim IO: it reaches a setpoint, its commands behave,
 * and (the replay check) fed only the recorded inputs it makes the same decisions.
 */
class BenchMechanismTest {
    private static final double TOLERANCE = 0.02;
    private static final int LOOPS = 200; // four seconds

    @BeforeAll
    static void initHal() {
        HAL.initialize();
    }

    private static BenchMechanism simMechanism() {
        return new BenchMechanism(
                "Test/Bench",
                owner -> new MechanismIOSim(DCMotor.getKrakenX60(1), 10.0, 0.05, 5.0),
                TOLERANCE);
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

        // A normal finish keeps the goal, so the mechanism holds there (issue #124).
        command.end(false);
        assertEquals(2.0, mechanism.getGoalRotations());
        for (int i = 0; i < 50; i++) {
            mechanism.periodic();
        }
        assertEquals(2.0, mechanism.getPositionRotations(), TOLERANCE);
        assertTrue(mechanism.atSetpoint(), "still holding the goal after the command ended");
    }

    @Test
    void interruptedGoToCommandStopsTheMotor() {
        BenchMechanism mechanism = simMechanism();
        Command command = mechanism.goToCommand(2.0);
        command.initialize();
        for (int i = 0; i < 5; i++) {
            loop(mechanism, command);
        }
        assertFalse(command.isFinished(), "still on the way to the goal");

        command.end(true);
        assertTrue(Double.isNaN(mechanism.getGoalRotations()), "interrupted: no goal");
        assertFalse(mechanism.atSetpoint());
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
    void goToCommandRejectsNaN() {
        assertThrows(
                IllegalArgumentException.class, () -> simMechanism().goToCommand(Double.NaN));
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
            MotorInputsAutoLogged source = recorded.get(index++);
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
        command.initialize();
        List<MotorInputsAutoLogged> recordedInputs = new ArrayList<>();
        List<Boolean> recordedAtSetpoint = new ArrayList<>();
        List<Double> recordedGoal = new ArrayList<>();
        for (int i = 0; i < 100; i++) {
            loop(live, command);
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
}
