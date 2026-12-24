// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.system.DCMotor;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/** {@link MechanismIOYams} passes on whether the motor answers and when it rebooted (issue #120). */
class MechanismIOYamsTest {
    /** The least a YAMS mechanism can be: a motor controller. */
    private static final class BareMechanism extends SmartMechanism {
        BareMechanism(SmartMotorController motor) {
            m_smc = motor;
        }

        @Override
        public void simIterate() {}

        @Override
        public void updateTelemetry() {}

        @Override
        public void visualizationUpdate() {}

        @Override
        public Pose3d getPose3d() {
            return Pose3d.ZERO;
        }

        @Override
        public String getName() {
            return "Bare";
        }
    }

    private static SmartMechanism mechanism(int canId) {
        return mechanism(canId, null);
    }

    /** With {@code vendorMotor}, YAMS says that this is the motor controller, not the TalonFX. */
    private static SmartMechanism mechanism(int canId, Object vendorMotor) {
        assertTrue(HAL.initialize());
        var config = new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0);
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(canId, new CANBus("")));
        return new BareMechanism(
                new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config) {
                    @Override
                    public Object getMotorController() {
                        return vendorMotor != null ? vendorMotor : super.getMotorController();
                    }
                });
    }

    @Test
    void aRebootIsReportedOnceAndTheBootItselfIsNot() {
        boolean[] reset = {true};
        MechanismIOYams io = new MechanismIOYams(mechanism(50), () -> true, () -> reset[0]);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        assertFalse(inputs.resetOccurred, "the first answer is the boot");

        reset[0] = false;
        io.updateInputs(inputs);
        assertFalse(inputs.resetOccurred);
        reset[0] = true;
        io.updateInputs(inputs);
        assertTrue(inputs.resetOccurred);
    }

    @Test
    void aMotorThatStaysSilentIsDisconnectedAndAShortHiccupIsNot() throws InterruptedException {
        boolean[] answers = {true};
        MechanismIOYams io = new MechanismIOYams(mechanism(51), () -> answers[0], () -> false);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        assertTrue(inputs.connected);

        answers[0] = false;
        io.updateInputs(inputs);
        assertTrue(inputs.connected, "one missed loop is not an outage");
        Thread.sleep(600);
        io.updateInputs(inputs);
        assertFalse(inputs.connected);
    }

    /** The whole way to a TalonFX and back: homing is confirmed by what the motor itself reports. */
    @Test
    void homingIsConfirmedByTheTalonFX() throws InterruptedException {
        MechanismIOYams io = new MechanismIOYams(mechanism(54), () -> true, () -> false);
        BenchMechanism mechanism = new BenchMechanism("Test/YamsHoming", owner -> io, 0.02);
        try {
            mechanism.periodic();
            mechanism.setHome(3.0);
            for (int i = 0; i < BenchMechanism.HOME_CONFIRM_LOOPS && mechanism.positionLost(); i++) {
                Thread.sleep(20);
                mechanism.periodic();
            }
            assertFalse(mechanism.positionLost(), "still at " + mechanism.getPositionRotations());
            assertEquals(3.0, mechanism.getPositionRotations(), 0.02);
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(mechanism);
        }
    }

    /** Nothing is known about it, so it must not look unplugged or rebooted, or it could never move. */
    @Test
    void aMotorThatIsNotATalonFXCountsAsConnected() throws InterruptedException {
        MechanismIOYams io = new MechanismIOYams(mechanism(53, new Object()));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (int i = 0; i < 3; i++) {
            io.updateInputs(inputs);
            assertTrue(inputs.connected);
            assertFalse(inputs.resetOccurred);
            Thread.sleep(300); // three loops outlast the half second that hides a hiccup
        }
    }

    /** With no suppliers, the connection comes from the TalonFX inside the YAMS mechanism. */
    @Test
    void aTalonFXIsFoundInsideTheMechanism() throws InterruptedException {
        SmartMechanism mechanism = mechanism(52);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        assertTrue(talon.getVersion().waitForUpdate(1.0).getStatus().isOK());
        MechanismIOYams io = new MechanismIOYams(mechanism);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (int i = 0; i < 5; i++) {
            io.updateInputs(inputs);
            assertTrue(inputs.connected);
            assertFalse(inputs.resetOccurred);
            Thread.sleep(20);
        }
    }
}
