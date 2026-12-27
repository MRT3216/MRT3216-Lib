// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.system.DCMotor;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/** A mechanism's motor that has no Phoenix Pro license raises an alert. */
class ProLicenseTest {
    private static final CANBus BUS = new CANBus("");

    private static final class BareMechanism extends SmartMechanism {
        BareMechanism(TalonFXWrapper motor) {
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

    private static TalonFX talon(int canId) {
        assertTrue(HAL.initialize());
        return SimulatedMotors.awaitAnswer(new TalonFX(canId, BUS));
    }

    private static SmartMotorControllerConfig config() {
        return new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0);
    }

    @Test
    void theLastAnswerCountsAndSilenceIsNotAMissingLicense() {
        FakeAnswer motor = new FakeAnswer();
        assertFalse(motor.license.isMissing(), "never answered");
        motor.says = Optional.of(false);
        assertTrue(motor.license.isMissing());
        motor.says = Optional.empty();
        assertTrue(motor.license.isMissing(), "silent: still the unlicensed one");
        motor.says = Optional.of(true);
        assertFalse(motor.license.isMissing(), "licensed since");
        motor.says = Optional.empty();
        assertFalse(motor.license.isMissing());
    }

    private static final class FakeAnswer {
        Optional<Boolean> says = Optional.empty();
        final ProLicense license = new ProLicense(null, () -> says);
    }

    /** A signal that never arrived reads false, which must not pass for "no license". */
    @Test
    void aRealMotorIsAskedAndASignalThatNeverCameIsNoAnswer() {
        TalonFX motor = talon(10);
        assertTrue(motor.getIsProLicensed(false).waitForUpdate(5.0, false).getValue(), "simulated: licensed");
        assertFalse(new ProLicense(motor).isMissing());

        TalonFX absent = new TalonFX(11, new CANBus("no-such-bus"));
        assertFalse(absent.getIsProLicensed(false).getValue(), "else this test proves nothing");
        assertFalse(new ProLicense(absent).isMissing());
    }

    @Test
    void theAlertIsOnForAnyUnlicensedMotor() throws Exception {
        TalonFX withFoc = talon(15);
        TalonFX plain = talon(16);
        MechanismIOYams focIo = io(withFoc, DCMotor.getKrakenX60Foc(1));
        MechanismIOYams plainIo = io(plain, DCMotor.getKrakenX60(1));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

        focIo.updateInputs(inputs);
        assertFalse(inputs.proLicenseMissing, "the simulated motor has a license");

        FakeLicense license = new FakeLicense(withFoc);
        license.replace(focIo, MechanismIOYams.class, "license");
        license.replace(plainIo, MechanismIOYams.class, "license");
        license.licensed = Optional.of(false);
        focIo.updateInputs(inputs);
        assertTrue(inputs.proLicenseMissing);
        assertTrue(MechanismIOYams.licenseAlert(withFoc).get());
        assertTrue(MechanismIOYams.licenseAlert(withFoc).getText().contains("CAN 15"));
        assertFalse(MechanismIOYams.licenseAlert(plain).get(), "each motor has its own alert");
        plainIo.updateInputs(inputs);
        assertTrue(inputs.proLicenseMissing, "also when nothing it does needs Pro");
        assertTrue(MechanismIOYams.licenseAlert(plain).get());

        license.licensed = Optional.of(true);
        focIo.updateInputs(inputs);
        assertFalse(inputs.proLicenseMissing);
        assertFalse(MechanismIOYams.licenseAlert(withFoc).get());
    }

    private static MechanismIOYams io(TalonFX motor, DCMotor model) {
        return new MechanismIOYams(new BareMechanism(new TalonFXWrapper(motor, model, config())));
    }
}
