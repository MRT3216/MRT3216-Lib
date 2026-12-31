// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.Units;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/** A mechanism's motor that needs Phoenix Pro and has no license raises an alert. */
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

    /** Our rule must give what YAMS really asks the motor for, so a YAMS update can't make it wrong. */
    @Test
    void focIsFoundExactlyWhenYamsTurnsItOn() {
        TalonFX motor = talon(12);
        Map<DCMotor, Boolean> expected = new HashMap<>();
        for (int count = 1; count <= 4; count++) {
            expected.put(DCMotor.getKrakenX60(count), false);
            expected.put(DCMotor.getKrakenX44(count), false);
            expected.put(DCMotor.getFalcon500(count), false);
            expected.put(DCMotor.getKrakenX60Foc(count), true);
            expected.put(DCMotor.getKrakenX44Foc(count), true);
            expected.put(DCMotor.getFalcon500Foc(count), true);
        }
        expected.put(DCMotor.getKrakenX60(5), true); // YAMS does not know this one, and uses FOC
        expected.forEach(
                (model, foc) -> {
                    var wrapper = new TalonFXWrapper(motor, model, config());
                    wrapper.setPosition(Units.Rotations.of(1.0));
                    assertEquals(
                            foc.toString(), motor.getAppliedControl().getControlInfo().get("EnableFOC"), "YAMS, " + model.stallTorque);
                    assertEquals(foc, MechanismIOYams.usesPro(wrapper), "ours");
                });

        var switched = new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config());
        assertTrue(MechanismIOYams.usesPro(switched.enableFOC()));
        assertFalse(MechanismIOYams.usesPro(switched.disableFOC()));
    }

    @Test
    void aFusedCancoderNeedsProWithoutFoc() throws InterruptedException {
        TalonFX motor = talon(13);
        CANcoder encoder = new CANcoder(13, BUS);
        for (boolean used : new boolean[] {true, false}) {
            var feedback = new FeedbackConfigs();
            TalonFXWrapper[] wrapper = new TalonFXWrapper[1];
            // YAMS writes the settings as it is built, and a busy machine can lose them: build again.
            SimulatedMotors.await(
                    "YAMS's feedback setting",
                    () -> {
                        var config = config().withExternalEncoder(encoder).withUseExternalFeedbackEncoder(used);
                        if (used) {
                            config.withExternalEncoderGearing(2.0); // YAMS refuses a gearing for an unused encoder
                        }
                        wrapper[0] = new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config);
                        SimulatedMotors.readBack(
                                () ->
                                        motor.getConfigurator()
                                                .refresh(feedback, SimulatedMotors.CALL_TIMEOUT_SECS));
                        return used == (feedback.FeedbackSensorSource == FeedbackSensorSourceValue.FusedCANcoder);
                    });
            assertEquals(
                    used, feedback.FeedbackSensorSource == FeedbackSensorSourceValue.FusedCANcoder, "YAMS");
            assertEquals(used, MechanismIOYams.usesPro(wrapper[0]), "ours");
        }
    }

    @Test
    void aRobotsOwnRequestCanNeedPro() {
        TalonFX motor = talon(14);
        assertTrue(usesPro(motor, new PositionTorqueCurrentFOC(0)));
        assertTrue(usesPro(motor, new PositionVoltage(0).withEnableFOC(true)));
        assertFalse(usesPro(motor, new PositionVoltage(0).withEnableFOC(false)));
    }

    private static boolean usesPro(TalonFX motor, Object request) {
        var config = config();
        config.withVendorControlRequest(request);
        return MechanismIOYams.usesPro(new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config));
    }

    @Test
    void theAlertIsOnOnlyForAnUnlicensedMotorThatNeedsPro() throws Exception {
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
        plainIo.updateInputs(inputs);
        assertFalse(inputs.proLicenseMissing, "nothing it does needs Pro");
        assertFalse(MechanismIOYams.licenseAlert(plain).get());
        focIo.updateInputs(inputs);
        assertTrue(inputs.proLicenseMissing);
        assertTrue(MechanismIOYams.licenseAlert(withFoc).get());
        assertTrue(MechanismIOYams.licenseAlert(withFoc).getText().contains("CAN 15"));
        assertFalse(MechanismIOYams.licenseAlert(plain).get(), "each motor has its own alert");

        license.licensed = Optional.of(true);
        focIo.updateInputs(inputs);
        assertFalse(inputs.proLicenseMissing);
        assertFalse(MechanismIOYams.licenseAlert(withFoc).get());
    }

    private static MechanismIOYams io(TalonFX motor, DCMotor model) {
        return new MechanismIOYams(new BareMechanism(new TalonFXWrapper(motor, model, config())));
    }
}
