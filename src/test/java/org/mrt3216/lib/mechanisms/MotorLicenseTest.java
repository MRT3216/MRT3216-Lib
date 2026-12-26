// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import java.lang.reflect.Field;
import java.util.Optional;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.util.Alert;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/** How a missing Phoenix Pro license is read from a TalonFX and which alert it ends up in. */
class MotorLicenseTest {
    private static final CANBus BUS = new CANBus("license-bus");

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

    @BeforeEach
    void startHal() {
        assertTrue(HAL.initialize());
    }

    private static SmartMotorControllerConfig config() {
        return new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0);
    }

    /** The motor answers some time after start-up, so asking it only once would never tell. */
    @Test
    void theMotorIsAskedAgainEveryTime() throws InterruptedException {
        ProLicense license = new ProLicense(new TalonFX(40, BUS));
        BaseStatusSignal signal = license.signal();
        long end = System.nanoTime() + 10_000_000_000L;
        do {
            assertFalse(license.isMissing(), "simulated: licensed, or no answer yet");
            Thread.sleep(5);
        } while (!signal.getStatus().isOK() && System.nanoTime() < end);
        assertTrue(signal.getStatus().isOK(), "the answer was never read");
    }

    /** A simulated motor always has a license, so this looks at which signal is read. */
    @Test
    void theIoAsksTheMotorItControls() throws Exception {
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(41, BUS));
        var io =
                new MechanismIOYams(
                        new BareMechanism(new TalonFXWrapper(motor, DCMotor.getKrakenX60Foc(1), config())));
        Field field = MechanismIOYams.class.getDeclaredField("license");
        field.setAccessible(true);
        Optional<?> license = (Optional<?>) field.get(io);
        assertSame(
                motor.getIsProLicensed(false), ((ProLicense) license.orElseThrow()).signal(), "the motor's own");
    }

    /** CAN IDs start over on every bus, so the alert has to say which of the two motors it is. */
    @Test
    void motorsWithTheSameIdOnTwoBusesHaveTheirOwnAlerts() {
        Alert here = MechanismIOYams.licenseAlert(new TalonFX(42, BUS));
        Alert there = MechanismIOYams.licenseAlert(new TalonFX(42, new CANBus("other-bus")));
        assertNotSame(here, there);
        assertTrue(here.getText().contains("CAN 42 on license-bus"), here.getText());
        assertTrue(there.getText().contains("CAN 42 on other-bus"), there.getText());
        assertSame(here, MechanismIOYams.licenseAlert(new TalonFX(42, BUS)), "one alert for one motor");
        assertEquals(Alert.Level.MEDIUM, here.getLevel(), "weaker, but it still drives");
    }

    /** A CANdi, like a CANcoder, is always fused by YAMS, and fusing needs the license. */
    @Test
    void aCandiAsTheMotorsEncoderNeedsPro() {
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(43, BUS));
        var plain = new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config());
        assertFalse(MechanismIOYams.usesPro(plain));
        var pwm1 = new TalonFXConfiguration();
        pwm1.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANdiPWM1;
        var fused =
                new TalonFXWrapper(
                        motor,
                        DCMotor.getKrakenX60(1),
                        config()
                                .withVendorConfig(pwm1)
                                .withExternalEncoder(new CANdi(43, BUS))
                                .withUseExternalFeedbackEncoder(true)
                                .withExternalEncoderGearing(2.0));
        assertTrue(MechanismIOYams.usesPro(fused));
    }
}
