// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.lang.reflect.Field;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.mechanisms.FakeLicense;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.util.Alert;

/** A drive or steer motor without a Phoenix Pro license is named in an alert. */
class ModuleProLicenseTest {
    private static final int DRIVE_ID = 60;
    private static final int TURN_ID = 61;

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            constants() {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.DriveMotorId = DRIVE_ID;
        m.SteerMotorId = TURN_ID;
        m.EncoderId = 60;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 12.0;
        m.SlipCurrent = 80.0;
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        return m;
    }

    @Test
    void theHardwareLayerAsksEachMotorAndKeepsTheAnswerComing() throws Exception {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        TalonFX drive = SimulatedMotors.awaitAnswer(new TalonFX(DRIVE_ID, bus));
        TalonFX turn = SimulatedMotors.awaitAnswer(new TalonFX(TURN_ID, bus));
        var m = constants();
        SwerveConfig config =
                new SwerveConfig(bus, 0, null, m, m, m, m, 4.0, 100.0, false, 50.0, 5.0, 1.5, null, null, null);
        ModuleIOTalonFX io;
        int tries = 0;
        do { // the simulated bus can lose a rate request, as in SimulatedMotors.setRate
            io = new ModuleIOTalonFX(config, m);
        } while (++tries < 3 && !(answersAtTenHertz(drive) && answersAtTenHertz(turn)));

        // The IO turns off every signal it gave no rate, so without one no answer would come any more.
        for (TalonFX motor : new TalonFX[] {drive, turn}) {
            var signal = motor.getIsProLicensed(false);
            assertTrue(answersAtTenHertz(motor), "CAN " + motor.getDeviceID());
            for (int i = 0; i < 3; i++) {
                assertTrue(signal.waitForUpdate(2.0, false).getStatus().isOK(), "CAN " + motor.getDeviceID());
            }
        }
        var inputs = new ModuleIOInputsAutoLogged();
        io.updateInputs(inputs);
        assertFalse(inputs.driveProLicenseMissing, "the simulated motors have a license");
        assertFalse(inputs.turnProLicenseMissing);

        FakeLicense driveLicense = new FakeLicense(drive);
        FakeLicense turnLicense = new FakeLicense(turn);
        driveLicense.replace(io, ModuleIOTalonFX.class, "driveLicense");
        turnLicense.replace(io, ModuleIOTalonFX.class, "turnLicense");
        driveLicense.licensed = Optional.of(false);
        io.updateInputs(inputs);
        assertTrue(inputs.driveProLicenseMissing);
        assertFalse(inputs.turnProLicenseMissing);
        driveLicense.licensed = Optional.of(true);
        turnLicense.licensed = Optional.of(false);
        io.updateInputs(inputs);
        assertFalse(inputs.driveProLicenseMissing);
        assertTrue(inputs.turnProLicenseMissing);
    }

    private static boolean answersAtTenHertz(TalonFX motor) {
        return Math.abs(motor.getIsProLicensed(false).getAppliedUpdateFrequency() - 10.0) < 1.0;
    }

    @Test
    void eachMotorHasItsOwnAlertAndItClears() throws Exception {
        boolean[] missing = {false, false};
        Module module =
                new Module(
                        new ModuleIO() {
                            @Override
                            public void updateInputs(ModuleIOInputs inputs) {
                                inputs.driveProLicenseMissing = missing[0];
                                inputs.turnProLicenseMissing = missing[1];
                            }
                        },
                        2,
                        constants());
        Alert drive = alert(2, 5);
        Alert turn = alert(2, 6);
        assertTrue(drive.getText().startsWith("Drive motor on module 2 has no Phoenix Pro license"));
        assertTrue(turn.getText().startsWith("Turn motor on module 2 has no Phoenix Pro license"));
        for (boolean[] now : new boolean[][] {{true, false}, {false, true}, {true, true}, {false, false}}) {
            missing[0] = now[0];
            missing[1] = now[1];
            module.periodic();
            assertEquals(now[0], drive.get());
            assertEquals(now[1], turn.get());
        }
    }

    private static Alert alert(int module, int which) throws Exception {
        Field field = Module.class.getDeclaredField("alerts");
        field.setAccessible(true);
        return ((Alert[][]) field.get(null))[module][which];
    }
}
