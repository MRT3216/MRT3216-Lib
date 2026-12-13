// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.EnergyTracker;

/** {@link SwerveDrive#reportEnergy} sends each module's supply current, never stator current. */
class SwerveDriveEnergyTest {
    private static final double DRIVE_STATOR_AMPS = 40.0;
    private static final double DRIVE_SUPPLY_AMPS = 10.0;
    private static final double TURN_STATOR_AMPS = 8.0;
    private static final double TURN_SUPPLY_AMPS = 2.0;

    /** Stator and supply currents that differ, so the test sees which one was reported. */
    private static final class FakeModuleIO implements ModuleIO {
        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.driveCurrentAmps = DRIVE_STATOR_AMPS;
            inputs.driveSupplyCurrentAmps = DRIVE_SUPPLY_AMPS;
            inputs.turnCurrentAmps = TURN_STATOR_AMPS;
            inputs.turnSupplyCurrentAmps = TURN_SUPPLY_AMPS;
        }
    }

    @Test
    void reportsSupplyCurrentFromLoggedInputs() {
        SwerveDrive drive =
                new SwerveDrive(
                        config(),
                        new GyroIO() {},
                        new FakeModuleIO(),
                        new FakeModuleIO(),
                        new FakeModuleIO(),
                        new FakeModuleIO());
        drive.periodic();

        EnergyTracker tracker = new EnergyTracker(0.02);
        tracker.setBatteryVoltage(12.0);
        drive.reportEnergy(tracker);

        double perModule = (DRIVE_SUPPLY_AMPS + TURN_SUPPLY_AMPS) * 12.0 * 0.02;
        assertEquals(perModule, tracker.getJoules("Drive/Module0"), 1e-9);
        assertEquals(perModule, tracker.getJoules("Drive/Module3"), 1e-9);
        assertEquals(4 * perModule, tracker.getJoules("Drive"), 1e-9);
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(0.3, 0.3),
                module(0.3, -0.3),
                module(-0.3, 0.3),
                module(-0.3, -0.3),
                4.0,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                null,
                null,
                null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = 0.05;
        return m;
    }
}
