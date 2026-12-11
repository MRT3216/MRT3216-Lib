// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.EnergyTracker;
import org.wpilib.math.system.DCMotor;

/** Sim fills the drive health inputs, and the energy tracker takes supply current from them. */
class ModuleIOSimHealthTest {
    private static ModuleIOSim sim() {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> c =
                new SwerveModuleConstants<>();
        c.DriveMotorGearRatio = 6.0;
        c.SteerMotorGearRatio = 12.0;
        c.DriveInertia = 0.01;
        c.SteerInertia = 0.004;
        return new ModuleIOSim(c, DCMotor.getKrakenX60Foc(1), DCMotor.getKrakenX60Foc(1));
    }

    @Test
    void healthInputsAreFilledAndConsistent() {
        ModuleIOSim io = sim();
        ModuleIO.ModuleIOInputs in = new ModuleIO.ModuleIOInputs();
        io.setDriveOpenLoop(6.0);
        for (int i = 0; i < 10; i++) {
            io.updateInputs(in);
        }
        assertTrue(in.driveCurrentAmps > 0.0, "sim should draw stator current at 6 V");
        // Supply current is stator current times the duty cycle (6 V of 12 V = 0.5).
        assertEquals(in.driveCurrentAmps * 0.5, in.driveSupplyCurrentAmps, 1e-9);
        assertTrue(in.driveSupplyCurrentAmps < in.driveCurrentAmps);
        assertEquals(25.0, in.driveTemperatureCelsius, 1e-9);
        assertEquals(0, in.driveFaultField);
        assertEquals(0, in.turnFaultField);
    }

    @Test
    void idleMotorReportsNoSupplyCurrent() {
        ModuleIO.ModuleIOInputs in = new ModuleIO.ModuleIOInputs();
        sim().updateInputs(in);
        assertEquals(0.0, in.driveSupplyCurrentAmps, 1e-9);
        assertEquals(0.0, in.turnSupplyCurrentAmps, 1e-9);
    }

    @Test
    void energyTrackerGetsSupplyCurrentNotStatorCurrent() {
        EnergyTracker tracker = new EnergyTracker(0.02);
        tracker.setBatteryVoltage(12.0);
        // 10 A supply on the drive motor and 2 A on the turn motor, 12 V, 20 ms.
        tracker.reportSupplyCurrent("Drive/Module0", 10.0, 2.0);
        assertEquals(12.0 * 12.0 * 0.02, tracker.getJoules("Drive/Module0"), 1e-9);
    }
}
