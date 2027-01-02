// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.lang.reflect.Field;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.hardware.hal.HAL;

/** One stop command, sent while the module steers, must not leave the wheel turning afterwards. */
class StopWhileSteeringTest {
    @Test
    void oneStopCommandDoesNotLeaveTheWheelTurningOnceSteeringEnds()
            throws ReflectiveOperationException {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.DriveMotorId = 21; // ids no other test uses
        m.SteerMotorId = 22;
        m.EncoderId = 23;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 20.0;
        m.CouplingGearRatio = 3.0; // 0.5 wheel rotations for each turn of the module
        m.SlipCurrent = 60.0;
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        ModuleIOTalonFX io =
                new ModuleIOTalonFX(
                        new SwerveConfig(
                                bus, 0, null, m, m, m, m, 4.0, 100.0, false, 50.0, 5.0, 1.5, null, null, null),
                        m);
        // The module's own devices: the ones to simulate, to read and to close
        TalonFX drive = part(io, "driveTalon");
        TalonFX turn = part(io, "turnTalon");
        CANcoder encoder = part(io, "cancoder");
        try {
            SimulatedMotors.awaitAnswer(drive);
            SimulatedMotors.awaitAnswer(turn);
            ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
            Runnable steering =
                    () -> {
                        turn.getSimState().setRotorVelocity(20.0); // the module at 1 rotation/s
                        encoder.getSimState().setVelocity(1.0);
                    };
            Runnable still =
                    () -> {
                        turn.getSimState().setRotorVelocity(0.0);
                        encoder.getSimState().setVelocity(0.0);
                    };

            assertTrue(
                    loopsUntil(
                            io,
                            inputs,
                            steering,
                            () -> Math.abs(inputs.turnVelocityRadPerSec) > 6.0),
                    "the module is steering");
            io.setDriveVelocity(0.0); // one stop command, then nothing
            assertTrue(
                    loopsUntil(io, inputs, steering, () -> Math.abs(reference(drive) - 0.5) < 0.05),
                    "the steering is made up for, told " + reference(drive) + " rotations/s");

            assertTrue(
                    loopsUntil(io, inputs, still, () -> Math.abs(reference(drive)) < 0.01),
                    "still told to turn at " + reference(drive) + " rotations/s");

            // A later speed is not overwritten by the repeated stop
            io.setDriveVelocity(4.0 * Math.PI); // 2 rotations/s
            assertTrue(
                    loopsUntil(io, inputs, still, () -> Math.abs(reference(drive) - 2.0) < 0.01),
                    "told " + reference(drive) + " rotations/s");
            for (int i = 0; i < 5; i++) {
                io.updateInputs(inputs);
            }
            assertEquals(2.0, reference(drive), 0.01);

            // An open loop command or a coast after a stop is not overwritten by it either
            io.setDriveVelocity(0.0);
            io.setDriveOpenLoop(2.0);
            io.updateInputs(inputs);
            assertInstanceOf(VoltageOut.class, drive.getAppliedControl());
            io.setDriveVelocity(0.0);
            io.coastDrive();
            io.updateInputs(inputs);
            assertInstanceOf(CoastOut.class, drive.getAppliedControl());
        } finally {
            // Phoenix keeps sending the last command of a motor left open
            drive.setControl(new NeutralOut().withUpdateFreqHz(0));
            turn.setControl(new NeutralOut().withUpdateFreqHz(0));
            drive.close();
            turn.close();
            encoder.close();
        }
    }

    @SuppressWarnings("unchecked")
    private static <T> T part(ModuleIOTalonFX io, String name) throws ReflectiveOperationException {
        Field field = ModuleIOTalonFX.class.getDeclaredField(name);
        field.setAccessible(true);
        return (T) field.get(io);
    }

    private static double reference(TalonFX motor) {
        return motor.getClosedLoopReference().waitForUpdate(0.1, false).getValueAsDouble();
    }

    /** Robot loops on an enabled robot until the condition holds, for up to five seconds. */
    private static boolean loopsUntil(
            ModuleIO io, ModuleIOInputsAutoLogged inputs, Runnable physics, BooleanSupplier done) {
        long end = System.nanoTime() + 5_000_000_000L;
        while (System.nanoTime() < end) {
            Unmanaged.feedEnable(1000);
            physics.run();
            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                return false;
            }
            io.updateInputs(inputs);
            if (done.getAsBoolean()) {
                return true;
            }
        }
        return false;
    }
}
