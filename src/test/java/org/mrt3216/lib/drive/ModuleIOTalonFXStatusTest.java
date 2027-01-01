// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.hardware.hal.HAL;

/**
 * The rows of {@link ModuleIOTalonFX} that say whether the drive motor is there: the
 * drive counts on them for its position and its alerts, and nothing else shows it when they are wrong.
 */
class ModuleIOTalonFXStatusTest {
    // A simulated device keeps its message rates for the next test in the JVM, and this test stops the
    // drive motor's: no other test may use these numbers.
    private static final int DRIVE_ID = 44;
    private static final int STEER_ID = 45;
    private static final int ENCODER_ID = 46;

    @Test
    void aSilentDriveMotorShowsInTheInputs() throws Exception {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        try (TalonFX drive = new TalonFX(DRIVE_ID, bus)) {
            SimulatedMotors.awaitAnswer(drive); // starts the simulated bus
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                    constants();
            ModuleIOTalonFX io =
                    new ModuleIOTalonFX(
                            new SwerveConfig(
                                    bus, 0, null, m, m, m, m, 4.0, 100.0, false, 50.0, 5.0, 1.5, null, null,
                                    null),
                            m);
            ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();

            until(io, inputs, "a motor that answers", () -> inputs.driveConnected && newestIsValid(inputs));

            // All of these come in the motor's status messages: 0 stops them.
            for (BaseStatusSignal signal :
                    new BaseStatusSignal[] {
                        drive.getPosition(false),
                        drive.getVelocity(false),
                        drive.getMotorVoltage(false),
                        drive.getStatorCurrent(false),
                        drive.getSupplyCurrent(false),
                        drive.getDeviceTemp(false),
                        drive.getFaultField(false)
                    }) {
                SimulatedMotors.setRate(signal, 0.0);
            }
            until(io, inputs, "a silent motor to be noticed",
                    () -> !inputs.driveConnected && inputs.odometryValid.length > 0 && !newestIsValid(inputs));
            assertTrue(inputs.turnConnected, "the other motor answers");
        }
    }

    private static boolean newestIsValid(ModuleIO.ModuleIOInputs inputs) {
        return inputs.odometryValid.length > 0 && inputs.odometryValid[inputs.odometryValid.length - 1];
    }

    /** Loops as a robot does, with the odometry thread's sample taken by hand. */
    private static void until(
            ModuleIOTalonFX io, ModuleIO.ModuleIOInputs inputs, String what, BooleanSupplier done)
            throws InterruptedException {
        long end = System.nanoTime() + 10_000_000_000L;
        do {
            assertTrue(System.nanoTime() < end, "waited for " + what);
            PhoenixOdometryThread.getInstance().sampleOnce();
            io.updateInputs(inputs);
            Thread.sleep(20);
        } while (!done.getAsBoolean());
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            constants() {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.WheelRadius = 0.05;
        m.DriveMotorId = DRIVE_ID;
        m.SteerMotorId = STEER_ID;
        m.EncoderId = ENCODER_ID;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 20.0;
        m.SlipCurrent = 60.0;
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        return m;
    }
}
