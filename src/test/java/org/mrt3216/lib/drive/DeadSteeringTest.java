// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** A module whose turn motor stops answering must not drive its wheel; it rolls freely. */
class DeadSteeringTest {
    private static final double WHEEL_RADIUS = 0.05;

    private static final class FakeModuleIO implements ModuleIO {
        boolean turnConnected = true;
        String drive = "";
        double driveOutput = Double.NaN;
        double turnRotations = Double.NaN;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = turnConnected;
            inputs.turnEncoderConnected = true;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            drive = "open loop";
            driveOutput = output;
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            drive = "velocity";
            driveOutput = velocityRadPerSec;
        }

        @Override
        public void coastDrive() {
            drive = "coast";
            driveOutput = Double.NaN;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            turnRotations = rotation.getRotations();
        }
    }

    private final FakeModuleIO io = new FakeModuleIO();
    private final Module module = new Module(io, 0, constants());

    private SwerveModuleVelocity run() {
        module.periodic();
        return module.runSetpoint(new SwerveModuleVelocity(2.0, Rotation2d.ZERO));
    }

    @Test
    void theWheelCoastsWhileSteeringIsLostAndDrivesOnceItIsBack() {
        assertEquals(2.0, run().velocity, 1e-9);
        assertEquals("velocity", io.drive);
        assertEquals(2.0 / WHEEL_RADIUS, io.driveOutput, 1e-9);

        io.turnConnected = false;
        io.turnRotations = Double.NaN;
        assertEquals(0.0, run().velocity, "the logged setpoint must say the wheel is not driven");
        assertEquals("coast", io.drive);
        assertEquals(0.0, io.turnRotations, 1e-9, "keep asking, so it steers as soon as it is back");

        io.turnConnected = true;
        run();
        assertEquals("velocity", io.drive);
    }

    @Test
    void characterizationDoesNotDriveItEither() {
        io.turnConnected = false;
        module.periodic();
        module.runCharacterization(6.0);
        assertEquals("coast", io.drive);
    }

    @Test
    void anIoWithoutCoastGetsZeroOutput() {
        double[] output = {Double.NaN};
        ModuleIO old =
                new ModuleIO() {
                    @Override
                    public void setDriveOpenLoop(double value) {
                        output[0] = value;
                    }
                };
        old.coastDrive();
        assertTrue(output[0] == 0.0);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            constants() {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }
}
