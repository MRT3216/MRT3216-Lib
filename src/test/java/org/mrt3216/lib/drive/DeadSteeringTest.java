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
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import java.lang.reflect.Field;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.util.Alert;

/** A module whose turn motor stops answering must not drive its wheel; it rolls freely. */
class DeadSteeringTest {
    private static final double WHEEL_RADIUS = 0.05;

    private static final class FakeModuleIO implements ModuleIO {
        boolean turnConnected = true;
        boolean steeringLost = false;
        double turnOutput = Double.NaN;
        String drive = "";
        double driveOutput = Double.NaN;
        double turnRotations = Double.NaN;
        Rotation2d turnPosition = Rotation2d.ZERO;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = turnConnected;
            inputs.turnEncoderConnected = true;
            inputs.turnSteeringLost = steeringLost;
            inputs.turnPosition = turnPosition;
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

        @Override
        public void setTurnOpenLoop(double output) {
            turnOutput = output;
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

    /** The motor may go by a wrong angle then, so it gets no target: it could turn round and round. */
    @Test
    void aWheelWhoseAngleIsNotKnownIsNeitherDrivenNorSteered() throws Exception {
        Field alerts = Module.class.getDeclaredField("alerts");
        alerts.setAccessible(true);
        Alert alert = ((Alert[][]) alerts.get(null))[0][7];
        io.steeringLost = true;
        for (boolean characterizing : new boolean[] {false, true}) {
            io.drive = "";
            io.turnOutput = Double.NaN;
            if (characterizing) {
                module.periodic();
                module.runCharacterization(6.0);
            } else {
                assertEquals(0.0, run().velocity, "the logged setpoint must say the wheel is not driven");
            }
            assertTrue(alert.get());
            assertEquals("coast", io.drive);
            assertEquals(0.0, io.turnOutput);
            assertTrue(Double.isNaN(io.turnRotations));
        }

        io.steeringLost = false;
        assertEquals(2.0, run().velocity, 1e-9);
        assertFalse(alert.get());
        assertEquals("velocity", io.drive);
        assertEquals(0.0, io.turnRotations, 1e-9);
    }

    /**
     * The angle still says where the wheel should point, for the log and for the motor. The wheel
     * stands at 10 degrees; a target more than 90 degrees away is reached backwards.
     */
    @Test
    void aWheelThatLostItsSteeringIsStillToldItsAngle() {
        double[] target = {30.0, -50.0, 170.0, -130.0};
        double[] shortestWay = {30.0, -50.0, -10.0, 50.0};
        double[] direction = {1.0, 1.0, -1.0, -1.0};
        io.turnPosition = Rotation2d.fromDegrees(10.0);
        for (boolean connected : new boolean[] {false, true}) {
            io.turnConnected = connected;
            for (int i = 0; i < target.length; i++) {
                String what = target[i] + " degrees, connected " + connected;
                io.turnRotations = Double.NaN;
                module.periodic();
                SwerveModuleVelocity sent =
                        module.runSetpoint(
                                new SwerveModuleVelocity(2.0, Rotation2d.fromDegrees(target[i])));
                assertEquals(shortestWay[i], sent.angle.getDegrees(), 1e-9, what);
                assertEquals(shortestWay[i] / 360.0, io.turnRotations, 1e-9, what);
                double offBy = Math.toRadians(shortestWay[i] - 10.0);
                double wanted = connected ? 2.0 * direction[i] * Math.cos(offBy) : 0.0;
                assertEquals(wanted, sent.velocity, 1e-9, what);
            }
        }
    }

    @Test
    void characterizationDoesNotDriveItEither() {
        io.turnConnected = false;
        module.periodic();
        module.runCharacterization(6.0);
        assertEquals("coast", io.drive);
        assertEquals(0.0, io.turnRotations, 1e-9, "still told to point straight");
    }

    @Test
    void characterizationDrivesAWheelThatCanSteer() {
        module.periodic();
        module.runCharacterization(6.0);
        assertEquals("open loop", io.drive);
        assertEquals(6.0, io.driveOutput);
    }

    /** On the motors Phoenix simulates: the drive motor itself is told to coast. */
    @Test
    void theRealIoTellsTheDriveMotorToCoast() {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        TalonFX driveMotor = SimulatedMotors.awaitAnswer(new TalonFX(40, bus));
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                constants();
        m.DriveMotorId = 40;
        m.SteerMotorId = 41;
        m.EncoderId = 42;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 20.0;
        m.SlipCurrent = 60.0;
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        ModuleIOTalonFX real = new ModuleIOTalonFX(config(bus, m), m);

        real.setDriveOpenLoop(1.0);
        assertTrue(modeBecomes(driveMotor, ControlModeValue.VoltageFOC), "driving first");
        real.coastDrive();
        assertTrue(modeBecomes(driveMotor, ControlModeValue.CoastOut), "then coasting");
    }

    /** Whether the motor reports this mode within ten seconds, on an enabled robot. */
    private static boolean modeBecomes(TalonFX motor, ControlModeValue wanted) {
        long end = System.nanoTime() + 10_000_000_000L;
        while (System.nanoTime() < end) {
            Unmanaged.feedEnable(1000);
            if (motor.getControlMode().waitForUpdate(0.1, false).getValue() == wanted) {
                return true;
            }
        }
        return false;
    }

    private static SwerveConfig config(
            CANBus bus,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m) {
        return new SwerveConfig(
                bus, 0, null, m, m, m, m, 4.0, 100.0, false, 50.0, 5.0, 1.5, null, null, null);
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
