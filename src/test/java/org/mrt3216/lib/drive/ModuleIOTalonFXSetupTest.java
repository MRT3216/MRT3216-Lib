// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.SimulatedMotors.CALL_TIMEOUT_SECS;
import static org.mrt3216.lib.drive.SimulatedModule.COUPLING;
import static org.mrt3216.lib.drive.SimulatedModule.DRIVE_RATIO;
import static org.mrt3216.lib.drive.SimulatedModule.SLIP_CURRENT_AMPS;
import static org.mrt3216.lib.drive.SimulatedModule.STEER_RATIO;
import static org.mrt3216.lib.drive.SimulatedModule.await;
import static org.mrt3216.lib.drive.SimulatedModule.configOf;
import static org.mrt3216.lib.drive.SimulatedModule.read;
import static org.mrt3216.lib.drive.SimulatedModule.setEnabled;
import static org.mrt3216.lib.drive.SimulatedModule.untilOk;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;

/**
 * What {@link ModuleIOTalonFX} tells the real devices, on the motors and the CANcoder that Phoenix
 * simulates: the settings each device then holds, and what each command makes each motor do.
 */
class ModuleIOTalonFXSetupTest {
    private static final CANBus BUS = new CANBus("module-setup");
    private static final double TWO_PI = 2.0 * Math.PI;

    @Test
    void theDriveMotorHoldsTheModulesSettings() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 1)) {
            giveDifferentGains(module);
            // The other way round than the IO sets them, so that a setting left out shows.
            TalonFXConfiguration initial = module.constants.DriveMotorInitialConfigs;
            initial.MotorOutput.NeutralMode = NeutralModeValue.Coast;
            initial.CurrentLimits.StatorCurrentLimitEnable = false;
            initial.CurrentLimits.SupplyCurrentLimit = 55.0;
            untilOk("moving the drive motor", () -> module.drive.setPosition(7.0, CALL_TIMEOUT_SECS));
            untilOk("moving the turn motor", () -> module.turn.setPosition(3.0, CALL_TIMEOUT_SECS));
            module.start();

            TalonFXConfiguration held = configOf(module.drive);
            assertEquals(NeutralModeValue.Brake, held.MotorOutput.NeutralMode);
            assertEquals(DRIVE_RATIO, held.Feedback.SensorToMechanismRatio, 1e-3);
            assertEquals(FeedbackSensorSourceValue.RotorSensor, held.Feedback.FeedbackSensorSource);
            assertEquals(SLIP_CURRENT_AMPS, held.CurrentLimits.StatorCurrentLimit, 0.1);
            assertTrue(held.CurrentLimits.StatorCurrentLimitEnable);
            assertEquals(SLIP_CURRENT_AMPS, held.TorqueCurrent.PeakForwardTorqueCurrent, 0.1);
            assertEquals(-SLIP_CURRENT_AMPS, held.TorqueCurrent.PeakReverseTorqueCurrent, 0.1);
            assertEquals(55.0, held.CurrentLimits.SupplyCurrentLimit, 0.1, "the robot's own setting stays");
            assertEquals(0.25, held.Slot0.kP, 1e-3);
            assertEquals(0.75, held.Slot0.kV, 1e-3);
            await("the wheel distance starts at zero", () -> Math.abs(read(module.drive.getPosition(false))) < 0.01);
        }
    }

    @Test
    void theTurnMotorHoldsTheModulesSettings() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 4)) {
            giveDifferentGains(module);
            module.constants.SteerMotorInitialConfigs.MotorOutput.NeutralMode = NeutralModeValue.Coast;
            module.constants.SteerMotorInitialConfigs.CurrentLimits.StatorCurrentLimit = 45.0;
            module.start();

            TalonFXConfiguration held = configOf(module.turn);
            assertEquals(NeutralModeValue.Brake, held.MotorOutput.NeutralMode);
            assertEquals(FeedbackSensorSourceValue.FusedCANcoder, held.Feedback.FeedbackSensorSource);
            assertEquals(module.encoder.getDeviceID(), held.Feedback.FeedbackRemoteSensorID);
            assertEquals(STEER_RATIO, held.Feedback.RotorToSensorRatio, 1e-3);
            assertEquals(1.0, held.Feedback.SensorToMechanismRatio, 1e-3, "the encoder sits on the module");
            assertTrue(held.ClosedLoopGeneral.ContinuousWrap, "the short way round");
            assertEquals(45.0, held.CurrentLimits.StatorCurrentLimit, 0.1, "the robot's own setting stays");
            assertEquals(30.0, held.Slot0.kP, 1e-3);
            assertEquals(1.5, held.Slot0.kV, 1e-3);
            // 100 motor rotations per second is 5 at the module, reached in 0.1 s; 0.12 V per rps.
            assertEquals(5.0, held.MotionMagic.MotionMagicCruiseVelocity, 1e-2);
            assertEquals(50.0, held.MotionMagic.MotionMagicAcceleration, 1e-1);
            assertEquals(2.4, held.MotionMagic.MotionMagicExpo_kV, 1e-3);
            assertEquals(0.1, held.MotionMagic.MotionMagicExpo_kA, 1e-3);
        }
    }

    private static void giveDifferentGains(SimulatedModule module) {
        module.constants.DriveMotorGains.withKP(0.25).withKV(0.75);
        module.constants.SteerMotorGains.withKP(30.0).withKV(1.5);
    }

    /** Each of the three devices has its own direction. A wrong one drives or steers away. */
    @Test
    void eachDeviceTurnsTheWayItsOwnSettingSays() throws Exception {
        boolean[][] driveTurnEncoder = {
            {true, false, false}, {false, true, false}, {false, false, true}, {true, true, true}
        };
        try (SimulatedModule module = new SimulatedModule(BUS, 7)) {
            for (boolean[] inverted : driveTurnEncoder) {
                module.constants.DriveMotorInverted = inverted[0];
                module.constants.SteerMotorInverted = inverted[1];
                module.constants.EncoderInverted = inverted[2];
                module.start();
                String what = "drive " + inverted[0] + ", turn " + inverted[1] + ", encoder " + inverted[2];
                assertEquals(direction(inverted[0]), configOf(module.drive).MotorOutput.Inverted, what);
                assertEquals(direction(inverted[1]), configOf(module.turn).MotorOutput.Inverted, what);
                assertEquals(
                        inverted[2]
                                ? SensorDirectionValue.Clockwise_Positive
                                : SensorDirectionValue.CounterClockwise_Positive,
                        encoderConfig(module).MagnetSensor.SensorDirection,
                        what);
            }
        }
    }

    private static InvertedValue direction(boolean inverted) {
        return inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    }

    @Test
    void theEncoderHoldsTheModulesOffset() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 10)) {
            module.constants.EncoderOffset = -0.135;
            module.constants.EncoderInitialConfigs.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.75;
            module.start();
            CANcoderConfiguration held = encoderConfig(module);
            assertEquals(-0.135, held.MagnetSensor.MagnetOffset, 1e-3);
            assertEquals(
                    0.75, held.MagnetSensor.AbsoluteSensorDiscontinuityPoint, 1e-3, "the robot's own setting stays");
        }
    }

    private static CANcoderConfiguration encoderConfig(SimulatedModule module) {
        CANcoderConfiguration held = new CANcoderConfiguration();
        untilOk("the encoder's config", () -> module.encoder.getConfigurator().refresh(held, CALL_TIMEOUT_SECS));
        return held;
    }

    @Test
    void theSteeringUsesTheKindOfFeedbackItIsToldTo() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 13)) {
            module.constants.FeedbackSource = SteerFeedbackType.RemoteCANcoder;
            module.start();
            assertEquals(
                    FeedbackSensorSourceValue.RemoteCANcoder, configOf(module.turn).Feedback.FeedbackSensorSource);
            module.constants.FeedbackSource = SteerFeedbackType.SyncCANcoder;
            module.start();
            assertEquals(
                    FeedbackSensorSourceValue.SyncCANcoder, configOf(module.turn).Feedback.FeedbackSensorSource);
        }
    }

    /** This IO reads a CANcoder. Another sensor must not quietly leave the steering without one. */
    @Test
    void aSteeringSensorThatIsNotACancoderIsRefused() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 16)) {
            module.constants.FeedbackSource = SteerFeedbackType.FusedCANdiPWM1;
            var error = assertThrows(IllegalArgumentException.class, module::start);
            assertTrue(error.getMessage().contains("FusedCANdiPWM1"), error.getMessage());
        }
    }

    /** Drive in volts and steering in amps, then the other way round. */
    @Test
    void openLoopOutputIsVoltsOrAmpsAsEachMotorsSettingSays() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 19)) {
            useOutputs(module, ClosedLoopOutputType.Voltage, ClosedLoopOutputType.TorqueCurrentFOC);
            setEnabled(true);
            module.io.setDriveOpenLoop(0.5);
            module.io.setTurnOpenLoop(-12.0);
            mode(module.drive, ControlModeValue.VoltageFOC);
            mode(module.turn, ControlModeValue.TorqueCurrentFOC);
            becomes("drive volts", 0.5, 0.05, () -> read(module.drive.getMotorVoltage(false)));
            becomes("steering amps", -12.0, 0.5, () -> read(module.turn.getTorqueCurrent(false)));

            useOutputs(module, ClosedLoopOutputType.TorqueCurrentFOC, ClosedLoopOutputType.Voltage);
            module.io.setDriveOpenLoop(-20.0);
            module.io.setTurnOpenLoop(0.4);
            mode(module.drive, ControlModeValue.TorqueCurrentFOC);
            mode(module.turn, ControlModeValue.VoltageFOC);
            becomes("drive amps", -20.0, 0.5, () -> read(module.drive.getTorqueCurrent(false)));
            becomes("steering volts", 0.4, 0.05, () -> read(module.turn.getMotorVoltage(false)));
        }
    }

    /** The motor also turns with the steering, so that the wheel itself runs at the asked speed. */
    @Test
    void theDriveSpeedIsInWheelRotationsPlusWhatTheSteeringAdds() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 22)) {
            for (ClosedLoopOutputType output : ClosedLoopOutputType.values()) {
                boolean volts = output == ClosedLoopOutputType.Voltage;
                useOutputs(
                        module,
                        output,
                        volts ? ClosedLoopOutputType.TorqueCurrentFOC : ClosedLoopOutputType.Voltage);
                module.encoder.getSimState().setVelocity(2.0);
                module.loopUntil(
                        "the steering's speed", () -> Math.abs(module.inputs.turnVelocityRadPerSec - 2.0 * TWO_PI) < 0.1);
                module.io.setDriveVelocity(3.0 * TWO_PI);
                mode(
                        module.drive,
                        volts ? ControlModeValue.VelocityVoltageFOC : ControlModeValue.VelocityTorqueCurrentFOC);
                becomes(
                        "drive speed in " + output,
                        3.0 + 2.0 * COUPLING,
                        0.05,
                        () -> read(module.drive.getClosedLoopReference(false)));
            }
        }
    }

    @Test
    void theSteeringAngleIsInModuleRotations() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 25)) {
            for (ClosedLoopOutputType output : ClosedLoopOutputType.values()) {
                boolean volts = output == ClosedLoopOutputType.Voltage;
                useOutputs(
                        module,
                        volts ? ClosedLoopOutputType.TorqueCurrentFOC : ClosedLoopOutputType.Voltage,
                        output);
                module.io.setTurnPosition(Rotation2d.fromDegrees(45.0));
                mode(
                        module.turn,
                        volts ? ControlModeValue.PositionVoltageFOC : ControlModeValue.PositionTorqueCurrentFOC);
                becomes(
                        "steering angle in " + output,
                        0.125,
                        0.002,
                        () -> read(module.turn.getClosedLoopReference(false)));
            }
        }
    }

    /** Coasting is for the wheel; the steering keeps its angle. */
    @Test
    void coastingFreesTheWheelAndNotTheSteering() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 28)) {
            module.start();
            setEnabled(true);
            module.io.setTurnPosition(Rotation2d.ZERO);
            module.io.setDriveOpenLoop(1.0);
            mode(module.drive, ControlModeValue.VoltageFOC);
            mode(module.turn, ControlModeValue.PositionVoltageFOC);
            module.io.coastDrive();
            mode(module.drive, ControlModeValue.CoastOut);
            assertEquals(ControlModeValue.PositionVoltageFOC, module.turn.getControlMode(true).getValue());
            becomes("volts while coasting", 0.0, 0.05, () -> read(module.drive.getMotorVoltage(false)));
        }
    }

    private static void useOutputs(
            SimulatedModule module, ClosedLoopOutputType drive, ClosedLoopOutputType steer) throws Exception {
        module.constants.DriveMotorClosedLoopOutput = drive;
        module.constants.SteerMotorClosedLoopOutput = steer;
        module.start();
    }

    private static void mode(TalonFX motor, ControlModeValue wanted) {
        await(motor + " in " + wanted, () -> motor.getControlMode(true).getValue() == wanted);
    }

    private static void becomes(String what, double expected, double tolerance, DoubleSupplier value) {
        await(what + " " + expected, () -> Math.abs(value.getAsDouble() - expected) < tolerance);
    }
}
