// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.drive.ModuleIOInputsAutoLogged;
import org.mrt3216.lib.drive.ModuleIOTalonFX;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.mechanisms.MechanismIOYams;
import org.mrt3216.lib.mechanisms.MotorInputsAutoLogged;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Voltage;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/** Nothing repeats a one-shot motor's command but {@code keepAlive}, on the motors Phoenix simulates. */
class OneShotTalonFXTest {
    private static final double VOLTS = 3.0;

    /** The least a YAMS mechanism can be: a motor controller. */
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

    @BeforeAll
    static void start() {
        assertTrue(HAL.initialize());
    }

    @AfterEach
    void disable() {
        DriverStationSim.resetData();
    }

    @Test
    void aCommandGivenOnceIsHeldByKeepAliveAndEndsWithoutIt() {
        OneShotTalonFX motor = new OneShotTalonFX(20, new CANBus(""));
        SimulatedMotors.awaitAnswer(motor);
        assertHeldOnlyBy(motor, () -> motor.setControl(new VoltageOut(VOLTS)), motor::keepAlive);
    }

    @Test
    void theNewestCommandIsTheOneKept() {
        OneShotTalonFX motor = new OneShotTalonFX(21, new CANBus(""));
        SimulatedMotors.awaitAnswer(motor);
        motor.setControl(new VoltageOut(VOLTS));
        VoltageOut newest = new VoltageOut(-VOLTS);
        motor.setControl(newest);
        motor.keepAlive();
        motor.keepAlive();
        assertEquals(newest, motor.getAppliedControl());
        assertEquals(0.0, newest.UpdateFreqHz, "sent once, never repeated by Phoenix");
    }

    @Test
    void keepAliveBeforeTheFirstCommandSendsNothing() {
        OneShotTalonFX motor = new OneShotTalonFX(22, new CANBus(""));
        var before = motor.getAppliedControl();
        motor.keepAlive();
        assertEquals(before, motor.getAppliedControl());
    }

    @Test
    void aSwerveModulesMotorsAreOneShotAndItsInputsKeepThemAlive() {
        CANBus bus = new CANBus("");
        TalonFX drive = SimulatedMotors.awaitAnswer(new TalonFX(23, bus));
        TalonFX turn = SimulatedMotors.awaitAnswer(new TalonFX(24, bus));
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.DriveMotorId = 23;
        m.SteerMotorId = 24;
        m.EncoderId = 25;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 12.0;
        m.SlipCurrent = 80.0;
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        ModuleIOTalonFX io =
                new ModuleIOTalonFX(
                        new SwerveConfig(
                                bus, 0, null, m, m, m, m, 4.0, 100.0, false, 50.0, 5.0, 1.5, null, null, null),
                        m);
        ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
        assertHeldOnlyBy(drive, () -> io.setDriveOpenLoop(VOLTS), () -> io.updateInputs(inputs));
        assertHeldOnlyBy(turn, () -> io.setTurnOpenLoop(VOLTS), () -> io.updateInputs(inputs));
    }

    @Test
    void aYamsMechanismsMotorIsKeptAliveByItsInputs() {
        OneShotTalonFX motor = new OneShotTalonFX(26, new CANBus(""));
        SimulatedMotors.awaitAnswer(motor);
        var wrapper =
                new TalonFXWrapper(
                        motor,
                        DCMotor.getKrakenX60(1),
                        new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0));
        MechanismIOYams io = new MechanismIOYams(new BareMechanism(wrapper));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        assertHeldOnlyBy(motor, () -> io.setVoltage(VOLTS), () -> io.updateInputs(inputs));
    }

    /** The command is given once. It must last while {@code loop} runs, and end soon after it stops. */
    private static void assertHeldOnlyBy(TalonFX motor, Runnable command, Runnable loop) {
        StatusSignal<Voltage> volts = motor.getMotorVoltage(false);
        SimulatedMotors.setRate(volts, 100.0);
        motor.getSimState().setSupplyVoltage(12.0);
        long end = System.nanoTime() + 10_000_000_000L;
        do { // the motor is not enabled at once
            command.run();
            sleep(20);
        } while (!isOn(volts) && System.nanoTime() < end);
        assertTrue(isOn(volts), "never started");

        int off = 0;
        for (int i = 0; i < 50; i++) {
            loop.run();
            sleep(20);
            off += isOn(volts) ? 0 : 1;
        }
        // One stall of a busy test machine may cut it for a moment.
        assertTrue(off <= 5, "off in " + off + " of 50 loops");

        sleep(500);
        assertFalse(isOn(volts), "something still repeats the command");
    }

    private static boolean isOn(StatusSignal<Voltage> volts) {
        return Math.abs(volts.refresh(false).getValueAsDouble()) > 0.5;
    }

    /** Waits with the robot enabled, which the motor has to be told again and again. */
    private static void sleep(int millis) {
        try {
            for (int i = 0; i < millis; i += 20) {
                DriverStationSim.setDsAttached(true);
                DriverStationSim.setEnabled(true);
                DriverStationSim.notifyNewData();
                Thread.sleep(20);
            }
        } catch (InterruptedException e) {
            throw new IllegalStateException(e);
        }
    }
}
