// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Pounds;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.Arm;
import yams.commands3.mechanisms.Elevator;
import yams.commands3.mechanisms.FlyWheel;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.SmartMechanism;
import yams.core.mechanisms.config.ArmConfig;
import yams.core.mechanisms.config.ElevatorConfig;
import yams.core.mechanisms.config.FlyWheelConfig;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.remote.TalonFXWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * The YAMS Commands v3 mechanisms on a simulated TalonFX, through {@link MechanismIOYams}: they go
 * where they are told and stay there against gravity. The shapes are the 2027 robot's placeholder
 * arm, elevator and rollers, with stiffer gains so that gravity leaves almost no error. It guards the YAMS build in {@code betalibs/}, whose own tests do not
 * run these classes.
 */
class MechanismIOYamsSimTest {
    private static final class Owner implements Mechanism {}

    @BeforeAll
    static void enable() {
        HAL.initialize();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @AfterAll
    static void disable() {
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** Runs in real time, because Phoenix simulates the motor on its own thread. */
    private static MotorInputs run(MechanismIOYams io, double seconds) {
        MotorInputs inputs = new MotorInputs();
        for (int i = 0; i < seconds / 0.02; i++) {
            io.updateInputs(inputs);
            io.periodic();
            DriverStationSim.notifyNewData(); // keeps the simulated motors enabled
            Timer.delay(0.02);
        }
        return inputs;
    }

    private static SmartMotorControllerConfig motorConfig(double reduction, ControlMode mode) {
        return new SmartMotorControllerConfig(new Owner())
                .withControlMode(mode)
                .withGearing(new MechanismGearing(GearBox.fromReductionStages(reduction)))
                .withZeroPower(MotorMode.BRAKE)
                .withStatorCurrentLimit(Amps.of(60.0));
    }

    private static TalonFXWrapper talon(int id, SmartMotorControllerConfig config) {
        return new TalonFXWrapper(new TalonFX(id, new CANBus("can_s0")), DCMotor.getKrakenX60(1), config);
    }

    private static void assertGoesToAndHolds(
            SmartMechanism mechanism, double goalRotations, double toleranceRotations) {
        MechanismIOYams io = new MechanismIOYams(mechanism);
        run(io, 0.1);
        io.setPosition(goalRotations);
        assertEquals(goalRotations, run(io, 2.0).positionRotations, toleranceRotations, "arrives");
        assertEquals(goalRotations, run(io, 1.0).positionRotations, toleranceRotations, "holds");
    }

    @Test
    void armReachesAnAngleAndHoldsIt() {
        Arm arm =
                new Arm(
                        new ArmConfig()
                                .withLength(Meters.of(0.45))
                                .withHardLimits(Degrees.of(-15.0), Degrees.of(115.0))
                                .withTelemetry("TestArm", TelemetryVerbosity.LOW),
                        talon(
                                41,
                                motorConfig(60.0, ControlMode.CLOSED_LOOP)
                                        .withClosedLoopController(100.0, 0.0, 1.0)
                                        .withTrapezoidalProfile(
                                                DegreesPerSecond.of(270.0), DegreesPerSecondPerSecond.of(540.0))
                                        .withFeedforward(new ArmFeedforward(0.1, 0.4, 0.0, 0.0))
                                        .withSoftLimits(Degrees.of(-10.0), Degrees.of(110.0))
                                        .withStartingPosition(Degrees.of(90.0))
                                        .withMomentOfInertia(Meters.of(0.45), Pounds.of(8.0))
                                        .withTelemetry("TestArmMotor", TelemetryVerbosity.LOW)));
        assertGoesToAndHolds(arm, 20.0 / 360.0, 3.0 / 360.0);
    }

    @Test
    void elevatorReachesAHeightAndHoldsIt() {
        double drumMeters = 0.25 * 22 * 0.0254;
        Elevator elevator =
                new Elevator(
                        new ElevatorConfig()
                                .withHardLimits(Meters.of(0.0), Meters.of(1.25))
                                .withCarriageWeight(Pounds.of(12.0))
                                .withTelemetry("TestElevator", TelemetryVerbosity.LOW),
                        talon(
                                42,
                                motorConfig(12.0, ControlMode.CLOSED_LOOP)
                                        .withMechanismCircumference(Meters.of(drumMeters))
                                        .withClosedLoopController(40.0, 0.0, 0.0)
                                        .withTrapezoidalProfile(
                                                MetersPerSecond.of(0.8), MetersPerSecondPerSecond.of(4.0))
                                        .withFeedforward(new ElevatorFeedforward(0.1, 0.35, 0.0, 0.0))
                                        .withSoftLimits(Meters.of(0.0), Meters.of(1.2))
                                        .withStartingPosition(Meters.of(0.0))
                                        .withTelemetry("TestElevatorMotor", TelemetryVerbosity.LOW)));
        assertGoesToAndHolds(elevator, 0.8 / drumMeters, 0.02 / drumMeters);
    }

    @Test
    void flyWheelSpinsWithTheVoltageAndStops() {
        FlyWheel rollers =
                new FlyWheel(
                        new FlyWheelConfig()
                                .withDiameter(Inches.of(2.0))
                                .withTelemetry("TestRollers", TelemetryVerbosity.LOW),
                        talon(
                                43,
                                motorConfig(3.0, ControlMode.OPEN_LOOP)
                                        .withMomentOfInertia(Inches.of(1.0), Pounds.of(0.5))
                                        .withTelemetry("TestRollersMotor", TelemetryVerbosity.LOW)));
        MechanismIOYams io = new MechanismIOYams(rollers);
        run(io, 0.1);
        io.setVoltage(6.0);
        // Free speed is about 100 motor rotations per second at 12 V, so about 17 at 6 V through 3:1.
        assertEquals(17.0, run(io, 1.0).velocityRotationsPerSec, 2.0);
        io.setVoltage(-6.0);
        assertTrue(run(io, 1.0).velocityRotationsPerSec < -15.0, "runs backward");
        io.stop();
        assertEquals(0.0, run(io, 1.0).velocityRotationsPerSec, 1.0);
    }
}
