// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.ModuleIO.ModuleIOInputs;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.Timer;

/** The simulated module moves as its motors, gears and commands say, and reports what it did. */
class ModuleIOSimMotionTest {
    private static final double LOOP_SECS = 0.02;
    private static final double DRIVE_RATIO = 6.0;
    private static final double STEER_RATIO = 12.0;
    /** A Kraken X60 with FOC turns at 5800 rpm without a load, in radians per second. */
    private static final double MOTOR_FREE_SPEED = 5800.0 / 60.0 * 2.0 * Math.PI;

    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize());
    }

    private final ModuleIOInputs inputs = new ModuleIOInputs();
    private final ModuleIOSim io = sim(DRIVE_RATIO, 0.01, 0.004);

    private static ModuleIOSim sim(double driveRatio, double driveInertia, double steerInertia) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> c =
                new SwerveModuleConstants<>();
        c.DriveMotorGearRatio = driveRatio;
        c.SteerMotorGearRatio = STEER_RATIO;
        c.DriveInertia = driveInertia;
        c.SteerInertia = steerInertia;
        return new ModuleIOSim(c, DCMotor.getKrakenX60Foc(1), DCMotor.getKrakenX60Foc(1));
    }

    private void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / LOOP_SECS); i++) {
            io.updateInputs(inputs);
        }
    }

    /** Full voltage ends at the motor's free speed over the gear ratio, each way, and more does no more. */
    @Test
    void eachMotorRunsUpToItsFreeSpeedBehindItsOwnGears() {
        for (double volts : new double[] {12.0, -12.0, 50.0}) {
            io.setDriveOpenLoop(volts);
            io.setTurnOpenLoop(-volts);
            run(5.0);
            double way = Math.signum(volts);
            double driveSpeed = way * MOTOR_FREE_SPEED / DRIVE_RATIO;
            double turnSpeed = -way * MOTOR_FREE_SPEED / STEER_RATIO;
            assertEquals(driveSpeed, inputs.driveVelocityRadPerSec, 1.0, "drive at " + volts + " V");
            assertEquals(turnSpeed, inputs.turnVelocityRadPerSec, 0.5, "turn at " + -volts + " V");

            double drivePosition = inputs.drivePositionRad;
            Rotation2d turnPosition = inputs.turnPosition;
            run(LOOP_SECS);
            assertEquals(driveSpeed * LOOP_SECS, inputs.drivePositionRad - drivePosition, 0.03);
            assertEquals(
                    turnSpeed * LOOP_SECS, inputs.turnPosition.minus(turnPosition).getRadians(), 0.02);
        }
    }

    /** A full battery reads above 12 V. The simulated motors still get 12 V at most, each way. */
    @Test
    void aFullBatteryDoesNotMakeTheMotorsFaster() {
        double before = RoboRioSim.getVInVoltage();
        RoboRioSim.setVInVoltage(14.0);
        try {
            for (double volts : new double[] {14.0, -14.0}) {
                io.setDriveOpenLoop(volts);
                io.setTurnOpenLoop(volts);
                run(5.0);
                double motorSpeed = Math.signum(volts) * MOTOR_FREE_SPEED;
                assertEquals(motorSpeed / DRIVE_RATIO, inputs.driveVelocityRadPerSec, 1.0);
                assertEquals(motorSpeed / STEER_RATIO, inputs.turnVelocityRadPerSec, 0.5);
            }
        } finally {
            RoboRioSim.setVInVoltage(before);
        }
    }

    /** A heavier wheel starts slower. The steering's weight does not matter to it, and the other way round. */
    @Test
    void eachMotorFeelsItsOwnInertia() {
        double[] light = speedsAfterOneLoop(sim(DRIVE_RATIO, 0.01, 0.01));
        double[] heavyWheel = speedsAfterOneLoop(sim(DRIVE_RATIO, 0.05, 0.01));
        double[] heavySteering = speedsAfterOneLoop(sim(DRIVE_RATIO, 0.01, 0.05));
        assertTrue(heavyWheel[0] < 0.7 * light[0], heavyWheel[0] + " against " + light[0]);
        assertEquals(light[1], heavyWheel[1], 1e-9);
        assertEquals(light[0], heavySteering[0], 1e-9);
        assertTrue(heavySteering[1] < 0.7 * light[1], heavySteering[1] + " against " + light[1]);
    }

    private static double[] speedsAfterOneLoop(ModuleIOSim module) {
        ModuleIOInputs in = new ModuleIOInputs();
        module.setDriveOpenLoop(6.0);
        module.setTurnOpenLoop(6.0);
        module.updateInputs(in);
        return new double[] {in.driveVelocityRadPerSec, in.turnVelocityRadPerSec};
    }

    /** At the gearing its feedforward was made for (0.91 V per wheel rotation per second), both ways. */
    @Test
    void theWheelReachesTheAskedSpeed() {
        double matchingRatio = 0.91035 * MOTOR_FREE_SPEED / (2.0 * Math.PI) / 12.0;
        ModuleIOSim matched = sim(matchingRatio, 0.01, 0.004);
        for (double speed : new double[] {40.0, -25.0}) {
            matched.setDriveVelocity(speed);
            matched.updateInputs(inputs);
            double startVolts = Math.abs(inputs.driveAppliedVolts);
            for (int i = 0; i < 250; i++) {
                matched.updateInputs(inputs);
            }
            assertEquals(speed, inputs.driveVelocityRadPerSec, 0.5);
            assertTrue(startVolts > Math.abs(inputs.driveAppliedVolts) + 0.5, "pushes harder while too slow");
        }
    }

    @Test
    void theSteeringReachesTheAskedAngleTheShortWay() {
        io.setTurnPosition(Rotation2d.fromDegrees(170.0));
        run(2.0);
        assertEquals(170.0, inputs.turnPosition.getDegrees(), 1.0);
        assertEquals(170.0, inputs.turnAbsolutePosition.getDegrees(), 1.0);

        io.setTurnPosition(Rotation2d.fromDegrees(-170.0));
        run(2 * LOOP_SECS);
        assertTrue(inputs.turnVelocityRadPerSec > 0.0, "on through 180 degrees, not back through 0");
        run(2.0);
        assertEquals(-170.0, inputs.turnPosition.getDegrees(), 1.0);
    }

    /** An open-loop command ends the speed or angle control before it. */
    @Test
    void openLoopTakesOverFromClosedLoop() {
        io.setDriveVelocity(30.0);
        io.setTurnPosition(Rotation2d.fromDegrees(90.0));
        run(LOOP_SECS);
        assertTrue(inputs.driveAppliedVolts > 1.0 && inputs.turnAppliedVolts > 1.0);
        io.setDriveOpenLoop(-0.5);
        io.setTurnOpenLoop(-0.25);
        run(3 * LOOP_SECS);
        assertEquals(-0.5, inputs.driveAppliedVolts, 1e-9);
        assertEquals(-0.25, inputs.turnAppliedVolts, 1e-9);
    }

    /** 6 V of a 12 V battery is half duty, so the battery gives half the winding current, either way round. */
    @Test
    void currentsArePositiveAndEachMotorsOwn() {
        ModuleIOSim heavy = sim(DRIVE_RATIO, 0.1, 0.1); // still speeding up after one loop
        heavy.setDriveOpenLoop(-6.0);
        heavy.setTurnOpenLoop(-3.0);
        heavy.updateInputs(inputs);
        assertTrue(inputs.driveCurrentAmps > 1.0, "drive " + inputs.driveCurrentAmps);
        assertTrue(inputs.turnCurrentAmps > 1.0, "turn " + inputs.turnCurrentAmps);
        assertEquals(0.5 * inputs.driveCurrentAmps, inputs.driveSupplyCurrentAmps, 1e-9);
        assertEquals(0.25 * inputs.turnCurrentAmps, inputs.turnSupplyCurrentAmps, 1e-9);

        // Fast motors that are told to slow down push current back.
        heavy.setDriveOpenLoop(12.0);
        heavy.setTurnOpenLoop(12.0);
        for (int i = 0; i < 250; i++) {
            heavy.updateInputs(inputs);
        }
        heavy.setDriveOpenLoop(3.0);
        heavy.setTurnOpenLoop(3.0);
        heavy.updateInputs(inputs);
        assertTrue(inputs.driveCurrentAmps > 1.0, "drive, slowing down " + inputs.driveCurrentAmps);
        assertTrue(inputs.turnCurrentAmps > 1.0, "turn, slowing down " + inputs.turnCurrentAmps);
        assertTrue(inputs.driveSupplyCurrentAmps > 0.0);
        assertTrue(inputs.turnSupplyCurrentAmps > 0.0);
    }

    @Test
    void theModuleReportsItselfHealthyWithOneFreshOdometrySampleALoop() {
        io.setDriveOpenLoop(6.0);
        io.setTurnOpenLoop(2.0);
        run(0.1);
        double before = Timer.getTimestamp();
        run(LOOP_SECS);
        double after = Timer.getTimestamp();
        assertTrue(inputs.driveConnected);
        assertTrue(inputs.turnConnected);
        assertTrue(inputs.turnEncoderConnected);
        assertEquals(25.0, inputs.driveTemperatureCelsius);
        assertEquals(25.0, inputs.turnTemperatureCelsius);

        assertEquals(1, inputs.odometryTimestamps.length);
        double time = inputs.odometryTimestamps[0];
        assertTrue(time >= before && time <= after, before + " <= " + time + " <= " + after);
        assertTrue(inputs.drivePositionRad > 0.1 && inputs.turnPosition.getRadians() > 0.01, "it moved");
        assertArrayEquals(new double[] {inputs.drivePositionRad}, inputs.odometryDrivePositionsRad);
        assertArrayEquals(new Rotation2d[] {inputs.turnPosition}, inputs.odometryTurnPositions);
    }
}
