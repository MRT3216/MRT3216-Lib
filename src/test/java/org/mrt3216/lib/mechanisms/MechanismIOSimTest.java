// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * {@link MechanismIOSim} against numbers worked out by hand. The motor has round ones: at 12 V it
 * turns 100 times a second with no load, and at standstill it pulls 350 A for 7 N m. The gearbox is
 * 10:1, so the mechanism tops out at 10 rotations per second.
 */
class MechanismIOSimTest {
    private static final double GEARING = 10.0;
    /** Up to speed within a second or two. */
    private static final double LIGHT_KG_M2 = 0.05;
    /** So heavy that nothing below moves it by a thousandth of a rotation in half a second. */
    private static final double IMMOVABLE_KG_M2 = 1e6;

    private final MotorInputs inputs = new MotorInputs();

    private static MechanismIOSim io(double inertiaKgM2, double kP) {
        DCMotor motor = new DCMotor(12.0, 7.0, 350.0, 0.0, UnitConversions.rotationsToRadians(100.0), 1);
        return new MechanismIOSim(motor, GEARING, inertiaKgM2, kP);
    }

    private void loops(MechanismIOSim io, int count) {
        for (int i = 0; i < count; i++) {
            io.updateInputs(inputs);
        }
    }

    @Test
    void speedFollowsTheVoltageThroughTheGearbox() {
        for (double volts : new double[] {12.0, 6.0, -6.0}) {
            MechanismIOSim io = io(LIGHT_KG_M2, 1.0);
            io.setVoltage(volts);
            loops(io, 500);
            assertEquals(10.0 * volts / 12.0, inputs.velocityRotationsPerSec, 0.01, volts + " V");
            assertEquals(volts, inputs.appliedVolts);
            double before = inputs.positionRotations;
            loops(io, 50); // one second
            assertEquals(10.0 * volts / 12.0, inputs.positionRotations - before, 0.01, volts + " V");
        }
    }

    /** 70 N m after the gearbox on 100 kg m^2 is 0.7 rad/s^2, and a loop lasts 20 ms. */
    @Test
    void oneCallIsOneTwentyMillisecondLoop() {
        MechanismIOSim io = io(100.0, 1.0);
        io.setVoltage(12.0);
        loops(io, 1);
        assertEquals(0.7 * 0.02, UnitConversions.rotationsToRadians(inputs.velocityRotationsPerSec), 1e-4);
        loops(io, 49);
        assertEquals(0.7 * 1.0, UnitConversions.rotationsToRadians(inputs.velocityRotationsPerSec), 0.01);
    }

    @Test
    void theBatteryGivesNoMoreThanTwelveVolts() {
        for (int sign : new int[] {1, -1}) {
            MechanismIOSim io = io(IMMOVABLE_KG_M2, 5.0);
            io.setVoltage(sign * 20.0);
            loops(io, 1);
            assertEquals(sign * 12.0, inputs.appliedVolts, "open loop");
            io.setPosition(sign * 100.0);
            loops(io, 1);
            assertEquals(sign * 12.0, inputs.appliedVolts, "position control");
            io.setVelocity(sign * 100.0);
            loops(io, 1);
            assertEquals(sign * 12.0, inputs.appliedVolts, "velocity control");
        }
    }

    /** At standstill 6 V is half the stall current, and half of that again comes from the battery. */
    @Test
    void currentsAreThoseOfAStalledMotorInBothDirections() {
        for (double volts : new double[] {6.0, -6.0}) {
            MechanismIOSim io = io(IMMOVABLE_KG_M2, 1.0);
            io.setVoltage(volts);
            loops(io, 1);
            assertEquals(175.0, inputs.statorCurrentAmps, 0.1, volts + " V");
            assertEquals(87.5, inputs.supplyCurrentAmps, 0.1, volts + " V");
        }
    }

    /** From 12 V down to 3 V the motor brakes with up to 9/12 of its stall current. */
    @Test
    void aBrakingMotorsCurrentIsNotNegative() {
        MechanismIOSim io = io(5.0, 1.0);
        io.setVoltage(12.0);
        loops(io, 3000);
        assertEquals(10.0, inputs.velocityRotationsPerSec, 0.01);
        io.setVoltage(3.0);
        loops(io, 1);
        assertEquals(262.5, inputs.statorCurrentAmps, 5.0);
        assertEquals(262.5 * 3.0 / 12.0, inputs.supplyCurrentAmps, 1.5);
    }

    @Test
    void positionControlPushesInProportionToTheDistanceInRotations() {
        MechanismIOSim io = io(IMMOVABLE_KG_M2, 2.0);
        io.resetPosition(1.0);
        io.setPosition(4.0);
        loops(io, 1);
        assertEquals(2.0 * 3.0, inputs.appliedVolts, 1e-3);
        assertEquals(4.0, inputs.setpointRotations);
        io.setPosition(0.0);
        loops(io, 1);
        assertEquals(-2.0 * 1.0, inputs.appliedVolts, 1e-3);
    }

    /** With no gain at all the feedforward alone gives 3 of the 10 rotations per second 12 V gives. */
    @Test
    void velocityControlHoldsASpeedWithoutAnError() {
        MechanismIOSim io = io(LIGHT_KG_M2, 0.0);
        io.setVelocity(3.0);
        loops(io, 500);
        assertEquals(3.0, inputs.velocityRotationsPerSec, 0.01);
        assertEquals(3.6, inputs.appliedVolts, 0.01);
        assertTrue(Double.isNaN(inputs.setpointRotations), "no position setpoint");
    }

    @Test
    void openLoopAndStopEndAPositionGoal() {
        MechanismIOSim io = io(IMMOVABLE_KG_M2, 2.0);
        io.setPosition(3.0);
        loops(io, 1);
        io.setVoltage(-1.5);
        loops(io, 2);
        assertEquals(-1.5, inputs.appliedVolts);
        assertTrue(Double.isNaN(inputs.setpointRotations), "open loop has no position setpoint");

        io.setPosition(3.0);
        loops(io, 1);
        io.stop();
        loops(io, 2);
        assertEquals(0.0, inputs.appliedVolts);
        assertTrue(Double.isNaN(inputs.setpointRotations), "neither has a stopped motor");
    }

    /**
     * One rotation away, a gain of 1 V per rotation and second adds 0.02 V per loop. A command sets
     * its goal again in every loop, and that must not start the sum over; leaving closed loop does.
     */
    @Test
    void theIntegralBuildsUpUntilClosedLoopIsLeft() {
        for (boolean velocity : new boolean[] {false, true}) {
            MechanismIOSim io = io(IMMOVABLE_KG_M2, 0.0);
            io.setPid(0.0, 1.0, 0.0);
            double feedforward = velocity ? 1.2 : 0.0; // a tenth of top speed needs a tenth of 12 V
            for (int time = 0; time < 2; time++) {
                for (int i = 1; i <= 25; i++) {
                    if (velocity) {
                        io.setVelocity(1.0);
                    } else {
                        io.setPosition(1.0);
                    }
                    loops(io, 1);
                    assertEquals(
                            feedforward + 0.02 * i,
                            inputs.appliedVolts,
                            1e-3,
                            (velocity ? "velocity" : "position") + ", time " + time + ", loop " + i);
                }
                io.stop();
                loops(io, 1);
            }
        }
    }

    @Test
    void aResetMovesTheCountInRotationsAndIsConfirmed() {
        MechanismIOSim io = io(IMMOVABLE_KG_M2, 1.0);
        io.resetPosition(-2.5);
        loops(io, 1);
        assertEquals(-2.5, inputs.positionRotations, 1e-6);
        assertEquals(-2.5, inputs.confirmedResetRotations);
        assertEquals(25.0, inputs.temperatureCelsius, "a motor at room temperature");
    }
}
