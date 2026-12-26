// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

/** Steer-to-drive coupling math (the hardware calls around it need a real TalonFX). */
class ModuleIOTalonFXTest {
    // Testy: kCoupleRatio 3.5714, drive ratio 6.746.
    private static final double RATIO = ModuleIOTalonFX.couplingRatio(3.5714285714285716, 6.746031746031747);
    private static final double EPS = 1e-9;

    @Test
    void couplingRatioIsInWheelRotationsPerModuleRotation() {
        // One full module rotation turns the wheel about 0.53 rotations.
        assertEquals(0.529, RATIO, 1e-3);
    }

    @Test
    void positionIsUnchangedBeforeTrackingStarts() {
        assertEquals(12.0, ModuleIOTalonFX.uncoupledDrivePosition(12.0, 0.4, Double.NaN, RATIO), EPS);
    }

    @Test
    void positionDoesNotJumpWhenTrackingStarts() {
        // Tracking starts with the module at 0.4 rotations: no correction yet.
        assertEquals(12.0, ModuleIOTalonFX.uncoupledDrivePosition(12.0, 0.4, 0.4, RATIO), EPS);
    }

    @Test
    void steeringInPlaceLeavesTheWheelPositionUnchanged() {
        // Module turns one full rotation with the wheel held: the drive motor reports RATIO wheel
        // rotations of motion that never happened, and the correction removes it.
        double start = 0.25;
        double measuredDrive = 5.0 + 1.0 * RATIO;
        assertEquals(5.0, ModuleIOTalonFX.uncoupledDrivePosition(measuredDrive, start + 1.0, start, RATIO), EPS);
        // Turning back the other way also cancels.
        assertEquals(5.0, ModuleIOTalonFX.uncoupledDrivePosition(5.0 - 0.5 * RATIO, start - 0.5, start, RATIO), EPS);
    }

    @Test
    void velocityCorrectionHasTheOppositeSignToTheSetpointTerm() {
        // Steering at 2 rot/s with the wheel still: measured drive speed is coupling only.
        double measured = 2.0 * RATIO;
        assertEquals(0.0, ModuleIOTalonFX.uncoupledDriveVelocity(measured, 2.0, RATIO), EPS);
        // To hold the wheel still while steering, the motor must be commanded the coupling speed.
        assertEquals(measured, ModuleIOTalonFX.coupledDriveSetpoint(0.0, 2.0, RATIO), EPS);
        // With no steering, nothing changes.
        assertEquals(3.0, ModuleIOTalonFX.coupledDriveSetpoint(3.0, 0.0, RATIO), EPS);
        assertEquals(3.0, ModuleIOTalonFX.uncoupledDriveVelocity(3.0, 0.0, RATIO), EPS);
    }

    /** Whole turns count, but not when the motor starts to count anew. A wrong angle is no step at all. */
    @Test
    void wholeTurnsOfANewCountAreNotCounted() {
        ModuleIOTalonFX.TurnCount turns = new ModuleIOTalonFX.TurnCount();
        assertEquals(0.4, turns.follow(0.4, true, 1), EPS);
        double angle = 0.4;
        for (int i = 0; i < 30; i++) { // real turns do count
            angle += 0.1;
            assertEquals(angle, turns.follow(angle, true, 1), EPS);
        }
        assertEquals(3.4, turns.follow(0.0, false, 2), EPS, "a wrong one");
        assertEquals(3.5, turns.follow(0.5, true, 2), EPS, "three whole turns fewer");
        assertEquals(3.3, turns.follow(5.3, true, 3), EPS, "five more");
        assertEquals(3.2, turns.follow(5.2, true, 3), EPS);
        assertEquals(5.9, turns.follow(7.9, true, 3), EPS, "pushed 2.7 turns while it was silent");
    }
}
