// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** {@link SwerveDrive#commandedFieldVelocities}: the rule behind getCommandedFieldVelocities. */
class CommandedVelocityTest {
    private static final double EPS = 1e-9;

    @Test
    void commandIsTurnedFieldRelativeByTheHeading() {
        // Robot facing +y (90 degrees), commanded 2 m/s forward: that is +y on the field.
        ChassisVelocities field =
                SwerveDrive.commandedFieldVelocities(
                        new ChassisVelocities(2.0, 0.0, 0.5),
                        Rotation2d.fromDegrees(90.0),
                        new ChassisVelocities());
        assertEquals(0.0, field.vx, EPS);
        assertEquals(2.0, field.vy, EPS);
        assertEquals(0.5, field.omega, EPS);
    }

    @Test
    void withoutACommandTheMeasuredVelocityIsUsed() {
        ChassisVelocities measured = new ChassisVelocities(1.0, -1.0, 0.2);
        assertSame(
                measured,
                SwerveDrive.commandedFieldVelocities(null, Rotation2d.fromDegrees(30.0), measured));
    }
}
