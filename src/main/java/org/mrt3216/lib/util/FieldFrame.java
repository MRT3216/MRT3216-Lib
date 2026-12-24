// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Where field coordinates start and which way X points. WPILib 2027 moves the origin from the blue
 * corner to the center of the field and turns the axes around, so every rule that depends on it asks
 * {@link #CURRENT}. Moving to that WPILib means changing that one line (docs/plans/center-origin.md
 * lists what else moves); {@code FieldFrameTest} fails while it does not match the fields WPILib
 * ships.
 */
public enum FieldFrame {
    /**
     * Up to WPILib 2027 alpha 8: the origin is the right-hand corner of the blue wall and X points
     * away from that wall. X runs from 0 to the field length, Y from 0 to the width.
     */
    BLUE_CORNER,
    /**
     * From WPILib 2027 beta 1: the origin is the center of the field and X points toward the blue
     * wall. X runs from minus to plus half the length, Y from minus to plus half the width.
     */
    CENTER;

    /** The frame of the WPILib version this lib is built with. */
    public static final FieldFrame CURRENT = BLUE_CORNER;

    /**
     * True when a point is on the field, or at most {@code margin} outside it. False for NaN.
     *
     * @param length field length (X), meters
     * @param width field width (Y), meters
     * @param margin allowance outside the field, meters
     */
    public boolean contains(double x, double y, double length, double width, double margin) {
        double minX = this == CENTER ? -length / 2.0 : 0.0;
        double minY = this == CENTER ? -width / 2.0 : 0.0;
        return x >= minX - margin
                && x <= minX + length + margin
                && y >= minY - margin
                && y <= minY + width + margin;
    }

    /** The point opposite along one axis of the given size: rotated or mirrored about the center. */
    public double opposite(double coordinate, double size) {
        return this == CENTER ? -coordinate : size - coordinate;
    }

    /**
     * The heading of a robot facing away from its own drivers, toward the other alliance's wall. This
     * is what "forward" on the stick means, and what a heading reset sets.
     */
    public Rotation2d awayFromDrivers(Alliance alliance) {
        // X points away from the blue wall in the old frame and toward it in the new one.
        boolean alongX = (alliance == Alliance.BLUE) == (this == BLUE_CORNER);
        return alongX ? Rotation2d.ZERO : Rotation2d.PI;
    }
}
