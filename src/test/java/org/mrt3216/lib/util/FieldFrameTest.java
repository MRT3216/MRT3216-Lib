// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.util.FieldFrame.BLUE_CORNER;
import static org.mrt3216.lib.util.FieldFrame.CENTER;

import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation2d;

class FieldFrameTest {
    private static final double LENGTH = 16.0;
    private static final double WIDTH = 8.0;

    /** A blue-corner X or Y in the center frame: the same spot, axes turned around. */
    private static double toCenter(double coordinate, double size) {
        return size / 2.0 - coordinate;
    }

    /**
     * If this fails after a WPILib update, that WPILib moved the field origin: change {@link
     * FieldFrame#CURRENT} and follow docs/plans/center-origin.md. Do not change the test.
     */
    @Test
    void currentMatchesTheFieldsWpilibShips() {
        Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
        double length = field.getFieldLength();
        double width = field.getFieldWidth();
        for (FieldFrame frame : FieldFrame.values()) {
            boolean allInside =
                    field.getTags().stream()
                            .allMatch(
                                    tag ->
                                            frame.contains(
                                                    tag.getPose().getX(), tag.getPose().getY(), length, width, 0.1));
            assertEquals(
                    frame == FieldFrame.CURRENT,
                    allInside,
                    "WPILib's own tags " + (allInside ? "fit " : "do not fit ") + frame);
        }
    }

    /**
     * Tags fit a centered field also with X reversed, so one tag of a known wall is checked too: 2026's
     * tag 31 is on the blue alliance wall.
     */
    @Test
    void aBlueWallTagIsAtTheBlueEndOfX() {
        Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
        double blueWallX = FieldFrame.CURRENT == CENTER ? field.getFieldLength() / 2.0 : 0.0;
        assertEquals(blueWallX, field.getTagPose(31).orElseThrow().getX(), 0.5);
    }

    @Test
    void aMirroredFieldInTheCenterFrameFlipsXOnly() {
        AllianceFlipUtil.configure(LENGTH, WIDTH, AllianceFlipUtil.Symmetry.MIRRORED);
        try {
            assertEquals(-7.0, AllianceFlipUtil.applyX(7.0, true, CENTER), 1e-9);
            assertEquals(2.0, AllianceFlipUtil.applyY(2.0, true, CENTER), 1e-9);
        } finally {
            AllianceFlipUtil.configure(16.541, 8.069, AllianceFlipUtil.Symmetry.ROTATIONAL);
        }
    }

    @Test
    void bothFramesAgreeOnWhatIsOnTheField() {
        for (double x = -1.05; x < LENGTH + 1.0; x += 0.5) {
            for (double y = -1.05; y < WIDTH + 1.0; y += 0.5) {
                assertEquals(
                        BLUE_CORNER.contains(x, y, LENGTH, WIDTH, 0.5),
                        CENTER.contains(toCenter(x, LENGTH), toCenter(y, WIDTH), LENGTH, WIDTH, 0.5),
                        x + ", " + y);
            }
        }
        assertTrue(CENTER.contains(-LENGTH / 2, WIDTH / 2, LENGTH, WIDTH, 0.0));
        assertFalse(BLUE_CORNER.contains(Double.NaN, 1.0, LENGTH, WIDTH, 0.5));
        assertFalse(CENTER.contains(0.0, Double.NaN, LENGTH, WIDTH, 0.5));
    }

    @Test
    void bothFramesFlipToTheSameSpot() {
        for (double x : new double[] {0.0, 1.2, 8.0, 15.9}) {
            assertEquals(
                    toCenter(BLUE_CORNER.opposite(x, LENGTH), LENGTH),
                    CENTER.opposite(toCenter(x, LENGTH), LENGTH),
                    1e-9);
        }
    }

    @Test
    void allianceFlipUsesTheFrameItIsGiven() {
        AllianceFlipUtil.configure(LENGTH, WIDTH, AllianceFlipUtil.Symmetry.ROTATIONAL);
        try {
            assertEquals(15.0, AllianceFlipUtil.applyX(1.0, true, BLUE_CORNER), 1e-9);
            assertEquals(6.0, AllianceFlipUtil.applyY(2.0, true, BLUE_CORNER), 1e-9);
            assertEquals(-7.0, AllianceFlipUtil.applyX(7.0, true, CENTER), 1e-9);
            assertEquals(-2.0, AllianceFlipUtil.applyY(2.0, true, CENTER), 1e-9);
            assertEquals(7.0, AllianceFlipUtil.applyX(7.0, false, CENTER), 1e-9);
        } finally {
            AllianceFlipUtil.configure(16.541, 8.069, AllianceFlipUtil.Symmetry.ROTATIONAL);
        }
    }

    /** WPILib's coordinate page: in the new frame a blue robot facing the red wall reads 180. */
    @Test
    void awayFromTheDrivers() {
        assertEquals(Rotation2d.ZERO, BLUE_CORNER.awayFromDrivers(Alliance.BLUE));
        assertEquals(Rotation2d.PI, BLUE_CORNER.awayFromDrivers(Alliance.RED));
        assertEquals(Rotation2d.PI, CENTER.awayFromDrivers(Alliance.BLUE));
        assertEquals(Rotation2d.ZERO, CENTER.awayFromDrivers(Alliance.RED));
    }
}
