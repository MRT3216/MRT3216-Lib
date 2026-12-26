// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** The tag map gate passes on what the drive answers when vision asks to turn the heading. */
class HeadingGateTest {
    private static final class Drive implements VisionConsumer, VisionConsumer.HeadingControl {
        boolean turns = true;
        double askedDeg = 0.0;

        @Override
        public void addVisionMeasurement(
                Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

        @Override
        public Rotation2d getRotation() {
            return Rotation2d.ZERO;
        }

        @Override
        public Optional<HeadingControl> headingControl() {
            return Optional.of(this);
        }

        @Override
        public boolean turnHeading(Rotation2d by) {
            askedDeg = by.getDegrees();
            return turns;
        }

        @Override
        public boolean mayTurnHeading() {
            return true;
        }

        @Override
        public int headingSetCount() {
            return 5;
        }

        @Override
        public int headingSetByDriverCount() {
            return 3;
        }
    }

    /** Vision asks again only when it hears that the heading was not turned. */
    @Test
    void theAnswerOfTheDriveComesThrough() {
        Drive drive = new Drive();
        var control = TagMap.gate(drive, () -> false).headingControl().orElseThrow();
        assertTrue(control.turnHeading(Rotation2d.fromDegrees(12.0)));
        assertEquals(12.0, drive.askedDeg, 1e-9);
        drive.turns = false;
        assertFalse(control.turnHeading(Rotation2d.fromDegrees(-7.0)), "the drive refused");
        assertEquals(-7.0, drive.askedDeg, 1e-9);
    }

    @Test
    void theCountsOfTheDriveComeThrough() {
        var control = TagMap.gate(new Drive(), () -> false).headingControl().orElseThrow();
        assertEquals(5, control.headingSetCount());
        assertEquals(3, control.headingSetByDriverCount());
    }
}
