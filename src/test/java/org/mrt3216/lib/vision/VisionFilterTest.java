// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.PoseObservation;
import org.mrt3216.lib.vision.VisionIO.PoseObservationType;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

class VisionFilterTest {
    private static final double LENGTH = 16.5;
    private static final double WIDTH = 8.0;
    private final VisionFilter filter = VisionFilter.defaults();

    private static PoseObservation obs(double x, double y, double z, double ambiguity, int tags) {
        return new PoseObservation(
                1.0, new Pose3d(x, y, z, Rotation3d.ZERO), ambiguity, tags, 2.0, PoseObservationType.PHOTONVISION);
    }

    @Test
    void acceptsGoodMultiTagPose() {
        assertTrue(filter.accept(obs(3.0, 4.0, 0.0, 0.9, 2), LENGTH, WIDTH));
    }

    @Test
    void rejectsAmbiguousSingleTag() {
        assertFalse(filter.accept(obs(3.0, 4.0, 0.0, 0.5, 1), LENGTH, WIDTH));
        assertTrue(filter.accept(obs(3.0, 4.0, 0.0, 0.1, 1), LENGTH, WIDTH));
    }

    @Test
    void rejectsOffFieldAndFlyingPoses() {
        assertFalse(filter.accept(obs(-0.1, 4.0, 0.0, 0.0, 2), LENGTH, WIDTH));
        assertFalse(filter.accept(obs(3.0, 8.5, 0.0, 0.0, 2), LENGTH, WIDTH));
        assertFalse(filter.accept(obs(3.0, 4.0, 1.0, 0.0, 2), LENGTH, WIDTH));
        assertFalse(filter.accept(obs(3.0, 4.0, 0.0, 0.0, 0), LENGTH, WIDTH));
    }

    @Test
    void trustFallsWithDistanceAndRisesWithTags() {
        PoseObservation oneTag = obs(3.0, 4.0, 0.0, 0.0, 1); // distance 2 m
        double[] one = filter.stdDevs(oneTag, 1.0);
        assertEquals(0.02 * 4.0, one[0], 1e-9);
        assertEquals(0.06 * 4.0, one[2], 1e-9);

        double[] two = filter.stdDevs(obs(3.0, 4.0, 0.0, 0.0, 2), 1.0);
        assertEquals(one[0] / 2.0, two[0], 1e-9);

        double[] distrusted = filter.stdDevs(oneTag, 3.0);
        assertEquals(one[0] * 3.0, distrusted[0], 1e-9);
    }
}
