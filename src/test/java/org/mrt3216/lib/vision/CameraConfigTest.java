// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.CameraConfig.Role;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/** {@link CameraConfig}: a copy changes the one thing it is named for and nothing else. */
class CameraConfigTest {
    private static final Transform3d MOUNT =
            new Transform3d(new Translation3d(0.3, 0.1, 0.4), Rotation3d.ZERO);

    /** Nothing in it is a default, so anything a copy loses shows. */
    private static final CameraConfig CUSTOM =
            new CameraConfig("custom", MOUNT, 2.0, Role.BOTH, true, 5.0, true);

    @Test
    void eachCopyChangesOnlyWhatItIsNamedFor() {
        assertEquals(
                new CameraConfig("custom", MOUNT, 3.0, Role.BOTH, true, 5.0, true),
                CUSTOM.withStdDevFactor(3.0));
        assertEquals(
                new CameraConfig("custom", MOUNT, 2.0, Role.BOTH, true, 5.0, false),
                CUSTOM.withLogOnly(false));
        assertEquals(
                new CameraConfig("custom", MOUNT, 2.0, Role.BOTH, false, 5.0, true),
                CUSTOM.withAllowConstrained(false));
        assertEquals(
                new CameraConfig("custom", MOUNT, 2.0, Role.BOTH, true, 6.0, true),
                CUSTOM.withMaxSingleTagDistance(6.0));
        assertEquals(
                new CameraConfig("custom", MOUNT, 2.0, Role.POSE, true, 5.0, true),
                CUSTOM.withRole(Role.POSE));
    }

    @Test
    void theShortFormIsAFusedPoseCameraWithNoExtraTrust() {
        CameraConfig camera = new CameraConfig("short", MOUNT);
        assertEquals(MOUNT, camera.robotToCamera());
        assertEquals(1.0, camera.stdDevFactor());
        assertEquals(Role.POSE, camera.role());
        assertFalse(camera.allowConstrained(), "precision mode must be asked for");
        assertEquals(3.5, camera.maxSingleTagDistanceMeters());
        assertFalse(camera.logOnly());
    }

    @Test
    void onlyAnObjectCameraIsLeftOutOfPose() {
        assertTrue(CUSTOM.withRole(Role.POSE).usedForPose());
        assertTrue(CUSTOM.withRole(Role.BOTH).usedForPose());
        assertFalse(CUSTOM.withRole(Role.OBJECT).usedForPose());
    }
}
