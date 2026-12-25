// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

/** Where the robot's heading on the field comes from. The gyro only carries it on from there. */
public enum HeadingSource {
    /** Assumed: where the robot should stand. Nothing has measured it. */
    GUESS,
    /** Views of two or more tags. */
    CAMERAS,
    /** The driver's button. */
    DRIVER,
    /** The driver's button, and views of two or more tags agreed with it since. */
    DRIVER_CONFIRMED,
    /** An auto set it to its start while it ran. */
    AUTO;

    /** Whether the cameras have seen that the heading was right. */
    public boolean isSeen() {
        return this == CAMERAS || this == DRIVER_CONFIRMED;
    }

    /** Whether the driver set it, so that no camera may turn it. */
    public boolean isDrivers() {
        return this == DRIVER || this == DRIVER_CONFIRMED;
    }
}
