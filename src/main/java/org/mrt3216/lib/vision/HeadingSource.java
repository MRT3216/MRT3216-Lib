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
    /** An auto set it to its start while it ran. */
    AUTO
}
