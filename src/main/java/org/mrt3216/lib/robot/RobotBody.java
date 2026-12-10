// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import org.wpilib.command2.Command;

/** What {@link MrtRobot} needs from a robot's container of subsystems, bindings and autos. */
public interface RobotBody {
    /** Called every loop after the command scheduler runs. */
    default void periodic() {}

    /**
     * The command to run in autonomous.
     *
     * @return the auto command, or null for none
     */
    Command getAutonomousCommand();
}
