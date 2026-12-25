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
     * <p>It is cancelled as soon as auto is no longer enabled, also when it may run while disabled, and when
     * the alliance changes. That stops only this command: one that it schedules by itself goes on.
     *
     * <p>Only {@link MrtRobot} starts it. One that something else started before auto is cancelled and
     * started again. From the start of auto until teleop the scheduler refuses it from anyone else, for
     * which it gets one more requirement. That is about this object: another one that does the same is not
     * recognized, so don't schedule those yourself. Code that cancels the running auto and schedules it again at
     * once makes it begin a second time, which can set the position, but it stops before it does more.
     *
     * @return the auto command, or null for none
     */
    Command getAutonomousCommand();

    /**
     * Whether an auto that was cut off on a field starts over when auto is enabled again in the same
     * match. False (the default): the robot stands still until teleop and keeps its position and
     * heading. An auto that starts over usually sets both back to the starting line, where the robot no
     * longer is. Off a field an auto always starts over.
     */
    default boolean repeatsAutoInMatch() {
        return false;
    }
}
