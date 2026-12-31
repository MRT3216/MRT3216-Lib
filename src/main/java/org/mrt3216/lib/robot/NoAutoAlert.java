// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.util.Alert;

/**
 * Warns, while the robot is disabled, that the auto chooser is on "None". It only warns: "None" can
 * still be chosen on purpose, and then the robot stands still in auto as before.
 */
public final class NoAutoAlert {
    private static LoggedNetworkChooser<Command> chooser;
    private static Command none;

    private static final Alert atPractice =
            new Alert("Auto/NoneChosen", "No auto is chosen.", Alert.Level.MEDIUM);
    private static final Alert onField =
            new Alert(
                    "Auto/NoneChosenOnField",
                    "No auto is chosen: the robot will stand still in auto. Pick one on the dashboard.",
                    Alert.Level.HIGH);

    private NoAutoAlert() {}

    /**
     * Watches this chooser. Puts our own command behind its "None" entry, which is how a chosen "None"
     * is told from an auto. {@code AutoSetup.buildAutoChooser} calls this.
     */
    public static void watch(LoggedNetworkChooser<Command> autoChooser) {
        chooser = autoChooser;
        none = Commands.none().withName("None");
        chooser.add("None", none);
    }

    /** Called every loop by {@link MrtRobot}. */
    static void update(boolean enabled, boolean fmsAttached) {
        boolean noAuto = !enabled && chooser != null && chooser.get() == none;
        atPractice.set(noAuto && !fmsAttached);
        onField.set(noAuto && fmsAttached);
    }
}
