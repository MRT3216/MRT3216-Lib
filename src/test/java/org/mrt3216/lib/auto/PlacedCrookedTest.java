// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.HeadingSource;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** What an auto that sets the pose to its start does to a robot that stands turned, and what the light says. */
class PlacedCrookedTest extends PlacedRobot {
    /** PathPlanner makes a new "None" for each chooser. */
    @Test
    void theNoneOfEveryChooserIsNoAuto() {
        List<Command> nones = new ArrayList<>();
        for (int i = 0; i < 2; i++) {
            nones.add(AutoSetup.buildAutoChooser("none-" + i).get());
        }
        assertNotSame(nones.get(0), nones.get(1));
        for (Command none : nones) {
            assertFalse(AutoSetup.isAuto(none));
        }
        assertFalse(AutoSetup.isAuto(null));
        assertTrue(AutoSetup.isAuto(Commands.none()));
    }

    /** Such an auto keeps the whole error, and so does teleop. The light has to say so before. */
    @Test
    void anAutoThatSetsThePoseGoesTheWrongWayAndTheLightWarned() {
        for (boolean red : new boolean[] {false, true}) {
            for (double degrees : new double[] {0.0, 4.0, -4.0, 6.5, -6.5, 90.0, -90.0, 180.0}) {
                boot(red);
                place(offStart(0.0, 0.0, degrees));
                uncover(true);
                loops(150);
                String message = (red ? "red " : "blue ") + degrees;
                assertNear(truth(), drive.getPose(), 0.06, "the cameras found it, " + message);
                assertEquals(
                        Math.abs(degrees) < 5.0
                                ? new StartLight(StartLight.Color.GREEN, "READY")
                                : new StartLight(StartLight.Color.RED, "TURN TO START"),
                        startPosition.light(),
                        message);
                uncover(false); // so that nothing but the heading decides where it ends
                enableAuto();
                loops(300);
                Rotation2d off = Rotation2d.fromDegrees(degrees);
                Translation2d path = END.getTranslation().minus(START.getTranslation());
                Pose2d wrong =
                        new Pose2d(
                                START.getTranslation().plus(path.rotateBy(off)), END.getRotation().plus(off));
                assertNear(ours(wrong), truth(), 0.06, "off by the whole angle, " + message);
                disable();
                uncover(true);
                loops(150);
                double error = truth().getRotation().minus(drive.getRotation()).getDegrees();
                HeadingSource source = degrees == 0.0 ? HeadingSource.CAMERAS : HeadingSource.AUTO;
                assertEquals(source, drive.headingSource(), message);
                assertEquals(0.0, Math.IEEEremainder(error - degrees, 360.0), 1.0, "and in teleop, " + message);
            }
        }
    }
}
