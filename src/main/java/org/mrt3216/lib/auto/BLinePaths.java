// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import bline.path.Path;
import bline.path.Path.PathElement;
import bline.path.Path.RotationTarget;
import bline.path.Path.TranslationTarget;
import bline.path.Path.Waypoint;
import java.io.File;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.FieldFrame;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Loads BLine path files into WPILib's field frame.
 *
 * <p>The BLine editor (2027.0.0-beta.3) draws with the origin in the blue corner, but WPILib 2027
 * beta puts it at the center of the field with X toward the blue wall. The files stay as the editor
 * saves them, so they still open in the right place there, and this class turns them while loading.
 * <b>Always load through here</b>: {@code new Path("name")} would start the robot in the wrong spot.
 *
 * <p>When a BLine release draws in the center frame, save every path again with it and remove this
 * conversion in the same change.
 */
public final class BLinePaths {
    private BLinePaths() {}

    /**
     * Loads {@code deploy/autos/paths/<name>.json}. Call {@link AllianceFlipUtil#configure} first: it
     * holds the field size.
     */
    public static Path load(String name) {
        return toFieldFrame(new Path(name));
    }

    /** Same as {@link #load(String)}, from another autos folder (unit tests). */
    public static Path load(File autosDir, String name) {
        return toFieldFrame(new Path(autosDir, name));
    }

    /** Changes a path from blue-corner to WPILib's coordinates, in place. Call once per path. */
    static Path toFieldFrame(Path path) {
        if (FieldFrame.CURRENT == FieldFrame.BLUE_CORNER) {
            return path;
        }
        for (int i = 0; i < path.getPathElements().size(); i++) {
            PathElement element = path.getElement(i);
            if (element instanceof Waypoint waypoint) {
                path.setElement(
                        i, new Waypoint(turn(waypoint.translationTarget()), turn(waypoint.rotationTarget())));
            } else if (element instanceof TranslationTarget target) {
                path.setElement(i, turn(target));
            } else if (element instanceof RotationTarget target) {
                path.setElement(i, turn(target));
            }
        }
        return path;
    }

    private static TranslationTarget turn(TranslationTarget target) {
        Translation2d corner = target.translation();
        return new TranslationTarget(
                new Translation2d(
                        AllianceFlipUtil.fieldLengthMeters() / 2.0 - corner.getX(),
                        AllianceFlipUtil.fieldWidthMeters() / 2.0 - corner.getY()),
                target.intermediateHandoffRadiusMeters(),
                target.handoffMode());
    }

    private static RotationTarget turn(RotationTarget target) {
        return new RotationTarget(
                target.rotation().plus(Rotation2d.PI), target.t_ratio(), target.profiledRotation());
    }
}
