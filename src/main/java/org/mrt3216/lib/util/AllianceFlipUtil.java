// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import com.pathplanner.lib.util.FlippingUtil;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Converts blue-alliance field coordinates to the current alliance.
 *
 * <p>Write every field position for the blue alliance, then wrap it in {@code apply(...)}. Call
 * {@link #configure} once at startup with the season's field size and symmetry.
 */
public final class AllianceFlipUtil {
    /** How the red half of the field relates to the blue half. */
    public enum Symmetry {
        /** Red is blue rotated 180 degrees about the field center (2022, 2025, 2026). */
        ROTATIONAL,
        /** Red is blue mirrored across the center line (2023-2024). */
        MIRRORED
    }

    private static double fieldLengthMeters = 16.541;
    private static double fieldWidthMeters = 8.069;
    private static Symmetry symmetry = Symmetry.ROTATIONAL;

    private AllianceFlipUtil() {}

    /**
     * Sets the field size and symmetry for this season.
     *
     * <p>PathPlanner flips paths and autos with its own copy of these, which starts at the 2026 field.
     * This sets that copy too, so a red auto starts where {@code apply(...)} says. Its map for
     * pathfinding is a file of each robot ({@code deploy/pathplanner/navgrid.json}) and does not change
     * with this.
     */
    public static void configure(double lengthMeters, double widthMeters, Symmetry fieldSymmetry) {
        fieldLengthMeters = lengthMeters;
        fieldWidthMeters = widthMeters;
        symmetry = fieldSymmetry;
        FlippingUtil.fieldSizeX = lengthMeters;
        FlippingUtil.fieldSizeY = widthMeters;
        FlippingUtil.symmetryType =
                fieldSymmetry == Symmetry.MIRRORED
                        ? FlippingUtil.FieldSymmetry.kMirrored
                        : FlippingUtil.FieldSymmetry.kRotational;
    }

    /** True when the robot is on the red alliance (read from logged DS data, so replay-safe). */
    public static boolean shouldFlip() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }

    /**
     * The field heading of a robot facing away from our own drivers. Use it to reset the heading;
     * {@code apply(Rotation2d.ZERO)} says the same only while X points away from the blue wall.
     */
    public static Rotation2d awayFromDrivers() {
        return FieldFrame.CURRENT.awayFromDrivers(shouldFlip() ? Alliance.RED : Alliance.BLUE);
    }

    public static double applyX(double x) {
        return applyX(x, shouldFlip());
    }

    public static double applyY(double y) {
        return applyY(y, shouldFlip());
    }

    public static Translation2d apply(Translation2d translation) {
        return apply(translation, shouldFlip());
    }

    public static Rotation2d apply(Rotation2d rotation) {
        return apply(rotation, shouldFlip());
    }

    public static Pose2d apply(Pose2d pose) {
        return apply(pose, shouldFlip());
    }

    public static Translation3d apply(Translation3d translation) {
        boolean flip = shouldFlip();
        return new Translation3d(
                applyX(translation.getX(), flip), applyY(translation.getY(), flip), translation.getZ());
    }

    public static Pose3d apply(Pose3d pose) {
        boolean flip = shouldFlip();
        Rotation3d rotation = pose.getRotation();
        if (flip) {
            rotation =
                    symmetry == Symmetry.ROTATIONAL
                            ? rotation.rotateBy(new Rotation3d(0.0, 0.0, Math.PI))
                            : new Rotation3d(-rotation.getX(), rotation.getY(), Math.PI - rotation.getZ());
        }
        return new Pose3d(
                new Translation3d(
                        applyX(pose.getX(), flip), applyY(pose.getY(), flip), pose.getZ()),
                rotation);
    }

    // Explicit-flag versions: pure functions, used by tests and by code that already knows the
    // alliance.

    public static double applyX(double x, boolean flip) {
        return applyX(x, flip, FieldFrame.CURRENT);
    }

    public static double applyY(double y, boolean flip) {
        return applyY(y, flip, FieldFrame.CURRENT);
    }

    static double applyX(double x, boolean flip, FieldFrame frame) {
        return flip ? frame.opposite(x, fieldLengthMeters) : x;
    }

    static double applyY(double y, boolean flip, FieldFrame frame) {
        return flip && symmetry == Symmetry.ROTATIONAL ? frame.opposite(y, fieldWidthMeters) : y;
    }

    public static Translation2d apply(Translation2d translation, boolean flip) {
        return new Translation2d(applyX(translation.getX(), flip), applyY(translation.getY(), flip));
    }

    public static Rotation2d apply(Rotation2d rotation, boolean flip) {
        if (!flip) {
            return rotation;
        }
        return symmetry == Symmetry.ROTATIONAL
                ? rotation.rotateBy(Rotation2d.PI)
                : new Rotation2d(-rotation.getCos(), rotation.getSin());
    }

    public static Pose2d apply(Pose2d pose, boolean flip) {
        return flip ? new Pose2d(apply(pose.getTranslation(), true), apply(pose.getRotation(), true)) : pose;
    }
}
