// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;
import org.mrt3216.lib.util.FieldFrame;
import org.mrt3216.lib.util.GeometryUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

/** Chooses the spot in front of the nearest AprilTag, once, for a drive-to-tag button. */
public final class TagApproach {
    private TagApproach() {}

    /**
     * The pose {@code approachDistanceMeters} in front of the tag nearest to the robot, facing it.
     *
     * @param field the field layout
     * @param robot the robot's current pose
     * @param maxTagDistanceMeters ignore tags further than this from the robot
     * @param approachDistanceMeters how far in front of the tag to stop
     * @param robotLengthMeters robot length with bumpers (front to back)
     * @param robotWidthMeters robot width with bumpers (side to side)
     * @return the pose, or empty when no tag is within range or any corner of the robot would be
     *     outside the field at the target
     */
    public static Optional<Pose2d> poseInFrontOfNearestTag(
            Field field,
            Pose2d robot,
            double maxTagDistanceMeters,
            double approachDistanceMeters,
            double robotLengthMeters,
            double robotWidthMeters) {
        if (!(maxTagDistanceMeters >= 0.0)
                || !(approachDistanceMeters >= 0.0 && Double.isFinite(approachDistanceMeters))
                || !(robotLengthMeters > 0.0 && Double.isFinite(robotLengthMeters))
                || !(robotWidthMeters > 0.0 && Double.isFinite(robotWidthMeters))) {
            return Optional.empty(); // NaN, negative or non-finite settings never produce a target
        }
        FieldTag nearest = null;
        double nearestDistance = Double.POSITIVE_INFINITY;
        for (FieldTag tag : field.getTags()) {
            double distance =
                    tag.getPose().toPose2d().getTranslation().getDistance(robot.getTranslation());
            if (distance < nearestDistance) {
                nearestDistance = distance;
                nearest = tag;
            }
        }
        if (nearest == null || nearestDistance > maxTagDistanceMeters) {
            return Optional.empty();
        }
        Pose2d target = GeometryUtil.poseInFrontOfTag(nearest.getPose(), approachDistanceMeters, 0.0);
        if (!footprintInsideField(field, target, robotLengthMeters, robotWidthMeters)) {
            return Optional.empty();
        }
        return Optional.of(target);
    }

    /** True when all four bumper corners of a robot at {@code pose} are on the field. */
    public static boolean footprintInsideField(
            Field field, Pose2d pose, double robotLengthMeters, double robotWidthMeters) {
        double halfLength = robotLengthMeters / 2.0;
        double halfWidth = robotWidthMeters / 2.0;
        for (double x : new double[] {-halfLength, halfLength}) {
            for (double y : new double[] {-halfWidth, halfWidth}) {
                Translation2d corner =
                        pose.transformBy(new Transform2d(x, y, Rotation2d.ZERO)).getTranslation();
                if (!FieldFrame.CURRENT.contains(
                        corner.getX(),
                        corner.getY(),
                        field.getFieldLength(),
                        field.getFieldWidth(),
                        0.0)) {
                    return false;
                }
            }
        }
        return true;
    }

    /**
     * The drive-to-tag button command: picks the target once, when it starts, and drives to that fixed pose.
     * With no valid target it is a no-op that takes no subsystem, so the current drive command keeps
     * running. Bind it with {@code whileTrue}: releasing the button cancels the drive.
     *
     * @param chooseTarget called once per press
     * @param driveTo builds the drive command for the latched target
     */
    public static Command latchedApproach(
            Supplier<Optional<Pose2d>> chooseTarget, Function<Pose2d, Command> driveTo) {
        return Commands.deferredProxy(() -> chooseTarget.get().map(driveTo).orElseGet(Commands::none));
    }
}
