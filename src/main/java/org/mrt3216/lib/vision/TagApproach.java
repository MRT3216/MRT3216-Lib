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
    /** Closer than this to the plane of a tag's face counts as level with it (math roundoff). */
    private static final double FACE_PLANE_TOLERANCE_METERS = 1e-6;

    private TagApproach() {}

    /**
     * The pose {@code approachDistanceMeters} in front of the nearest tag that faces the robot,
     * facing it. Tags the robot is behind are skipped: the spot in front of them is on the other side
     * of the field element, and the drive there is a straight line. There is no target either when that
     * line to the chosen tag runs over a tag the robot is behind. Field elements without a tag are not
     * known here, and neither is how far an element reaches around its tag.
     *
     * <p>It trusts {@code robot}: check that a camera has confirmed the position lately before calling.
     *
     * @param field the field layout
     * @param robot the robot's current pose
     * @param maxTagDistanceMeters ignore tags further than this from the robot
     * @param approachDistanceMeters how far in front of the tag to stop
     * @param robotLengthMeters robot length with bumpers (front to back)
     * @param robotWidthMeters robot width with bumpers (side to side)
     * @return the pose, or empty when no tag facing the robot is within range, a tag it is behind is in
     *     the way, or any corner of the robot would be outside the field at the target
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
            if (!facesRobot(tag, robot)) {
                continue;
            }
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
        // The nearest the robot's edge gets to its center, so a tag closer than this is hit at any heading.
        double reach = Math.min(robotLengthMeters, robotWidthMeters) / 2.0;
        for (FieldTag tag : field.getTags()) {
            if (!facesRobot(tag, robot)
                    && distanceToPath(
                                    tag.getPose().toPose2d().getTranslation(),
                                    robot.getTranslation(),
                                    target.getTranslation())
                            < reach) {
                return Optional.empty();
            }
        }
        return Optional.of(target);
    }

    /** How near a point is to the straight line between two others, meters. */
    private static double distanceToPath(Translation2d point, Translation2d from, Translation2d to) {
        Translation2d path = to.minus(from);
        double lengthSquared = path.getSquaredNorm();
        double along = lengthSquared > 0.0 ? point.minus(from).dot(path) / lengthSquared : 0.0;
        return point.getDistance(from.plus(path.times(Math.clamp(along, 0.0, 1.0))));
    }

    /** True when the robot's center is on the side the tag's face points to (the tag's +X side). */
    private static boolean facesRobot(FieldTag tag, Pose2d robot) {
        return robot.relativeTo(tag.getPose().toPose2d()).getX() > FACE_PLANE_TOLERANCE_METERS;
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
