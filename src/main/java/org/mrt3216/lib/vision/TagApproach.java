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
import org.wpilib.math.util.MathUtil;

/** Chooses the spot in front of the nearest AprilTag, once, for a drive-to-tag button. */
public final class TagApproach {
    /** Closer than this to the plane of a tag's face counts as level with it (math roundoff). */
    private static final double FACE_PLANE_TOLERANCE_METERS = 1e-6;

    /** Turning is checked at headings this far apart. */
    private static final double HEADING_STEP_RADIANS = Math.toRadians(0.5);

    /** Touching a tag counts as hitting it, also when rounding says it just misses. */
    private static final double CONTACT_METERS = 1e-6;

    /** This close to half a turn, the robot may turn either way. */
    private static final double HALF_TURN_TOLERANCE_RADIANS = Math.toRadians(10.0);

    private TagApproach() {}

    /**
     * The pose {@code approachDistanceMeters} in front of the nearest tag that faces the robot,
     * facing it. Tags the robot is behind are skipped: the spot in front of them is on the other side
     * of the field element, and the drive there is a straight line. There is no target either when, on that
     * line to the chosen tag, the robot can run over a tag it is behind while it turns to its new heading, or
     * over one that faces it with the heading it arrives with.
     * Field elements without a tag are not known here, and neither is
     * how far an element reaches around its tag.
     *
     * <p>It trusts {@code robot}: check that a camera has confirmed the position lately before calling.
     *
     * @param field the field layout
     * @param robot the robot's current pose
     * @param maxTagDistanceMeters ignore tags further than this from the robot
     * @param approachDistanceMeters how far in front of the tag to stop
     * @param robotLengthMeters robot length with bumpers (front to back)
     * @param robotWidthMeters robot width with bumpers (side to side)
     * @return the pose, or empty when no tag facing the robot is within range, another tag is in the way,
     *     or any corner of the robot would be outside the field at the target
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
        double halfLength = robotLengthMeters / 2.0;
        double halfWidth = robotWidthMeters / 2.0;
        Translation2d path = target.getTranslation().minus(robot.getTranslation());
        Rotation2d toTarget = target.getRotation().unaryMinus();
        for (FieldTag tag : field.getTags()) {
            Translation2d at = tag.getPose().toPose2d().getTranslation();
            boolean hit;
            if (tag == nearest) {
                hit = false;
            } else if (facesRobot(tag, robot)) {
                // On a field element all the same. Only with the heading it arrives with, and touching is
                // fine: a neighbor on the chosen face is beside the robot, and its corners reach it.
                hit =
                        outlinePasses(
                                at.minus(robot.getTranslation()).rotateBy(toTarget),
                                path.rotateBy(toTarget),
                                halfLength - CONTACT_METERS,
                                halfWidth - CONTACT_METERS);
            } else {
                hit = inTheWay(at, robot, target, halfLength + CONTACT_METERS, halfWidth + CONTACT_METERS);
            }
            if (hit) {
                return Optional.empty();
            }
        }
        return Optional.of(target);
    }

    /**
     * True when a robot that drives straight to {@code target} can have {@code point} under it. It may turn
     * at any time, also before it moves or once it is there, but only the short way from the heading it
     * starts with to the one it ends with: its outline is driven the whole way with each of those headings.
     */
    private static boolean inTheWay(
            Translation2d point, Pose2d robot, Pose2d target, double halfLength, double halfWidth) {
        Translation2d path = target.getTranslation().minus(robot.getTranslation());
        Translation2d fromStart = point.minus(robot.getTranslation());
        double turn =
                MathUtil.angleModulus(
                        target.getRotation().getRadians() - robot.getRotation().getRadians());
        if (Math.abs(turn) > Math.PI - HALF_TURN_TOLERANCE_RADIANS) {
            turn = 2.0 * Math.PI; // about half a turn can go either way round
        }
        int steps = (int) Math.ceil(Math.abs(turn) / HEADING_STEP_RADIANS);
        // What a corner can reach between two of the headings looked at.
        double between = steps == 0 ? 0.0 : Math.hypot(halfLength, halfWidth) * Math.abs(turn) / steps / 2.0;
        for (int i = 0; i <= steps; i++) {
            Rotation2d heading =
                    robot.getRotation()
                            .plus(Rotation2d.fromRadians(steps == 0 ? 0.0 : turn * i / steps));
            if (outlinePasses(
                    fromStart.rotateBy(heading.unaryMinus()),
                    path.rotateBy(heading.unaryMinus()),
                    halfLength + between,
                    halfWidth + between)) {
                return true;
            }
        }
        return false;
    }

    /**
     * True when a box around the origin, moved along {@code path} without turning, touches {@code point}. The
     * box's sides are along the axes.
     */
    private static boolean outlinePasses(
            Translation2d point, Translation2d path, double halfLength, double halfWidth) {
        double first = 0.0; // the part of the path on which the point is within both pairs of sides
        double last = 1.0;
        double[][] axes = {
            {point.getX(), path.getX(), halfLength},
            {point.getY(), path.getY(), halfWidth}
        };
        for (double[] axis : axes) {
            double at = axis[0];
            double moved = axis[1];
            double half = axis[2];
            if (Math.abs(moved) < 1e-9) {
                if (Math.abs(at) > half) {
                    return false;
                }
                continue;
            }
            double one = (at - half) / moved;
            double other = (at + half) / moved;
            first = Math.max(first, Math.min(one, other));
            last = Math.min(last, Math.max(one, other));
        }
        return first <= last;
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
