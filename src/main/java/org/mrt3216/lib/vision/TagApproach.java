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

    /** Touching a tag counts as hitting it, also when rounding says it just misses. */
    private static final double CONTACT_METERS = 1e-6;

    /** This close to half a turn, the robot may turn either way. */
    private static final double HALF_TURN_TOLERANCE_RADIANS = Math.toRadians(10.0);

    private TagApproach() {}

    /**
     * The pose {@code approachDistanceMeters} in front of the nearest tag that faces the robot,
     * facing it. Tags the robot is behind are skipped: the spot in front of them is on the other side
     * of the field element, and the drive there is a straight line. There is no target either when that
     * line to the chosen tag runs over a tag the robot is behind, or when a corner can swing over one while
     * the robot turns to its new heading. Field elements without a tag are not known here, and neither is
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
        for (FieldTag tag : field.getTags()) {
            if (!facesRobot(tag, robot)
                    && inTheWay(
                            tag.getPose().toPose2d().getTranslation(),
                            robot,
                            target,
                            robotLengthMeters,
                            robotWidthMeters)) {
                return Optional.empty();
            }
        }
        return Optional.of(target);
    }

    /** True when a robot that drives straight to {@code target} can touch {@code point}. */
    private static boolean inTheWay(
            Translation2d point,
            Pose2d robot,
            Pose2d target,
            double robotLengthMeters,
            double robotWidthMeters) {
        double halfLength = robotLengthMeters / 2.0;
        double halfWidth = robotWidthMeters / 2.0;
        Translation2d path = target.getTranslation().minus(robot.getTranslation());
        Translation2d fromStart = point.minus(robot.getTranslation());
        // Its outline, driven the whole way with the heading it starts with, and with the one it ends with.
        for (Rotation2d heading : new Rotation2d[] {robot.getRotation(), target.getRotation()}) {
            if (outlinePasses(
                    fromStart.rotateBy(heading.unaryMinus()),
                    path.rotateBy(heading.unaryMinus()),
                    halfLength,
                    halfWidth)) {
                return true;
            }
        }
        // It may turn at any time, also before it moves or once it is there: a corner swings past what is
        // between the two headings.
        if (cornerSwingsOver(
                fromStart, path, robot.getRotation(), target.getRotation(), halfLength, halfWidth)) {
            return true;
        }
        // Well on the way it can have any heading, so beside the path a corner always counts.
        double lengthSquared = path.getSquaredNorm();
        double along = lengthSquared > 0.0 ? fromStart.dot(path) / lengthSquared : 0.0;
        double reach =
                along > 0.0 && along < 1.0
                        ? Math.hypot(halfLength, halfWidth)
                        : Math.min(halfLength, halfWidth);
        return fromStart.getDistance(path.times(Math.clamp(along, 0.0, 1.0))) <= reach + CONTACT_METERS;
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
            {point.getX(), path.getX(), halfLength + CONTACT_METERS},
            {point.getY(), path.getY(), halfWidth + CONTACT_METERS}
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

    /**
     * True when a corner can touch {@code point} while the robot turns the short way from one heading to the
     * other, wherever along {@code path} it does that. Only a corner has to be looked at: between two
     * corners the outline is closer to the center, so what it reaches there it also reaches at the first or
     * the last heading.
     */
    private static boolean cornerSwingsOver(
            Translation2d point,
            Translation2d path,
            Rotation2d from,
            Rotation2d to,
            double halfLength,
            double halfWidth) {
        // The part of the path on which the point is no farther from the center than a corner.
        double radius = Math.hypot(halfLength, halfWidth) + CONTACT_METERS;
        double length = path.getNorm();
        double along = length > 0.0 ? point.dot(path) / length : 0.0;
        double beside = Math.sqrt(Math.max(0.0, point.getSquaredNorm() - along * along));
        if (beside > radius) {
            return false;
        }
        double halfChord = Math.sqrt(radius * radius - beside * beside);
        double first = Math.max(0.0, along - halfChord);
        double last = Math.min(length, along + halfChord);
        if (first > last) {
            return false;
        }
        Translation2d step = length > 0.0 ? path.div(length) : Translation2d.ZERO;
        Translation2d seenFirst = point.minus(step.times(first));
        Translation2d seenLast = point.minus(step.times(last));
        if (seenFirst.getNorm() < CONTACT_METERS || seenLast.getNorm() < CONTACT_METERS) {
            return true; // under the center
        }
        // The directions in which the center sees the point there, and those a corner swings through.
        double seenFrom = Math.atan2(seenFirst.getY(), seenFirst.getX());
        double seenTurn = MathUtil.angleModulus(Math.atan2(seenLast.getY(), seenLast.getX()) - seenFrom);
        double turn = MathUtil.angleModulus(to.getRadians() - from.getRadians());
        if (Math.abs(turn) > Math.PI - HALF_TURN_TOLERANCE_RADIANS) {
            return true; // about half a turn can go either way round
        }
        double halfOfBoth = (Math.abs(seenTurn) + Math.abs(turn)) / 2.0 + CONTACT_METERS;
        for (double x : new double[] {-halfLength, halfLength}) {
            for (double y : new double[] {-halfWidth, halfWidth}) {
                double cornerMiddle = Math.atan2(y, x) + from.getRadians() + turn / 2.0;
                double apart = MathUtil.angleModulus(seenFrom + seenTurn / 2.0 - cornerMiddle);
                if (Math.abs(apart) <= halfOfBoth) {
                    return true;
                }
            }
        }
        return false;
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
