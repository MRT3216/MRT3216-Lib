// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import java.util.Locale;
import java.util.Optional;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.FieldFrame;
import org.mrt3216.lib.vision.HeadingSource;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;

/**
 * Tells the drive team before a match whether auto can start from where the robot stands.
 *
 * @param color green: ready. Yellow: nothing is known to be wrong, but nobody has checked. Red: fix it
 * @param message why, in a few words
 */
record StartLight(Color color, String message) {
    /** Farthest the robot may stand from the start of its auto, meters. */
    static final double MAX_FROM_START_METERS = 1.0;

    /**
     * Farthest the robot may be turned from the start of its auto. An auto that sets the pose to its start
     * keeps the whole error, and so does teleop: 5 degrees are 9 cm to the side for each meter driven.
     */
    static final double MAX_TURNED_DEG = 5.0;

    /** Said when nothing says where the robot is, not even that someone just put it at its start. */
    static final String NOT_KNOWN = "POSITION NOT KNOWN";

    enum Color {
        GREEN,
        YELLOW,
        RED
    }

    /**
     * What is known while the robot is disabled.
     *
     * @param alliance our alliance, or empty while it is not known
     * @param onField whether the field is connected
     * @param autoChosen whether an auto is chosen
     * @param start where that auto starts for our alliance, if it has such a place
     * @param source where the heading comes from
     * @param seen where the cameras see the robot now, if they do
     * @param camerasDisagree whether two cameras say different headings
     * @param autoRan whether an auto was cut off and nobody has driven since: {@code seen} is then where that
     *     left the robot, and the next auto goes by it
     * @param restarted whether the code started while the robot was enabled, and nobody has driven since
     * @param turnsItself whether the auto begins where the robot stands, also when that is turned
     * @param camerasContradictHeading whether the cameras say another heading and may not change ours
     */
    record Known(
            Optional<Alliance> alliance,
            boolean onField,
            boolean autoChosen,
            Optional<Pose2d> start,
            HeadingSource source,
            Optional<Pose2d> seen,
            boolean camerasDisagree,
            boolean autoRan,
            boolean restarted,
            boolean turnsItself,
            boolean camerasContradictHeading) {}

    static StartLight of(Known known) {
        if (known.alliance().isEmpty()) {
            return new StartLight(Color.RED, "NO ALLIANCE");
        }
        boolean checked =
                (known.source() == HeadingSource.CAMERAS || known.autoRan()) && known.seen().isPresent();
        if (checked && atOtherEnd(known.seen().get(), known.alliance().get())) {
            return new StartLight(Color.RED, "NOT AT THE " + known.alliance().get().name() + " END");
        }
        if (known.camerasContradictHeading()) {
            // Ours stays, and teleop would drive by it too.
            return new StartLight(Color.RED, "CHECK HEADING");
        }
        if (!known.autoChosen()) {
            // In practice that is often on purpose.
            return new StartLight(known.onField() ? Color.RED : Color.YELLOW, "NO AUTO CHOSEN");
        }
        if (checked
                && known.start().isPresent()
                && isTooFar(known.seen().get(), known.start().get())) {
            return new StartLight(Color.RED, tooFar(known.seen().get(), known.start().get()));
        }
        if (known.restarted() && !checked && known.start().isPresent()) {
            return new StartLight(Color.RED, NOT_KNOWN);
        }
        if (known.camerasDisagree()) {
            return new StartLight(Color.YELLOW, "CAMERAS DISAGREE");
        }
        if (!checked) {
            return new StartLight(Color.YELLOW, "NO TAG SEEN");
        }
        if (known.start().isEmpty()) {
            return new StartLight(Color.YELLOW, "START NOT KNOWN");
        }
        double turnedDeg =
                known.seen().get().getRotation().minus(known.start().get().getRotation()).getDegrees();
        if (!known.turnsItself() && !(Math.abs(turnedDeg) <= MAX_TURNED_DEG)) {
            return new StartLight(Color.RED, "TURN TO START");
        }
        return new StartLight(Color.GREEN, "READY");
    }

    static boolean isTooFar(Pose2d robot, Pose2d start) {
        // Written so that a distance that is not a real number is too far.
        return !(robot.getTranslation().getDistance(start.getTranslation()) <= MAX_FROM_START_METERS);
    }

    static String tooFar(Pose2d robot, Pose2d start) {
        double meters = robot.getTranslation().getDistance(start.getTranslation());
        return String.format(Locale.ROOT, "%.1f M FROM START", meters);
    }

    private static boolean atOtherEnd(Pose2d seen, Alliance alliance) {
        // Our own half is the half with our drivers' wall.
        Pose2d mirrored = AllianceFlipUtil.apply(seen, true);
        double fromBlueWall =
                FieldFrame.CURRENT.awayFromDrivers(Alliance.BLUE).getCos() * (seen.getX() - mirrored.getX());
        return alliance == Alliance.BLUE ? fromBlueWall > 0.0 : fromBlueWall < 0.0;
    }
}
