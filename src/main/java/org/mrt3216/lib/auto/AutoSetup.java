// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import bline.commands.FollowPath;
import bline.field.FlippingUtil;
import bline.following.DriveType;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.FieldFrame;
import org.wpilib.math.controller.PIDController;

/**
 * One-call BLine setup for a {@link SwerveDrive}. BLine replaces PathPlanner, whose
 * official library only supports Commands v2.
 */
public final class AutoSetup {
    private AutoSetup() {}

    /**
     * Builds the path follower factory for this drive and sends BLine's signals to the log. Call
     * once, after {@link AllianceFlipUtil#configure}, then {@code paths.build(BLinePaths.load("name"))}
     * for each {@code deploy/autos/paths} file.
     *
     * @param translationKp distance left to go (m) to speed (m/s)
     * @param rotationKp heading error (rad) to turn rate (rad/s)
     * @param crossTrackKp distance off the line (m) to speed back toward it (m/s)
     */
    public static FollowPath.Builder configureBLine(
            SwerveDrive drive, double translationKp, double rotationKp, double crossTrackKp) {
        configureFlipping();
        FollowPath.setPoseLoggingConsumer(
                signal -> Logger.recordOutput(signal.getFirst(), signal.getSecond()));
        FollowPath.setTranslationListLoggingConsumer(
                signal -> Logger.recordOutput(signal.getFirst(), signal.getSecond()));
        FollowPath.setBooleanLoggingConsumer(
                signal -> Logger.recordOutput(signal.getFirst(), signal.getSecond()));
        FollowPath.setDoubleLoggingConsumer(
                signal -> Logger.recordOutput(signal.getFirst(), signal.getSecond()));
        return new FollowPath.Builder(
                        DriveType.SWERVE,
                        drive,
                        drive::getPose,
                        drive::setPose,
                        drive::getChassisVelocities,
                        drive::runVelocity,
                        new PIDController(translationKp, 0.0, 0.0),
                        new PIDController(rotationKp, 0.0, 0.0),
                        new PIDController(crossTrackKp, 0.0, 0.0))
                .withShouldFlip(AllianceFlipUtil::shouldFlip);
    }

    /** Makes BLine flip paths to the red side in WPILib's field frame. */
    static void configureFlipping() {
        // BLine flips a point p to (field size - p), which is right for a corner origin. With the origin
        // at the field center the same spot on the other side is -p, which is a field size of zero.
        boolean center = FieldFrame.CURRENT == FieldFrame.CENTER;
        FlippingUtil.fieldSizeX = center ? 0.0 : AllianceFlipUtil.fieldLengthMeters();
        FlippingUtil.fieldSizeY = center ? 0.0 : AllianceFlipUtil.fieldWidthMeters();
    }
}
