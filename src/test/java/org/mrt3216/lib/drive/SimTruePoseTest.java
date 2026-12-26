// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

class SimTruePoseTest {
    private static final double EPS = 1e-6;
    private static final SwerveDriveKinematics KINEMATICS =
            new SwerveDriveKinematics(
                    new Translation2d(0.3, 0.3),
                    new Translation2d(0.3, -0.3),
                    new Translation2d(-0.3, 0.3),
                    new Translation2d(-0.3, -0.3));

    private static SwerveModulePosition[] all(double distance, double angleDeg) {
        SwerveModulePosition[] p = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            p[i] = new SwerveModulePosition(distance, Rotation2d.fromDegrees(angleDeg));
        }
        return p;
    }

    /** Each module's travel for the robot spinning counterclockwise by {@code radians} in place. */
    private static SwerveModulePosition[] spun(double radians) {
        double d = 0.3 * Math.sqrt(2.0) * radians;
        return new SwerveModulePosition[] {
            new SwerveModulePosition(d, Rotation2d.fromDegrees(135)),
            new SwerveModulePosition(d, Rotation2d.fromDegrees(45)),
            new SwerveModulePosition(d, Rotation2d.fromDegrees(-135)),
            new SwerveModulePosition(d, Rotation2d.fromDegrees(-45))
        };
    }

    @Test
    void withoutSlipTheTruePoseFollowsTheWheels() {
        SimTruePose truth = new SimTruePose(KINEMATICS, all(0.0, 0.0), Pose2d.ZERO);
        truth.update(all(1.0, 0.0));
        assertEquals(1.0, truth.getPose().getX(), EPS);
        assertEquals(0.0, truth.getPose().getY(), EPS);
    }

    @Test
    void slipShortensTravelButNotHeading() {
        SimTruePose truth = new SimTruePose(KINEMATICS, all(0.0, 0.0), Pose2d.ZERO);
        truth.setSlipFraction(0.1);
        truth.update(all(2.0, 90.0)); // encoders say 2 m to the left
        assertEquals(0.0, truth.getPose().getX(), EPS);
        assertEquals(1.8, truth.getPose().getY(), EPS);

        SimTruePose spinner = new SimTruePose(KINEMATICS, spun(0.0), Pose2d.ZERO);
        spinner.setSlipFraction(0.1);
        spinner.update(spun(Math.PI / 2));
        assertEquals(Math.PI / 2, spinner.getPose().getRotation().getRadians(), EPS);
        assertEquals(0.0, spinner.getPose().getTranslation().getNorm(), EPS);
    }

    @Test
    void slipFractionIsClamped() {
        SimTruePose truth = new SimTruePose(KINEMATICS, all(0.0, 0.0), Pose2d.ZERO);
        truth.setSlipFraction(2.0);
        assertEquals(0.5, truth.getSlipFraction(), EPS);
        truth.setSlipFraction(-1.0);
        assertEquals(0.0, truth.getSlipFraction(), EPS);
        truth.setSlipFraction(Double.NaN);
        assertEquals(0.0, truth.getSlipFraction(), EPS);
    }

    @Test
    void resetTeleportsAndRebasesTheWheels() {
        SimTruePose truth = new SimTruePose(KINEMATICS, all(0.0, 0.0), Pose2d.ZERO);
        truth.update(all(1.0, 0.0));
        truth.reset(all(1.0, 0.0), new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(-90.0)));
        truth.update(all(1.5, 0.0)); // 0.5 m forward, robot facing -y
        assertEquals(5.0, truth.getPose().getX(), EPS);
        assertEquals(2.5, truth.getPose().getY(), EPS);
    }

    @Test
    void itStartsWhereItIsToldAndSlipsForwardToo() {
        SimTruePose truth =
                new SimTruePose(KINEMATICS, all(3.0, 0.0), new Pose2d(1.0, 2.0, Rotation2d.ZERO));
        assertEquals(new Pose2d(1.0, 2.0, Rotation2d.ZERO), truth.getPose());
        truth.setSlipFraction(0.25);
        truth.update(all(5.0, 0.0)); // 2 m on the wheels
        assertEquals(2.5, truth.getPose().getX(), EPS);
        assertEquals(2.0, truth.getPose().getY(), EPS);
    }

    /** A reset while the wheels have already moved on: only what they roll from there counts. */
    @Test
    void resetCountsFromTheWheelsItIsGiven() {
        SimTruePose truth = new SimTruePose(KINEMATICS, all(0.0, 0.0), Pose2d.ZERO);
        truth.reset(all(4.0, 0.0), new Pose2d(5.0, 3.0, Rotation2d.ZERO));
        truth.update(all(4.5, 0.0));
        assertEquals(5.5, truth.getPose().getX(), EPS);
    }

    /** The caller fills the same objects again, loop after loop. */
    @Test
    void positionsThatTheCallerReusesStillCount() {
        SwerveModulePosition[] reused = all(1.0, 0.0);
        SimTruePose truth = new SimTruePose(KINEMATICS, reused, Pose2d.ZERO);
        roll(reused, 0.5);
        truth.update(reused);
        assertEquals(0.5, truth.getPose().getX(), EPS);
        roll(reused, 0.5);
        truth.update(reused);
        assertEquals(1.0, truth.getPose().getX(), EPS);
        truth.reset(reused, Pose2d.ZERO);
        roll(reused, 0.5);
        truth.update(reused);
        assertEquals(0.5, truth.getPose().getX(), EPS);
    }

    private static void roll(SwerveModulePosition[] positions, double meters) {
        for (SwerveModulePosition position : positions) {
            position.distance += meters;
        }
    }
}
