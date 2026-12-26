// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * A picture taken before the pose was set, or before the heading was turned, can still be on its way.
 * It was solved for a robot that believed something else, so it must not move the new pose.
 */
class PictureBeforeHeadingTurnTest {
    private static final Pose2d PLACE = new Pose2d(5.0, 3.0, Rotation2d.ZERO);

    private static final class StandingWheel implements ModuleIO {
        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryDrivePositionsRad = new double[] {0.0};
            inputs.odometryTurnPositions = new Rotation2d[] {Rotation2d.ZERO};
        }
    }

    private static final class StandingGyro implements GyroIO {
        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = true;
            inputs.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryYawPositions = new Rotation2d[] {Rotation2d.ZERO};
        }
    }

    private SwerveDrive drive;

    @BeforeEach
    void start() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        SimHooks.stepTiming(1.0);
        drive =
                new SwerveDrive(
                        config(),
                        new StandingGyro(),
                        new StandingWheel(),
                        new StandingWheel(),
                        new StandingWheel(),
                        new StandingWheel());
        loops(5);
        drive.setPose(PLACE);
        loops(5);
    }

    @AfterEach
    void stop() {
        CommandScheduler.getInstance().unregisterSubsystem(drive);
        SimHooks.resumeTiming();
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(0.02);
            drive.periodic();
        }
    }

    /** A very sure picture that puts the robot 1 m further. */
    private void picture(double taken) {
        drive.addVisionMeasurement(
                new Pose2d(PLACE.getX() + 1.0, PLACE.getY(), drive.getRotation()),
                taken,
                VecBuilder.fill(0.001, 0.001, 1e9));
    }

    private void assertOnlyNewPicturesCountAfter(Runnable change) {
        double before = Timer.getTimestamp();
        change.run();
        loops(3);
        picture(before);
        loops(1);
        assertEquals(PLACE.getX(), drive.getPose().getX(), 1e-6, "taken before");

        picture(Timer.getTimestamp());
        loops(1);
        assertTrue(drive.getPose().getX() > PLACE.getX() + 0.5, "taken after: " + drive.getPose());
    }

    @Test
    void anOldPictureDoesNotMoveARobotWhoseHeadingWasTurned() {
        assertOnlyNewPicturesCountAfter(() -> drive.turnHeading(Rotation2d.fromDegrees(90.0)));
        assertEquals(90.0, drive.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void anOldPictureDoesNotMoveARobotWhosePoseWasSet() {
        assertOnlyNewPicturesCountAfter(() -> drive.setPose(PLACE));
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(0.3, 0.3),
                module(0.3, -0.3),
                module(-0.3, 0.3),
                module(-0.3, -0.3),
                4.0,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                null,
                null,
                null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = 0.05;
        return m;
    }
}
