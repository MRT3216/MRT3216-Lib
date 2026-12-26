// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.auto.RecordingDrive.pose;

import java.nio.file.Path;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * The corners of {@link DriveToPose}: limits met exactly, a robot exactly on its target, targets that
 * jump right after the start, the fade of the feedforward near the goal, and what is logged.
 */
class DriveToPoseEdgeTest {
    private static final double DT = 0.02;

    /** kP 3, 3 m/s, 3 m/s^2, 2 cm; heading kP 5, 6 rad/s, 12 rad/s^2, 2 degrees. */
    private static final DriveToPose.Config DEFAULTS = DriveToPose.Config.defaults();

    /** The first loop from rest: the profile moves at 3 * 0.02 m/s and leads by 0.6 mm. */
    private static final double FIRST_SPEED = 0.06 + 3.0 * 0.0006;

    private final RecordingDrive drive = new RecordingDrive();
    private Pose2d target;

    private DriveToPose command(DriveToPose.Config config) {
        return new DriveToPose(drive, () -> target, config, true);
    }

    /** Defaults with other gains and no other change. */
    private static DriveToPose.Config gains(double kP, double kD, double thetaKp, double thetaKd) {
        return config(kP, kD, thetaKp, thetaKd, 0.02, DEFAULTS.angleToleranceRad(), 0.0, 0.01, 0.1, 0.2);
    }

    private static DriveToPose.Config config(
            double kP,
            double kD,
            double thetaKp,
            double thetaKd,
            double positionTolerance,
            double angleTolerance,
            double thetaFfMin,
            double retargetThreshold,
            double finishSpeed,
            double finishOmega) {
        return new DriveToPose.Config(
                kP,
                kD,
                3.0,
                3.0,
                thetaKp,
                thetaKd,
                6.0,
                12.0,
                positionTolerance,
                angleTolerance,
                0.01,
                0.05,
                thetaFfMin,
                Math.toRadians(5.0),
                retargetThreshold,
                finishSpeed,
                finishOmega);
    }

    /** Feedforward alone. */
    private static final DriveToPose.Config FF_ONLY = gains(0.0, 0.0, 0.0, 0.0);

    @Test
    void theDefaultHeadingSpeedLimitIsSixRadiansPerSecond() {
        assertEquals(6.0, DEFAULTS.thetaMaxVelocity());
        assertEquals(12.0, DEFAULTS.thetaMaxAcceleration());
    }

    @Test
    void theCommandNeedsTheDrive() {
        target = pose(1.0, 0.0, 0.0);
        assertEquals(Set.of(drive), command(DEFAULTS).getRequirements());
    }

    @Test
    void theDerivativeGainsActOnTheirOwnAxis() {
        // Held still for two loops, the robot falls behind the distance profile by 0.6 mm and then
        // 2.4 mm: 1.8 mm in 20 ms is 0.09 m/s. The heading profile accelerates four times as fast:
        // 0.36 rad/s. The feedforward is two loops of acceleration.
        target = new Pose2d(2.0, 0.0, new Rotation2d(1.0));
        DriveToPose command = command(gains(0.0, 2.0, 0.0, 3.0));
        command.initialize();
        command.execute();
        command.execute();
        assertEquals(0.12 + 2.0 * 0.09, drive.lastCommand.vx, 1e-6);
        assertEquals(0.48 + 3.0 * 0.36, drive.lastCommand.omega, 1e-6);
    }

    // --- The start ---------------------------------------------------------------------------

    @Test
    void theSpeedTowardADiagonalTargetIsCarriedOver() {
        target = pose(3.0, 4.0, 0.0);
        drive.fieldVelocities = new ChassisVelocities(0.6, 0.8, 0.0); // 1 m/s straight at it
        DriveToPose command = command(FF_ONLY);
        command.initialize();
        command.execute();
        assertEquals(1.06 * 0.6, drive.lastCommand.vx, 1e-6);
        assertEquals(1.06 * 0.8, drive.lastCommand.vy, 1e-6);
    }

    @Test
    void aStartFasterThanTheLimitFollowsAProfileAtTheLimit() {
        target = pose(10.0, 0.0, 0.0);
        drive.fieldVelocities = new ChassisVelocities(5.0, 0.0, 0.0);
        DriveToPose command = command(DEFAULTS);
        command.initialize();
        // The robot covered 10 cm in the first loop, the profile only 6 cm: 4 cm ahead of it.
        drive.pose = pose(0.1, 0.0, 0.0);
        command.execute();
        assertEquals(3.0 - 3.0 * 0.04, drive.lastCommand.vx, 1e-6);
    }

    @Test
    void aStartTooFastToStopBeginsAtTheFastestSpeedItCanStopFrom() {
        // From 0.5 m at 3 m/s^2: sqrt(2 * 3 * 0.5) m/s, and it brakes at once.
        target = pose(0.5, 0.0, 0.0);
        drive.fieldVelocities = new ChassisVelocities(3.0, 0.0, 0.0);
        DriveToPose command = command(FF_ONLY);
        command.initialize();
        command.execute();
        assertEquals(Math.sqrt(3.0) - 3.0 * DT, drive.lastCommand.vx, 1e-3);
    }

    @Test
    void aTargetThatJumpsBeforeTheFirstLoopIsAJumpToo() {
        drive.pose = pose(1.0, 1.0, 0.0);
        target = pose(3.0, 1.0, 0.0);
        DriveToPose command = command(DEFAULTS);
        command.initialize();
        target = pose(4.0, 1.0, 0.0);
        command.execute();
        assertEquals(FIRST_SPEED, drive.lastCommand.vx, 1e-9);

        // Under way, it keeps the 1 m/s it started with: 20.6 mm in the first loop.
        drive.fieldVelocities = new ChassisVelocities(1.0, 0.0, 0.0);
        target = pose(3.0, 1.0, 0.0);
        command = command(DEFAULTS);
        command.initialize();
        target = pose(4.0, 1.0, 0.0);
        command.execute();
        assertEquals(1.06 + 3.0 * 0.0206, drive.lastCommand.vx, 1e-9);
    }

    // --- Target jumps ------------------------------------------------------------------------

    @Test
    void aTargetThatJumpsFartherSidewaysOfTheFieldCarriesTheSpeedOver() {
        // The same as along x: 11 loops of acceleration, 0.66 m/s and 72.6 mm behind.
        target = pose(0.0, 2.0, 0.0);
        DriveToPose command = command(DEFAULTS);
        command.initialize();
        for (int i = 0; i < 10; i++) {
            command.execute();
        }
        target = pose(0.0, 3.0, 0.0);
        command.execute();
        assertEquals(0.66 + 3.0 * 0.0726, drive.lastCommand.vy, 1e-9);
    }

    @Test
    void aJumpOfExactlyTheThresholdIsNotYetAJump() {
        target = pose(2.0, 0.0, 0.0);
        DriveToPose command =
                command(config(1.0, 0.0, 5.0, 0.0, 0.02, 0.03, 0.0, 1.0, 0.1, 0.2));
        command.initialize();
        target = pose(3.0, 0.0, 0.0);
        command.execute();
        assertEquals(0.06 + 1.0 * 1.0006, drive.lastCommand.vx, 1e-9, "left to the P term");
    }

    @Test
    void afterStandingOnTheTargetAJumpStartsFromThereAtRest() {
        drive.fieldVelocities = new ChassisVelocities(1.0, 0.0, 0.0);
        target = pose(2.0, 0.0, 0.0);
        DriveToPose command = command(DEFAULTS);
        command.initialize();
        command.execute();
        drive.pose = target;
        command.execute();
        target = pose(3.0, 0.0, 0.0);
        command.execute();
        assertEquals(FIRST_SPEED, drive.lastCommand.vx, 1e-9);
    }

    // --- Exactly on the target ---------------------------------------------------------------

    /** Pushed 10 cm off, it drives back: 0.06 m/s and the P term on what it is behind. */
    private void assertDrivesBackWhenPushedOff(DriveToPose command) {
        drive.pose = new Pose2d(target.getX() - 0.1, target.getY(), target.getRotation());
        command.execute();
        assertTrue(
                drive.lastCommand.vx > 0.0 && drive.lastCommand.vx < 3.0,
                "drives back at " + drive.lastCommand.vx + " m/s");
        assertEquals(0.0, drive.lastCommand.vy, 1e-9);
    }

    @Test
    void aRobotThatStartedExactlyOnTheTargetStillDrivesBackToIt() {
        target = pose(2.0, 1.0, 0.0);
        drive.pose = target;
        DriveToPose command = command(DEFAULTS);
        command.initialize();
        command.execute();
        assertDrivesBackWhenPushedOff(command);
    }

    @Test
    void aTargetThatJumpsExactlyOntoTheRobotStillPullsItBack() {
        target = pose(2.0, 1.0, 0.0);
        DriveToPose command = command(DEFAULTS);
        command.initialize();
        command.execute();
        target = drive.pose;
        command.execute();
        assertDrivesBackWhenPushedOff(command);
    }

    @Test
    void withNoToleranceARobotExactlyOnTheTargetIsToldToStandStill() {
        target = pose(2.0, 1.0, 0.0);
        drive.pose = target;
        DriveToPose command =
                command(config(3.0, 0.0, 5.0, 0.0, 0.0, 0.03, 0.0, 0.01, 0.1, 0.2));
        command.initialize();
        command.execute();
        assertEquals(0.0, drive.lastCommand.vx);
        assertEquals(0.0, drive.lastCommand.vy);
    }

    // --- Feedforward fade --------------------------------------------------------------------

    @Test
    void theDistanceFeedforwardIsHalfwayDownAtThreeCentimeters() {
        // Full above 5 cm, none below 1 cm; the first loop from rest would be 0.06 m/s.
        target = pose(0.03, 0.0, 0.0);
        DriveToPose command = command(FF_ONLY);
        command.initialize();
        command.execute();
        assertEquals(0.03, drive.lastCommand.vx, 1e-9);
    }

    @Test
    void theHeadingFeedforwardFadesWithTheShortWayAround() {
        // None below 1 degree, full above 5: half at 3 degrees, which is half of 12 * 0.02 rad/s.
        DriveToPose.Config ffOnly =
                config(0.0, 0.0, 0.0, 0.0, 0.02, 0.03, Math.toRadians(1.0), 0.01, 0.1, 0.2);
        for (double start : new double[] {0.0, 178.0}) {
            drive.pose = pose(0.0, 0.0, start);
            target = pose(0.0, 0.0, start + 3.0);
            DriveToPose command = command(ffOnly);
            command.initialize();
            command.execute();
            assertEquals(0.12, drive.lastCommand.omega, 1e-9, "from " + start + " degrees");
        }
    }

    // --- Tolerances met exactly --------------------------------------------------------------

    @Test
    void theGoalNeedsEveryErrorUnderItsToleranceNotAtIt() {
        Rotation2d turned = new Rotation2d(0.25);
        double angle = Math.abs(turned.minus(Rotation2d.ZERO).getRadians());
        DriveToPose.Config config =
                config(3.0, 0.0, 5.0, 0.0, 0.5, angle, 0.0, 0.01, 0.125, 0.25);
        target = pose(2.0, 0.0, 0.0);
        DriveToPose command = command(config);

        drive.pose = new Pose2d(1.75, 0.0, new Rotation2d(0.1));
        drive.fieldVelocities = new ChassisVelocities(0.0625, 0.0, 0.125);
        assertTrue(command.atGoal(), "everything under its tolerance");

        drive.pose = new Pose2d(1.5, 0.0, new Rotation2d(0.1));
        assertFalse(command.atGoal(), "position");
        drive.pose = new Pose2d(1.75, 0.0, turned);
        assertFalse(command.atGoal(), "heading");
        drive.pose = new Pose2d(1.75, 0.0, new Rotation2d(0.1));
        drive.fieldVelocities = new ChassisVelocities(0.125, 0.0, 0.125);
        assertFalse(command.atGoal(), "speed");
        drive.fieldVelocities = new ChassisVelocities(0.0625, 0.0, 0.25);
        assertFalse(command.atGoal(), "turn rate");
    }

    @Test
    void atExactlyThePositionToleranceItStillDrives() {
        target = pose(0.5, 0.0, 0.0);
        DriveToPose command =
                command(config(3.0, 0.0, 5.0, 0.0, 0.5, 0.03, 0.0, 0.01, 0.1, 0.2));
        command.initialize();
        command.execute();
        assertEquals(FIRST_SPEED, drive.lastCommand.vx, 1e-9);
    }

    @Test
    void anEndedCommandNoLongerAnswersForItsOldTarget() {
        target = pose(2.0, 0.0, 0.0);
        drive.pose = target;
        DriveToPose command = command(DEFAULTS);
        command.initialize();
        command.execute();
        assertTrue(command.atGoal());
        command.end(false);
        target = pose(5.0, 0.0, 0.0);
        assertFalse(command.atGoal());
    }

    // --- The log -----------------------------------------------------------------------------

    @Test
    void theLogShowsTheGoalTheSetpointAndTheTwoSpeedTerms(@TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(LogProcess.class, directory, Map.of());
    }

    static final class LogProcess {
        private LogProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(LogProcess::check);
        }

        private static void check() {
            LogCapture log = LogCapture.startLogger();
            RecordingDrive drive = new RecordingDrive();
            Pose2d[] target = {pose(2.0, 0.0, 30.0)};
            // One that holds, so being at the goal does not end it.
            DriveToPose command = new DriveToPose(drive, () -> target[0], DEFAULTS, false);
            command.initialize();
            log.loop(command::execute);
            String prefix = "RealOutputs/DriveToPose/";
            assertEquals(target[0], logged(log, prefix + "Goal"));
            assertEquals(0.0006, logged(log, prefix + "Setpoint").getX(), 1e-9);
            assertEquals(0.5 * 12.0 * DT * DT, logged(log, prefix + "Setpoint").getRotation().getRadians(), 1e-9);
            assertEquals(0.06, log.number(prefix + "DistanceFeedforwardMps"), 1e-9);
            assertEquals(3.0 * 0.0006, log.number(prefix + "DistanceCorrectionMps"), 1e-9);
            assertEquals(FIRST_SPEED, log.number(prefix + "CommandedSpeedMps"), 1e-9);
            assertEquals(2.0, log.number(prefix + "DistanceMeters"), 1e-9);
            assertEquals(1.9994, log.number(prefix + "DistanceSetpointMeters"), 1e-9);
            assertEquals(Math.toRadians(30.0), log.number(prefix + "HeadingErrorRad"), 1e-9);
            assertFalse(log.flag(prefix + "Retargeted"));
            assertFalse(log.flag(prefix + "AtGoal"));

            target[0] = pose(3.0, 0.0, 30.0);
            log.loop(command::execute);
            assertTrue(log.flag(prefix + "Retargeted"));

            drive.pose = target[0];
            log.loop(command::execute);
            assertTrue(log.flag(prefix + "AtGoal"));
        }

        private static Pose2d logged(LogCapture log, String key) {
            return log.with(key).get(key, Pose2d.struct, new Pose2d());
        }
    }
}
