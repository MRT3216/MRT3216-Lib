// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.ArrayDeque;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Characterization tests: they pin what {@link DriveToPose} does today so that a later control
 * change (setpoint-velocity feedforward, single target read per loop) shows up as a small, checked
 * diff. They describe current behavior, including its quirks; they are not a statement that the
 * behavior is ideal.
 *
 * <p>Sign conventions pinned here:
 *
 * <ul>
 *   <li>The distance profile runs on distance-to-target with a goal of 0, and the command is
 *       {@code speed = -driveController.calculate(distance, 0)}. Positive {@code speed} drives
 *       toward the target.
 *   <li>The speed is the profile's own velocity (feedforward, negated because the profile runs
 *       toward 0, faded out between 5 cm and 1 cm from the target) plus a P correction on the
 *       profile lag: a robot behind the profile is told to speed up, a robot ahead of it is told
 *       to slow down or back away.
 *   <li>The target is read once per loop, and {@code atGoal} uses that same read.
 *   <li>The command is field-relative until it is rotated into the robot frame at the end.
 * </ul>
 */
class DriveToPoseTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    /** Gains from {@link DriveToPose.Config#defaults()}: kP 3, 3 m/s, 3 m/s^2, 2 cm, 2 degrees. */
    private static final DriveToPose.Config CONFIG = DriveToPose.Config.defaults();

    /** A drive whose pose and velocity the test sets, and which records what it was told to do. */
    private static final class FakeDrive extends SwerveDrive {
        Pose2d pose = new Pose2d();
        ChassisVelocities fieldVelocities = new ChassisVelocities();
        ChassisVelocities lastCommand = null;
        int runVelocityCalls = 0;
        int stopCalls = 0;
        boolean positionLost = false;
        boolean velocityMeasured = true;

        /**
         * SwerveDrive registers named alerts, which WPILib refuses to create twice in one JVM, so
         * every test shares one instance and starts from a reset.
         */
        private static FakeDrive shared;

        static FakeDrive fresh() {
            if (shared == null) {
                shared = new FakeDrive();
            }
            shared.pose = new Pose2d();
            shared.fieldVelocities = new ChassisVelocities();
            shared.lastCommand = null;
            shared.runVelocityCalls = 0;
            shared.stopCalls = 0;
            shared.positionLost = false;
            shared.velocityMeasured = true;
            return shared;
        }

        private FakeDrive() {
            super(config(), new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {});
        }

        @Override
        public Pose2d getPose() {
            return pose;
        }

        @Override
        public ChassisVelocities getFieldVelocities() {
            return fieldVelocities;
        }

        @Override
        public boolean isPositionLost() {
            return positionLost;
        }

        @Override
        public boolean isVelocityMeasured() {
            return velocityMeasured;
        }

        @Override
        public void runVelocity(ChassisVelocities velocities) {
            lastCommand = velocities;
            runVelocityCalls++;
        }

        @Override
        public void stop() {
            stopCalls++;
        }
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

    /** Only the module geometry matters; the hardware and PathPlanner fields are never touched. */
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

    private static Pose2d pose(double x, double y, double degrees) {
        return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
    }

    private static DriveToPose command(FakeDrive drive, Pose2d[] target, boolean finishAtGoal) {
        return new DriveToPose(drive, () -> target[0], CONFIG, finishAtGoal);
    }

    /** Defaults with both P gains at zero, so the command is the feedforward alone. */
    private static final DriveToPose.Config FF_ONLY =
            new DriveToPose.Config(
                    0.0,
                    CONFIG.driveKd(),
                    CONFIG.driveMaxVelocity(),
                    CONFIG.driveMaxAcceleration(),
                    0.0,
                    CONFIG.thetaKd(),
                    CONFIG.thetaMaxVelocity(),
                    CONFIG.thetaMaxAcceleration(),
                    CONFIG.positionToleranceMeters(),
                    CONFIG.angleToleranceRad(),
                    CONFIG.ffMinRadiusMeters(),
                    CONFIG.ffMaxRadiusMeters(),
                    CONFIG.thetaFfMinErrorRad(),
                    CONFIG.thetaFfMaxErrorRad(),
                    CONFIG.retargetThresholdMeters(),
                    CONFIG.finishSpeedToleranceMps(),
                    CONFIG.finishOmegaToleranceRadPerSec());

    /** Defaults with re-seeding turned off, to show what a target jump did before it existed. */
    private static final DriveToPose.Config NO_RETARGET =
            new DriveToPose.Config(
                    CONFIG.driveKp(),
                    CONFIG.driveKd(),
                    CONFIG.driveMaxVelocity(),
                    CONFIG.driveMaxAcceleration(),
                    CONFIG.thetaKp(),
                    CONFIG.thetaKd(),
                    CONFIG.thetaMaxVelocity(),
                    CONFIG.thetaMaxAcceleration(),
                    CONFIG.positionToleranceMeters(),
                    CONFIG.angleToleranceRad(),
                    CONFIG.ffMinRadiusMeters(),
                    CONFIG.ffMaxRadiusMeters(),
                    CONFIG.thetaFfMinErrorRad(),
                    CONFIG.thetaFfMaxErrorRad(),
                    Double.POSITIVE_INFINITY,
                    CONFIG.finishSpeedToleranceMps(),
                    CONFIG.finishOmegaToleranceRadPerSec());

    /**
     * One loop of a robot that drives exactly as told: execute, then move the robot by the command
     * for one period and report that command as its measured velocity. Heading stays at 0 in the
     * tests that use it, so robot-relative and field-relative are the same.
     */
    private static ChassisVelocities step(FakeDrive drive, DriveToPose command) {
        command.execute();
        ChassisVelocities out = drive.lastCommand;
        drive.pose =
                new Pose2d(
                        drive.pose.getX() + out.vx * DT,
                        drive.pose.getY() + out.vy * DT,
                        drive.pose.getRotation());
        drive.fieldVelocities = out;
        return out;
    }

    /**
     * The largest change in commanded speed between two loops, over {@code loops} loops starting
     * with the one in which the target jumps by ({@code dx}, {@code dy}) after {@code before} loops
     * of driving toward (4, 0).
     */
    private static double largestSpeedStepAfterJump(
            DriveToPose.Config config, int before, double dx, double dy, int loops, Pose2d[] target) {
        FakeDrive drive = FakeDrive.fresh();
        target[0] = pose(4.0, 0.0, 0.0);
        DriveToPose command = new DriveToPose(drive, () -> target[0], config, true);
        command.initialize();
        ChassisVelocities last = null;
        for (int i = 0; i < before; i++) {
            last = step(drive, command);
        }
        target[0] = pose(4.0 + dx, dy, 0.0);
        double largest = 0.0;
        for (int i = 0; i < loops; i++) {
            ChassisVelocities out = step(drive, command);
            largest =
                    Math.max(largest, Math.abs(Math.hypot(out.vx, out.vy) - Math.hypot(last.vx, last.vy)));
            last = out;
        }
        return largest;
    }

    /**
     * The profile's own speed change per loop is {@code a * dt} (0.06 m/s); the P term on the
     * one-loop lead of the setpoint adds a few percent at the profile's corners (about 0.0676 m/s
     * where deceleration starts, with or without a target jump), so the bound allows 15%.
     */
    private static final double SPEED_STEP_BOUND = 1.15 * CONFIG.driveMaxAcceleration() * DT;

    /** Runs initialize and then {@code loops} execute calls; returns the last robot-relative command. */
    private static ChassisVelocities run(FakeDrive drive, DriveToPose command, int loops) {
        command.initialize();
        for (int i = 0; i < loops; i++) {
            command.execute();
        }
        return drive.lastCommand;
    }

    // --- Speed term: sign and P-only behavior -----------------------------------------------

    @Test
    void robotAtRestStartsWithTheProfileVelocityPlusTheLagCorrection() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        ChassisVelocities out = run(drive, command(drive, target, true), 1);

        // After one 20 ms step the profile moves at 3 * 0.02 = 0.06 m/s toward the target
        // (feedforward, full at 2 m) and is 0.5 * 3 * 0.02^2 = 0.0006 m ahead of the robot (P term).
        double ff = CONFIG.driveMaxAcceleration() * DT;
        double lag = 0.5 * CONFIG.driveMaxAcceleration() * DT * DT;
        assertEquals(ff + CONFIG.driveKp() * lag, out.vx, 1e-9);
        assertTrue(out.vx > 0.0, "positive speed drives toward the target");
        assertEquals(0.0, out.vy, EPS);
        assertEquals(0.0, out.omega, EPS);
    }

    @Test
    void speedIsTheProfileVelocityPlusPOnTheProfileLag() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        // The robot is held still, so the profile runs away from it at 3 m/s^2. After n loops the
        // profile moves at a * n * dt (0.6 m/s) and is 0.5 * a * (n * dt)^2 (0.06 m) ahead.
        int n = 10;
        ChassisVelocities out = run(drive, command(drive, target, true), n);
        double lag = 0.5 * CONFIG.driveMaxAcceleration() * (n * DT) * (n * DT);
        double ff = CONFIG.driveMaxAcceleration() * n * DT;
        assertEquals(ff + CONFIG.driveKp() * lag, out.vx, 1e-6);
        assertEquals(0.78, out.vx, 1e-6);
    }

    @Test
    void robotAheadOfTheProfileIsToldToBackAway() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose command = command(drive, target, true);
        command.initialize();
        // The robot jumps to 1 m from the target while the profile still sits near 2 m: it is far
        // ahead of the profile, so the P term (-kP * ~1 m) outweighs the 0.06 m/s feedforward.
        drive.pose = pose(1.0, 0.0, 0.0);
        command.execute();
        assertTrue(drive.lastCommand.vx < 0.0, "ahead of the profile gives a negative speed");
        assertEquals(-CONFIG.driveKp() * (1.0 - 0.0006) + 0.06, drive.lastCommand.vx, 1e-6);
    }

    @Test
    void movingTowardTheTargetSeedsTheProfileWithThatVelocity() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        drive.fieldVelocities = new ChassisVelocities(1.0, 0.0, 0.0);
        // The profile starts at -1 m/s (distance shrinking), so after one step it moves at
        // 1.06 m/s and is 1 * 0.02 + 0.0006 = 0.0206 m ahead of the robot, which is held at 2 m.
        ChassisVelocities out = run(drive, command(drive, target, true), 1);
        assertEquals(1.06 + CONFIG.driveKp() * (1.0 * DT + 0.0006), out.vx, 1e-6);
    }

    @Test
    void movingAwayFromTheTargetIsTreatedAsStandingStill() {
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        FakeDrive drive = FakeDrive.fresh();
        double stillSpeed = run(drive, command(drive, target, true), 1).vx;

        drive = FakeDrive.fresh();
        drive.fieldVelocities = new ChassisVelocities(-1.0, 0.0, 0.0);
        double awaySpeed = run(drive, command(drive, target, true), 1).vx;
        // The seed velocity is clamped to at most zero, so backing away does not widen the profile.
        assertEquals(stillSpeed, awaySpeed, EPS);
    }

    @Test
    void speedFollowsTheDirectionToTheTargetInFieldFrame() {
        // Heading 0: robot-relative equals field-relative.
        FakeDrive north = FakeDrive.fresh();
        ChassisVelocities toNorth = run(north, command(north, new Pose2d[] {pose(0.0, 2.0, 0.0)}, true), 10);
        assertEquals(0.0, toNorth.vx, EPS);
        assertEquals(0.78, toNorth.vy, 1e-6);

        // A diagonal target splits the speed by the direction cosines.
        FakeDrive diagonal = FakeDrive.fresh();
        ChassisVelocities toDiagonal =
                run(diagonal, command(diagonal, new Pose2d[] {pose(3.0, 4.0, 0.0)}, true), 10);
        assertEquals(0.78 * 0.6, toDiagonal.vx, 1e-6);
        assertEquals(0.78 * 0.8, toDiagonal.vy, 1e-6);
    }

    @Test
    void commandIsRotatedIntoTheRobotFrame() {
        // Robot faces +Y (90 degrees); the target is straight along field +X, which is the robot's
        // right: robot-relative vy is negative.
        FakeDrive drive = FakeDrive.fresh();
        drive.pose = pose(0.0, 0.0, 90.0);
        ChassisVelocities out = run(drive, command(drive, new Pose2d[] {pose(2.0, 0.0, 90.0)}, true), 10);
        assertEquals(0.0, out.vx, 1e-6);
        assertEquals(-0.78, out.vy, 1e-6);
    }

    @Test
    void theTargetIsReadEveryLoopSoAMovingTargetIsFollowed() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose command = command(drive, target, true);
        command.initialize();
        command.execute();
        assertTrue(drive.lastCommand.vx > 0.0);
        assertEquals(0.0, drive.lastCommand.vy, EPS);

        // Same distance, new bearing: the next command points along +Y. The target moved 2.8 m, so
        // the profile is re-seeded, with none of its +X velocity carried onto the +Y line.
        target[0] = pose(0.0, 2.0, 0.0);
        command.execute();
        assertEquals(0.0, drive.lastCommand.vx, EPS);
        assertTrue(drive.lastCommand.vy > 0.0);
    }

    // --- Tolerance ---------------------------------------------------------------------------

    @Test
    void insideThePositionToleranceTheLinearCommandIsZeroButHeadingStillRuns() {
        FakeDrive drive = FakeDrive.fresh();
        drive.pose = pose(1.99, 0.0, 0.0); // 1 cm away, tolerance is 2 cm
        ChassisVelocities out = run(drive, command(drive, new Pose2d[] {pose(2.0, 0.0, 57.29577951308232)}, true), 1);
        assertEquals(0.0, out.vx, 0.0);
        assertEquals(0.0, out.vy, 0.0);
        assertTrue(out.omega > 0.0, "heading is still corrected inside the position tolerance");
    }

    @Test
    void justOutsideThePositionToleranceTheLinearCommandIsNonZero() {
        FakeDrive drive = FakeDrive.fresh();
        drive.pose = pose(1.979, 0.0, 0.0); // 2.1 cm away
        ChassisVelocities out = run(drive, command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true), 1);
        assertTrue(out.vx > 0.0);
    }

    @Test
    void standingOnTheTargetCommandsNothing() {
        FakeDrive drive = FakeDrive.fresh();
        drive.pose = pose(2.0, 1.0, 30.0);
        ChassisVelocities out = run(drive, command(drive, new Pose2d[] {pose(2.0, 1.0, 30.0)}, true), 1);
        assertEquals(0.0, out.vx, 0.0);
        assertEquals(0.0, out.vy, 0.0);
        assertEquals(0.0, out.omega, EPS);
    }

    // --- Heading -----------------------------------------------------------------------------

    @Test
    void headingCommandIsPOnTheThetaProfileLag() {
        FakeDrive drive = FakeDrive.fresh();
        drive.pose = pose(2.0, 0.0, 0.0);
        // Target heading 1 rad away, no translation. After one step the theta profile turns at
        // 12 * 0.02 = 0.24 rad/s (feedforward, full above 5 degrees of error) and is
        // 0.5 * 12 * 0.02^2 = 0.0024 rad ahead; omega = 0.24 + kP (5) * 0.0024.
        ChassisVelocities out =
                run(drive, command(drive, new Pose2d[] {new Pose2d(2.0, 0.0, new Rotation2d(1.0))}, true), 1);
        assertEquals(0.24 + 5.0 * 0.0024, out.omega, 1e-6);
    }

    @Test
    void headingTurnsTheShortWayAcrossPlusMinusPi() {
        // 170 degrees to -170 degrees is 20 degrees counterclockwise, not 340 clockwise.
        FakeDrive ccw = FakeDrive.fresh();
        ccw.pose = pose(0.0, 0.0, 170.0);
        assertTrue(run(ccw, command(ccw, new Pose2d[] {pose(0.0, 0.0, -170.0)}, true), 1).omega > 0.0);

        // And the reverse crossing turns clockwise.
        FakeDrive cw = FakeDrive.fresh();
        cw.pose = pose(0.0, 0.0, -170.0);
        assertTrue(run(cw, command(cw, new Pose2d[] {pose(0.0, 0.0, 170.0)}, true), 1).omega < 0.0);
    }

    // --- atGoal and isFinished ---------------------------------------------------------------

    @Test
    void atGoalNeedsBothPositionAndHeading() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose command = command(drive, target, true);

        drive.pose = pose(1.99, 0.0, 1.0); // 1 cm, 1 degree: inside both
        assertTrue(command.atGoal());

        drive.pose = pose(1.97, 0.0, 1.0); // 3 cm: outside position
        assertFalse(command.atGoal());

        drive.pose = pose(1.99, 0.0, 3.0); // 3 degrees: outside heading
        assertFalse(command.atGoal());
    }

    @Test
    void atGoalWrapsTheHeadingErrorAcrossPlusMinusPi() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, -179.5)};
        DriveToPose command = command(drive, target, true);

        drive.pose = pose(2.0, 0.0, 179.5); // 1 degree apart through 180, not 359
        assertTrue(command.atGoal());

        drive.pose = pose(2.0, 0.0, 170.0); // 10.5 degrees apart
        assertFalse(command.atGoal());
    }

    @Test
    void atGoalIgnoresTheSignOfTheHeadingError() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose command = command(drive, target, true);

        drive.pose = pose(2.0, 0.0, 1.0);
        assertTrue(command.atGoal());
        drive.pose = pose(2.0, 0.0, -1.0);
        assertTrue(command.atGoal());
    }

    @Test
    void isFinishedFollowsAtGoalOnlyWhenFinishAtGoalIsSet() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose finishing = command(drive, target, true);
        DriveToPose holding = command(drive, target, false);

        drive.pose = pose(2.0, 0.0, 0.0);
        assertTrue(finishing.isFinished());
        assertFalse(holding.isFinished(), "a holding command runs until interrupted");

        drive.pose = pose(0.0, 0.0, 0.0);
        assertFalse(finishing.isFinished());
        assertFalse(holding.isFinished());
    }

    // --- Feedforward, read count and seeds --------------------------------------------------

    @Test
    void defaultsArePinned() {
        assertEquals(3.0, CONFIG.driveKp(), 0.0);
        assertEquals(0.0, CONFIG.driveKd(), 0.0);
        assertEquals(3.0, CONFIG.driveMaxVelocity(), 0.0);
        assertEquals(3.0, CONFIG.driveMaxAcceleration(), 0.0);
        assertEquals(5.0, CONFIG.thetaKp(), 0.0);
        assertEquals(0.0, CONFIG.thetaKd(), 0.0);
        assertEquals(0.01, CONFIG.ffMinRadiusMeters(), 0.0);
        assertEquals(0.05, CONFIG.ffMaxRadiusMeters(), 0.0);
        assertEquals(0.0, CONFIG.thetaFfMinErrorRad(), 0.0);
        assertEquals(Math.toRadians(5.0), CONFIG.thetaFfMaxErrorRad(), 1e-12);
        assertEquals(0.01, CONFIG.retargetThresholdMeters(), 0.0);
        assertEquals(0.1, CONFIG.finishSpeedToleranceMps(), 0.0);
        assertEquals(Math.toRadians(15.0), CONFIG.finishOmegaToleranceRadPerSec(), 1e-12);
    }

    @Test
    void theFourteenValueConfigKeepsCompilingAndTakesTheDefaultThresholds() {
        // Robot code written before issue 38 builds its Config from 14 values; that still works.
        DriveToPose.Config old =
                new DriveToPose.Config(
                        CONFIG.driveKp(),
                        CONFIG.driveKd(),
                        CONFIG.driveMaxVelocity(),
                        CONFIG.driveMaxAcceleration(),
                        CONFIG.thetaKp(),
                        CONFIG.thetaKd(),
                        CONFIG.thetaMaxVelocity(),
                        CONFIG.thetaMaxAcceleration(),
                        CONFIG.positionToleranceMeters(),
                        CONFIG.angleToleranceRad(),
                        CONFIG.ffMinRadiusMeters(),
                        CONFIG.ffMaxRadiusMeters(),
                        CONFIG.thetaFfMinErrorRad(),
                        CONFIG.thetaFfMaxErrorRad());
        assertEquals(CONFIG, old);
    }

    @Test
    void feedforwardAloneDrivesTowardTheTargetAndIsCappedAtMaxVelocity() {
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(10.0, 0.0, 0.0)};
        DriveToPose command = new DriveToPose(drive, () -> target[0], FF_ONLY, true);
        command.initialize();
        command.execute();
        // Sign: the feedforward alone is positive, toward the target.
        assertEquals(CONFIG.driveMaxAcceleration() * DT, drive.lastCommand.vx, 1e-9);
        // Held still for 1.2 s, the profile would reach 3.6 m/s but is capped at 3 m/s.
        for (int i = 1; i < 60; i++) {
            command.execute();
        }
        assertEquals(CONFIG.driveMaxVelocity(), drive.lastCommand.vx, 1e-9);
    }

    @Test
    void fadeIsZeroInsideMinFullOutsideMaxAndLinearBetween() {
        assertEquals(0.0, DriveToPose.fade(0.005, 0.01, 0.05), 0.0);
        assertEquals(0.0, DriveToPose.fade(0.01, 0.01, 0.05), 0.0);
        assertEquals(0.5, DriveToPose.fade(0.03, 0.01, 0.05), 1e-12);
        assertEquals(1.0, DriveToPose.fade(0.05, 0.01, 0.05), 0.0);
        assertEquals(1.0, DriveToPose.fade(2.0, 0.01, 0.05), 0.0);
        // A degenerate range is a step, never a division by zero.
        assertEquals(0.0, DriveToPose.fade(0.0, 0.0, 0.0), 0.0);
        assertEquals(1.0, DriveToPose.fade(0.1, 0.0, 0.0), 0.0);
    }

    @Test
    void theTargetIsReadOncePerLoopAndAtGoalUsesThatRead() {
        FakeDrive drive = FakeDrive.fresh();
        int[] reads = {0};
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose command =
                new DriveToPose(
                        drive,
                        () -> {
                            reads[0]++;
                            return target[0];
                        },
                        CONFIG,
                        true);
        command.initialize();
        assertEquals(1, reads[0]);
        command.execute();
        assertEquals(2, reads[0], "execute reads the target exactly once");
        command.isFinished();
        command.atGoal();
        assertEquals(2, reads[0], "isFinished and atGoal reuse this loop's read");

        // A supplier that changes between reads cannot split the command from the finish check:
        // the robot sits on the target it was driven toward this loop, so it is at goal.
        drive.pose = pose(2.0, 0.0, 0.0);
        command.execute();
        target[0] = pose(5.0, 0.0, 0.0);
        assertTrue(command.isFinished());
    }

    @Test
    void headingProfileIsSeededWithTheMeasuredTurnRate() {
        FakeDrive drive = FakeDrive.fresh();
        drive.pose = pose(2.0, 0.0, 0.0);
        drive.fieldVelocities = new ChassisVelocities(0.0, 0.0, 1.0);
        Pose2d[] target = {new Pose2d(2.0, 0.0, new Rotation2d(1.0))};
        DriveToPose command = new DriveToPose(drive, () -> target[0], FF_ONLY, true);
        // Seeded at 1 rad/s, one step at 12 rad/s^2 gives 1.24 rad/s: with kP 0 that is omega.
        ChassisVelocities out = run(drive, command, 1);
        assertEquals(1.0 + CONFIG.thetaMaxAcceleration() * DT, out.omega, 1e-9);
    }

    // --- Target jumps (issue 38) -------------------------------------------------------------

    @Test
    void aTargetThatJumpsAlongTheLineLeavesTheCommandAsIfItHadAlwaysBeenThere() {
        // Robot held still, profile 10 loops in (0.6 m/s, still accelerating). Moving the target
        // 1 m farther shifts the profile's setpoint and the robot's distance by the same 1 m, so
        // the next command is exactly the one an unmoved target gives.
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose jumped = command(drive, target, true);
        run(drive, jumped, 10);
        target[0] = pose(3.0, 0.0, 0.0);
        jumped.execute();
        double afterJump = drive.lastCommand.vx;

        drive = FakeDrive.fresh();
        double unmoved = run(drive, command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true), 11).vx;
        assertEquals(unmoved, afterJump, 1e-9);
    }

    @Test
    void withoutReseedingAOneMeterJumpWouldStepTheSpeedByKpMeters() {
        // The behavior issue 38 fixed, kept visible: with re-seeding off, the P term sees the whole
        // jump (3 * 1 m) and only the new velocity clamp holds the command to 3 m/s.
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose command = new DriveToPose(drive, () -> target[0], NO_RETARGET, true);
        double before = run(drive, command, 10).vx;
        target[0] = pose(3.0, 0.0, 0.0);
        command.execute();
        assertEquals(CONFIG.driveMaxVelocity(), drive.lastCommand.vx, 1e-9);
        assertTrue(drive.lastCommand.vx - before > 2.0);
    }

    @Test
    void aTargetThatJumpsOneMeterFartherMidDriveNeverStepsTheSpeed() {
        // 0.8 s in, at about 2.4 m/s, the target moves from 4 m to 5 m; watch the next 0.5 s.
        double step = largestSpeedStepAfterJump(CONFIG, 40, 1.0, 0.0, 25, new Pose2d[1]);
        assertTrue(step <= SPEED_STEP_BOUND, "largest speed step " + step);
    }

    @Test
    void aTargetThatJumpsOneMeterCloserMidDriveNeverStepsTheSpeed() {
        // The new target is close enough that the profile has to start braking at once.
        double step = largestSpeedStepAfterJump(CONFIG, 40, -1.0, 0.0, 25, new Pose2d[1]);
        assertTrue(step <= SPEED_STEP_BOUND, "largest speed step " + step);
    }

    @Test
    void aTargetThatJumpsOneMeterSidewaysTurnsTheCommandWithoutSteppingTheSpeed() {
        // A sideways jump turns the command toward the new target at once (the command only ever
        // points at the target); the speed carries over along the new line.
        Pose2d[] target = new Pose2d[1];
        double step = largestSpeedStepAfterJump(CONFIG, 40, 0.0, 1.0, 25, target);
        assertTrue(step <= SPEED_STEP_BOUND, "largest speed step " + step);
    }

    @Test
    void aJumpUnderTheThresholdIsLeftToThePTerm() {
        // Moving the target 5 mm (under the 1 cm threshold) is not a re-seed: the P term sees all
        // of it, adding kP * 5 mm to the command a no-jump run gives.
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose nudged = command(drive, target, true);
        run(drive, nudged, 10);
        target[0] = pose(2.005, 0.0, 0.0);
        nudged.execute();
        double afterNudge = drive.lastCommand.vx;

        drive = FakeDrive.fresh();
        double unmoved = run(drive, command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true), 11).vx;
        assertEquals(unmoved + CONFIG.driveKp() * 0.005, afterNudge, 1e-9);
    }

    // --- Output clamp ------------------------------------------------------------------------

    @Test
    void theLinearCommandIsClampedToMaxVelocityAlongTheTargetDirection() {
        // The robot is knocked 5 m back along the line to a (6, 8) target (10 m away): the profile
        // still sits near 10 m, so the P term alone asks for 15 m/s. The command is 3 m/s, still
        // pointing at the target.
        FakeDrive drive = FakeDrive.fresh();
        DriveToPose command = command(drive, new Pose2d[] {pose(6.0, 8.0, 0.0)}, true);
        command.initialize();
        drive.pose = pose(-3.0, -4.0, 0.0);
        command.execute();
        ChassisVelocities out = drive.lastCommand;
        assertEquals(CONFIG.driveMaxVelocity(), Math.hypot(out.vx, out.vy), 1e-9);
        assertEquals(CONFIG.driveMaxVelocity() * 0.6, out.vx, 1e-9);
        assertEquals(CONFIG.driveMaxVelocity() * 0.8, out.vy, 1e-9);
    }

    @Test
    void omegaIsClampedToThetaMaxVelocityBothWays() {
        // The heading profile starts at 0; knocking the robot 2 rad off asks for 5 * 2 = 10 rad/s.
        FakeDrive drive = FakeDrive.fresh();
        DriveToPose command = command(drive, new Pose2d[] {pose(0.0, 0.0, 0.0)}, true);
        command.initialize();
        drive.pose = new Pose2d(0.0, 0.0, new Rotation2d(-2.0));
        command.execute();
        assertEquals(CONFIG.thetaMaxVelocity(), drive.lastCommand.omega, 1e-9);

        drive = FakeDrive.fresh();
        command = command(drive, new Pose2d[] {pose(0.0, 0.0, 0.0)}, true);
        command.initialize();
        drive.pose = new Pose2d(0.0, 0.0, new Rotation2d(2.0));
        command.execute();
        assertEquals(-CONFIG.thetaMaxVelocity(), drive.lastCommand.omega, 1e-9);
    }

    // --- Finish speed check ------------------------------------------------------------------

    @Test
    void aRobotPassingThroughTheGoalAtOneMeterPerSecondDoesNotFinish() {
        FakeDrive drive = FakeDrive.fresh();
        DriveToPose command = command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true);
        drive.pose = pose(2.0, 0.0, 0.0);
        drive.fieldVelocities = new ChassisVelocities(1.0, 0.0, 0.0);
        assertFalse(command.atGoal());
        assertFalse(command.isFinished());

        // Diagonal: the check is on speed, not one axis (0.08 m/s each way is 0.113 m/s).
        drive.fieldVelocities = new ChassisVelocities(0.08, 0.08, 0.0);
        assertFalse(command.isFinished());

        drive.fieldVelocities = new ChassisVelocities(0.05, 0.0, 0.0);
        assertTrue(command.isFinished(), "slowed under 0.1 m/s on the goal finishes");
    }

    @Test
    void aRobotSpinningThroughTheGoalHeadingDoesNotFinish() {
        FakeDrive drive = FakeDrive.fresh();
        DriveToPose command = command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true);
        drive.pose = pose(2.0, 0.0, 0.0);
        drive.fieldVelocities = new ChassisVelocities(0.0, 0.0, 1.0);
        assertFalse(command.isFinished());
        drive.fieldVelocities = new ChassisVelocities(0.0, 0.0, -1.0);
        assertFalse(command.isFinished());
        drive.fieldVelocities = new ChassisVelocities(0.0, 0.0, 0.1);
        assertTrue(command.isFinished());
    }

    @Test
    void aSimulatedDriveSettlesOnTheGoalAndFinishes() {
        // End to end with the robot following its command: it arrives, slows and finishes.
        FakeDrive drive = FakeDrive.fresh();
        Pose2d[] target = {pose(2.0, 0.0, 0.0)};
        DriveToPose command = command(drive, target, true);
        command.initialize();
        int loops = 0;
        while (!command.isFinished() && loops < 500) {
            step(drive, command);
            loops++;
        }
        assertTrue(command.isFinished(), "finished within 10 s");
        assertTrue(drive.pose.getTranslation().getDistance(target[0].getTranslation()) < 0.02);
    }

    // --- Stopping from speed -----------------------------------------------------------------

    /** Command to wheels, seconds: CAN, control loops and the motors' response. */
    private static final double RESPONSE_DELAY_SECS = 0.06;

    /** The hardest the carpet lets the robot change speed, m/s^2. */
    private static final double GRIP_MPS2 = 10.0;

    /**
     * A robot on a straight line that answers late and has limited grip, unlike {@link #step}: one
     * that does exactly as told hides the problem.
     */
    private static final class LateRobot {
        final FakeDrive drive = FakeDrive.fresh();
        final Pose2d[] target = new Pose2d[1];
        final DriveToPose command = command(drive, target, false);
        private final ArrayDeque<Double> sent = new ArrayDeque<>();
        double x = 0.0;
        double velocity;
        double farthest = 0.0;

        /** Starts the command {@code distance} meters away, already moving toward it. */
        LateRobot(double distance, double speed) {
            velocity = speed;
            drive.fieldVelocities = new ChassisVelocities(speed, 0.0, 0.0);
            target[0] = pose(distance, 0.0, 0.0);
            for (int i = 0; i < Math.round(RESPONSE_DELAY_SECS / DT); i++) {
                sent.add(speed);
            }
            command.initialize();
        }

        void drive(int loops) {
            for (int i = 0; i < loops; i++) {
                command.execute();
                sent.add(drive.lastCommand.vx);
                double wanted = sent.remove();
                velocity += Math.clamp(wanted - velocity, -GRIP_MPS2 * DT, GRIP_MPS2 * DT);
                x += velocity * DT;
                farthest = Math.max(farthest, x);
                drive.pose = pose(x, 0.0, 0.0);
                drive.fieldVelocities = new ChassisVelocities(velocity, 0.0, 0.0);
            }
        }

        /** Drives until settled; how far past the target it went on the way, meters. */
        double overshoot() {
            drive(300);
            double goal = target[0].getX();
            assertEquals(goal, x, CONFIG.positionToleranceMeters() + 0.005, "settles on the target");
            return farthest - goal;
        }
    }

    private static double overshoot(double distance, double speed) {
        return new LateRobot(distance, speed).overshoot();
    }

    @Test
    void aFastStartCloseToTheTargetStopsThere() {
        // At 3 m/s this robot needs 0.63 m to stop at full grip, so 0.7 m is close to the limit.
        for (double distance : new double[] {0.7, 1.0, 1.4, 2.0}) {
            double overshoot = overshoot(distance, 3.0);
            assertTrue(overshoot < 0.04, distance + " m away: overshoots " + overshoot + " m");
        }
    }

    @Test
    void tooCloseToStopItOvershootsNoMoreThanItMust() {
        // Coasting through the delay, then full-grip braking: 0.18 m + 0.45 m, from 0.5 m away.
        double unavoidable = 3.0 * RESPONSE_DELAY_SECS + 3.0 * 3.0 / (2.0 * GRIP_MPS2) - 0.5;
        double overshoot = overshoot(0.5, 3.0);
        assertTrue(overshoot < unavoidable + 0.02, "overshoots " + overshoot + " m");
    }

    @Test
    void aTargetThatJumpsTooCloseAlsoStopsThere() {
        // The robot is under way to a target 8 m off, with commands toward it still on their way to
        // the wheels, when the target jumps to just ahead of where the robot is by then. After 10, 25
        // and 50 loops from a standstill it does about 0.5, 1.5 and 3 m/s.
        for (int loops : new int[] {10, 25, 50}) {
            for (double distance : new double[] {0.7, 0.8, 1.0, 1.4}) {
                LateRobot robot = new LateRobot(8.0, 0.0);
                robot.drive(loops);
                assertTrue(robot.velocity > 0.4, "under way at " + robot.velocity + " m/s");
                robot.target[0] = pose(robot.x + distance, 0.0, 0.0);
                double overshoot = robot.overshoot();
                assertTrue(
                        overshoot < 0.04,
                        distance + " m away after " + loops + " loops: overshoots " + overshoot + " m");
            }
        }
    }

    // --- Lost readings -----------------------------------------------------------------------

    @Test
    void aLostPositionStopsAndEndsBothKindsOfCommandWithoutArriving() {
        for (boolean finishAtGoal : new boolean[] {true, false}) {
            for (double x : new double[] {0.0, 2.0}) { // under way, and on the target
                FakeDrive drive = FakeDrive.fresh();
                DriveToPose command =
                        command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, finishAtGoal);
                run(drive, command, 3);
                drive.pose = pose(x, 0.0, 0.0);
                drive.positionLost = true;
                command.execute();
                assertEquals(3, drive.runVelocityCalls, "no more driving");
                assertEquals(1, drive.stopCalls);
                assertTrue(command.isFinished());
                assertFalse(command.atGoal());
                command.end(false);
                assertFalse(command.atGoal(), "what a next step asks");
            }
        }
    }

    /** A missing speed reads as zero, which would look like standing on the target. */
    @Test
    void aSpeedThatIsNotMeasuredIsNotArrived() {
        FakeDrive drive = FakeDrive.fresh();
        DriveToPose command = command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true);
        drive.pose = pose(2.0, 0.0, 0.0);
        drive.velocityMeasured = false;
        assertFalse(command.atGoal());
        assertFalse(command.isFinished(), "one missing reading does not end it either");
        drive.velocityMeasured = true;
        assertTrue(command.isFinished());
    }

    // --- end ---------------------------------------------------------------------------------

    @Test
    void endStopsTheDriveWhetherOrNotInterrupted() {
        FakeDrive drive = FakeDrive.fresh();
        DriveToPose command = command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true);

        command.end(false);
        assertEquals(1, drive.stopCalls);
        command.end(true);
        assertEquals(2, drive.stopCalls);
        assertNull(drive.lastCommand, "end stops through stop(), not a velocity command");
        assertEquals(0, drive.runVelocityCalls);
    }

    @Test
    void executeSendsExactlyOneVelocityCommandPerLoopAndDoesNotStop() {
        FakeDrive drive = FakeDrive.fresh();
        DriveToPose command = command(drive, new Pose2d[] {pose(2.0, 0.0, 0.0)}, true);
        run(drive, command, 3);
        assertNotNull(drive.lastCommand);
        assertEquals(3, drive.runVelocityCalls);
        assertEquals(0, drive.stopCalls);
    }

    /** Only the two translation limits change; each other component is compared by name. */
    @Test
    void withTranslationLimitsChangesOnlyTheTwoTranslationLimits() {
        DriveToPose.Config d = DriveToPose.Config.defaults();
        DriveToPose.Config c = d.withTranslationLimits(1.0, 1.5);

        assertEquals(1.0, c.driveMaxVelocity());
        assertEquals(1.5, c.driveMaxAcceleration());
        assertEquals(d.driveKp(), c.driveKp());
        assertEquals(d.driveKd(), c.driveKd());
        assertEquals(d.thetaKp(), c.thetaKp());
        assertEquals(d.thetaKd(), c.thetaKd());
        assertEquals(d.thetaMaxVelocity(), c.thetaMaxVelocity());
        assertEquals(d.thetaMaxAcceleration(), c.thetaMaxAcceleration());
        assertEquals(d.positionToleranceMeters(), c.positionToleranceMeters());
        assertEquals(d.angleToleranceRad(), c.angleToleranceRad());
        assertEquals(d.ffMinRadiusMeters(), c.ffMinRadiusMeters());
        assertEquals(d.ffMaxRadiusMeters(), c.ffMaxRadiusMeters());
        assertEquals(d.thetaFfMinErrorRad(), c.thetaFfMinErrorRad());
        assertEquals(d.thetaFfMaxErrorRad(), c.thetaFfMaxErrorRad());
        assertEquals(d.retargetThresholdMeters(), c.retargetThresholdMeters());
        assertEquals(d.finishSpeedToleranceMps(), c.finishSpeedToleranceMps());
        assertEquals(d.finishOmegaToleranceRadPerSec(), c.finishOmegaToleranceRadPerSec());
    }

    /** A config whose 17 values are all different from each other and from defaults(). */
    private static DriveToPose.Config distinctConfig() {
        return new DriveToPose.Config(
                1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7);
    }

    @Test
    void withTranslationLimitsCopiesEveryOtherValueFromTheReceiverAndLeavesItAlone() {
        DriveToPose.Config o = distinctConfig();
        DriveToPose.Config c = o.withTranslationLimits(0.5, 0.7);

        assertEquals(0.5, c.driveMaxVelocity());
        assertEquals(0.7, c.driveMaxAcceleration());
        assertEquals(o.driveKp(), c.driveKp());
        assertEquals(o.driveKd(), c.driveKd());
        assertEquals(o.thetaKp(), c.thetaKp());
        assertEquals(o.thetaKd(), c.thetaKd());
        assertEquals(o.thetaMaxVelocity(), c.thetaMaxVelocity());
        assertEquals(o.thetaMaxAcceleration(), c.thetaMaxAcceleration());
        assertEquals(o.positionToleranceMeters(), c.positionToleranceMeters());
        assertEquals(o.angleToleranceRad(), c.angleToleranceRad());
        assertEquals(o.ffMinRadiusMeters(), c.ffMinRadiusMeters());
        assertEquals(o.ffMaxRadiusMeters(), c.ffMaxRadiusMeters());
        assertEquals(o.thetaFfMinErrorRad(), c.thetaFfMinErrorRad());
        assertEquals(o.thetaFfMaxErrorRad(), c.thetaFfMaxErrorRad());
        assertEquals(o.retargetThresholdMeters(), c.retargetThresholdMeters());
        assertEquals(o.finishSpeedToleranceMps(), c.finishSpeedToleranceMps());
        assertEquals(o.finishOmegaToleranceRadPerSec(), c.finishOmegaToleranceRadPerSec());

        assertEquals(1.3, o.driveMaxVelocity(), "the receiver's own limits are unchanged");
        assertEquals(1.4, o.driveMaxAcceleration(), "the receiver's own limits are unchanged");
    }

    @Test
    void withTranslationLimitsRejectsLimitsThatAreNotFiniteAndAboveZero() {
        DriveToPose.Config d = distinctConfig();
        double inf = Double.POSITIVE_INFINITY;
        double[] bad = {0.0, -1.0, Double.NaN, inf, Double.NEGATIVE_INFINITY};
        for (double value : bad) {
            assertThrows(IllegalArgumentException.class, () -> d.withTranslationLimits(value, 1.0));
            assertThrows(IllegalArgumentException.class, () -> d.withTranslationLimits(1.0, value));
        }
    }
}
