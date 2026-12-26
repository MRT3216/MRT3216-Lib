// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.Arrays;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.OdometryGuard.Reject;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.AlertSim;
import org.wpilib.system.RobotController;

/**
 * {@link OdometryGuard}, alone and inside {@link SwerveDrive}: modules that freeze, drop to zero,
 * reboot or come back must not move the robot on the map (issue #56).
 */
class OdometryGuardTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double MAX_SPEED = 4.0;
    private static final double SAMPLE_SECS = 0.004;
    private static final int SAMPLES_PER_LOOP = 5;
    private static final Translation2d[] MODULES = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)
    };

    /** A module that rolls as told, with faults a test can switch on. */
    private static final class FakeModuleIO implements ModuleIO {
        /** Where the wheel really is, and what it reports (a reboot shifts the report). */
        double trueMeters = 0.0;
        double reportOffsetMeters = 0.0;
        double turnRad = 0.0;
        boolean answering = true;
        /** Whether it is only late while it does not answer. */
        boolean late = false;
        /** An older log, or a module without real motors, does not say. */
        boolean saysLate = true;
        /** The first sample of a loop that has data again, for a motor that comes back mid-loop. */
        int firstGoodSample = 0;
        /** What a module that does not answer reports: its last value, or zero. */
        boolean reportZero = false;
        double frozenMeters = 0.0;
        double[] timestamps = {};
        double[] positions = {};
        boolean[] valid = {};

        double reported(boolean answered) {
            if (!answered) {
                return reportZero ? 0.0 : frozenMeters;
            }
            frozenMeters = trueMeters + reportOffsetMeters;
            return frozenMeters;
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true; // debounced, so still true early in an outage
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.odometryValid = valid;
            inputs.odometryLate = new boolean[saysLate ? valid.length : 0];
            for (int i = 0; i < inputs.odometryLate.length; i++) {
                inputs.odometryLate[i] = late && !valid[i];
            }
            inputs.odometryTimestamps = timestamps;
            inputs.odometryDrivePositionsRad =
                    Arrays.stream(positions).map(meters -> meters / WHEEL_RADIUS).toArray();
            inputs.odometryTurnPositions = new Rotation2d[positions.length];
            Arrays.fill(inputs.odometryTurnPositions, new Rotation2d(turnRad));
            inputs.turnPosition = new Rotation2d(turnRad);
        }
    }

    private static final class FakeGyroIO implements GyroIO {
        boolean connected = true;
        double yawRad = 0.0;

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = connected;
            inputs.odometryYawPositions = new Rotation2d[connected ? SAMPLES_PER_LOOP : 0];
            Arrays.fill(inputs.odometryYawPositions, new Rotation2d(yawRad));
            inputs.odometryYawTimestamps = new double[inputs.odometryYawPositions.length];
        }
    }

    private final FakeGyroIO gyro = new FakeGyroIO();
    private final FakeModuleIO[] io = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private final SwerveDrive drive = new SwerveDrive(config(), gyro, io[0], io[1], io[2], io[3]);
    private double clock = 0.0;
    /** One per loop: the samples of a loop were all taken before it began. */
    private double loopStart = 0.0;

    /** Leaves no drive behind for the next test class to run. */
    @AfterEach
    void unregisterTheDrive() {
        CommandScheduler.getInstance().unregisterSubsystem(drive);
    }

    /** Rolls every wheel at {@code metersPerSec} for {@code seconds}, five samples a loop. */
    private void roll(double metersPerSec, double seconds) {
        int loops = (int) Math.round(seconds / (SAMPLE_SECS * SAMPLES_PER_LOOP));
        for (int loop = 0; loop < loops; loop++) {
            double[] timestamps = new double[SAMPLES_PER_LOOP];
            for (FakeModuleIO module : io) {
                module.positions = new double[SAMPLES_PER_LOOP];
                module.valid = new boolean[SAMPLES_PER_LOOP];
            }
            for (int i = 0; i < SAMPLES_PER_LOOP; i++) {
                clock += SAMPLE_SECS;
                timestamps[i] = clock;
                for (FakeModuleIO module : io) {
                    module.trueMeters += metersPerSec * SAMPLE_SECS;
                    module.valid[i] = module.answering && i >= module.firstGoodSample;
                    module.positions[i] = module.reported(module.valid[i]);
                }
            }
            for (FakeModuleIO module : io) {
                module.timestamps = timestamps;
            }
            loopStart = clock + 0.001;
            drive.periodic();
        }
    }

    /** The first sample sets the starting positions; then the pose starts at the origin. */
    private void start() {
        roll(0.0, 0.02);
        drive.setPose(Pose2d.ZERO);
    }

    @Test
    void normalDrivingIsUnchanged() {
        start();
        roll(3.0, 1.0);
        assertEquals(3.0, drive.getPose().getX(), 1e-6);
        assertEquals(0.0, drive.getPose().getY(), 1e-6);
    }

    @Test
    void aDeadModuleDoesNotShortenTheDrive() {
        start();
        io[1].answering = false;
        roll(2.0, 2.0);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);
    }

    @Test
    void twoDeadModulesStillLeaveEnough() {
        start();
        io[0].answering = false;
        io[3].answering = false;
        roll(2.0, 2.0);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
    }

    @Test
    void aDeadModuleDoesNotTurnTheRobotWhenTheGyroIsOut() {
        start();
        gyro.connected = false;
        io[1].answering = false;
        roll(2.0, 2.0);
        assertEquals(0.0, drive.getRotation().getDegrees(), 0.1);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
    }

    /** With the gyro out the heading comes from the wheels: a real turn must show, and only that. */
    @Test
    void aTurnWithTheGyroOutAndAModuleDeadIsStillMeasured() {
        for (int i = 0; i < io.length; i++) {
            // Each wheel at right angles to its arm: positive speed turns the robot left in place.
            io[i].turnRad = Math.atan2(MODULES[i].getX(), -MODULES[i].getY());
        }
        gyro.connected = false;
        start();
        io[1].answering = false;
        double turnRadPerSec = 1.0;
        roll(turnRadPerSec * MODULES[0].getNorm(), 1.5);
        assertEquals(1.5, drive.getRotation().getRadians(), 0.01);
        assertEquals(0.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);

        roll(-turnRadPerSec * MODULES[0].getNorm(), 1.0);
        assertEquals(0.5, drive.getRotation().getRadians(), 0.01);
    }

    @Test
    void aModuleThatComesBackIsUsedAgainWithNoJump() {
        start();
        roll(2.0, 0.5);
        io[2].answering = false;
        roll(2.0, 1.0);
        io[2].answering = true;
        roll(2.0, 0.5);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);

        // Only modules 1 and 2 left: module 2 must be one that counts again.
        io[0].answering = false;
        io[3].answering = false;
        roll(2.0, 1.0);
        assertEquals(6.0, drive.getPose().getX(), 0.02);
    }

    /** A CANivore that loses its link: everything reads zero for 1.3 s, then comes back. */
    @Test
    void anAllZeroBurstHoldsThePosition() {
        start();
        roll(3.0, 2.0);
        for (FakeModuleIO module : io) {
            module.answering = false;
            module.reportZero = true;
        }
        roll(0.0, 1.3);
        assertEquals(6.0, drive.getPose().getX(), 0.05);
        for (FakeModuleIO module : io) {
            module.answering = true;
        }
        roll(3.0, 1.0);
        assertEquals(9.0, drive.getPose().getX(), 0.05);
    }

    /** The same burst while the motors still claim to answer: the jumps themselves are rejected. */
    @Test
    void aBurstOfZerosThatLooksHealthyIsRejectedAsAJump() {
        start();
        roll(3.0, 2.0);
        for (FakeModuleIO module : io) {
            module.reportOffsetMeters = -module.trueMeters;
        }
        roll(0.0, 1.3);
        assertEquals(6.0, drive.getPose().getX(), 0.05, "the jump to zero moved the robot");
        for (FakeModuleIO module : io) {
            module.reportOffsetMeters = 0.0;
        }
        roll(3.0, 1.0);
        assertEquals(9.0, drive.getPose().getX(), 0.05);
    }

    /**
     * The motors come back in the middle of a loop. Its first samples are still zeros: were they
     * taken as good, the step from zero to the real 0.1 m would count as travel.
     */
    @Test
    void motorsThatComeBackMidLoopDoNotMoveTheRobot() {
        start();
        roll(1.0, 0.1);
        for (FakeModuleIO module : io) {
            module.answering = false;
            module.reportZero = true;
        }
        roll(0.0, 0.1);
        for (FakeModuleIO module : io) {
            module.answering = true;
            module.firstGoodSample = 3;
        }
        roll(0.0, 0.02);
        for (FakeModuleIO module : io) {
            module.firstGoodSample = 0;
        }
        roll(0.0, 0.1);
        assertEquals(0.1, drive.getPose().getX(), 0.005);
    }

    @Test
    void theAlertIsOnOnlyWhileThePositionHolds() {
        assertFalse(isHeldAlertOn());
        start(); // the first sample only sets the baselines
        assertFalse(isHeldAlertOn(), "no alert from starting up");
        io[0].answering = false;
        io[1].answering = false;
        roll(1.0, 0.1);
        assertFalse(isHeldAlertOn(), "two good modules are enough");
        io[2].answering = false;
        roll(1.0, 0.1);
        assertTrue(isHeldAlertOn());
        for (FakeModuleIO module : io) {
            module.answering = true;
        }
        roll(1.0, 0.1);
        assertFalse(isHeldAlertOn(), "clears when the modules are back");
    }

    private static boolean isHeldAlertOn() {
        return isAlertOn("Too few swerve modules");
    }

    private static boolean isLossyAlertOn() {
        return isAlertOn("Swerve modules keep missing messages");
    }

    private static boolean isAlertOn(String start) {
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.text.startsWith(start));
    }

    /** One module drops out in every loop: the others stand in, but a little is lost each time. */
    @Test
    void modulesThatKeepMissingMessagesRaiseAnAlert() {
        start();
        roll(2.0, 0.2);
        assertFalse(isLossyAlertOn());
        io[2].late = true;
        io[2].firstGoodSample = 2;
        roll(2.0, 0.22);
        assertFalse(isLossyAlertOn(), "eleven times");
        roll(2.0, 0.02);
        assertTrue(isLossyAlertOn(), "twelve times");
        assertFalse(isHeldAlertOn(), "the position still moves");
        io[2].firstGoodSample = 0;
        roll(2.0, 1.2);
        assertFalse(isLossyAlertOn(), "goes out by itself");
    }

    @Test
    void aRebootedDriveMotorRestartsWithNoJump() {
        start();
        roll(2.0, 1.0);
        io[0].reportOffsetMeters = -io[0].trueMeters;
        roll(2.0, 1.0);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);
    }

    /** A late frame makes the drive give newer corrections again: none from before the reset. */
    @Test
    void aPoseResetForgetsEarlierVisionCorrections() {
        RobotController.setTimeSource(() -> Math.round(loopStart * 1e9)); // as AdvantageKit does
        try {
            start();
            roll(0.0, 1.0);
            Matrix<N3, N1> trusted = VecBuilder.fill(0.01, 0.01, Double.POSITIVE_INFINITY);
            drive.addVisionMeasurement(new Pose2d(5.0, 3.0, Rotation2d.ZERO), clock - 0.02, trusted);
            assertTrue(drive.getPose().getX() > 1.0, "vision reaches the pose: " + drive.getPose());

            drive.setPose(Pose2d.ZERO);
            double resetTime = clock;
            for (FakeModuleIO module : io) {
                module.timestamps = new double[0];
            }
            drive.periodic(); // the rest of that loop, had the reset come before the drive's part
            roll(0.0, 0.1);
            // Taken before the reset, and only here now.
            drive.addVisionMeasurement(new Pose2d(5.0, 3.0, Rotation2d.ZERO), resetTime - 0.05, trusted);
            // In the last loop before the reset, after its newest sample.
            drive.addVisionMeasurement(new Pose2d(5.0, 3.0, Rotation2d.ZERO), resetTime + 0.004, trusted);
            assertEquals(0.0, drive.getPose().getX(), 1e-6);
            assertEquals(0.0, drive.getPose().getY(), 1e-6);
            // Taken after it, this one counts, and brings back nothing from before.
            drive.addVisionMeasurement(new Pose2d(0.0, 1.0, Rotation2d.ZERO), clock - 0.02, trusted);
            assertEquals(0.0, drive.getPose().getX(), 1e-6);
            assertTrue(drive.getPose().getY() > 0.2, "vision still works: " + drive.getPose());
        } finally {
            RobotController.setTimeSource(RobotController::getMonotonicTime);
        }
    }

    @Test
    void aPoseResetDuringAnOutageHolds() {
        start();
        io[3].answering = false;
        roll(2.0, 1.0);
        drive.setPose(new Pose2d(1.0, 2.0, Rotation2d.ZERO));
        assertEquals(1.0, drive.getPose().getX(), 1e-9);
        roll(2.0, 1.0);
        assertEquals(3.0, drive.getPose().getX(), 0.02);
        assertEquals(2.0, drive.getPose().getY(), 0.02);
    }

    /** The whole bus pauses for two loops. The gyro is out, so the heading comes from the wheels too. */
    @Test
    void aShortPauseOfAllModulesLosesNoDistanceAndNoTurn() {
        for (int i = 0; i < io.length; i++) {
            io[i].turnRad = Math.atan2(MODULES[i].getX(), -MODULES[i].getY());
        }
        gyro.connected = false;
        double arm = MODULES[0].getNorm();
        start();
        roll(2.0 * arm, 0.2);
        assertEquals(0.4, drive.getRotation().getRadians(), 0.01);
        for (int round = 0; round < 3; round++) {
            boolean late = round == 0;
            double before = drive.getRotation().getRadians();
            for (FakeModuleIO module : io) {
                module.answering = false;
                module.late = late;
                module.saysLate = round != 2;
            }
            roll(2.0 * arm, 0.04);
            assertEquals(before, drive.getRotation().getRadians(), 1e-6, "nothing moves in the pause");
            assertEquals(!late, isHeldAlertOn(), "the alert is for lost distance only");
            for (FakeModuleIO module : io) {
                module.answering = true;
            }
            roll(2.0 * arm, 0.1);
            double lost = late ? 0.0 : 2.0 * (0.04 + SAMPLE_SECS); // dead ones start over
            assertEquals(before + 2.0 * 0.14 - lost, drive.getRotation().getRadians(), 1e-3);
        }
    }

    /** What was driven before the reset is already in the new pose. */
    @Test
    void aPoseResetInAPauseBringsNothingFromBeforeIt() {
        start();
        roll(2.0, 0.2);
        for (FakeModuleIO module : io) {
            module.answering = false;
            module.late = true;
        }
        roll(2.0, 0.02);
        drive.setPose(Pose2d.ZERO);
        for (FakeModuleIO module : io) {
            module.answering = true;
        }
        roll(2.0, 0.1);
        // The first sample only starts anew
        assertEquals(2.0 * (0.1 - SAMPLE_SECS), drive.getPose().getX(), 1e-3);
    }

    /** The same driving straight, forward and with every wheel running backwards. */
    @Test
    void aShortPauseWhileDrivingStraightLosesNoDistance() {
        start();
        double driven = 0.0;
        for (int round = 0; round < 4; round++) {
            boolean backwards = round % 2 == 1;
            roll(0.0, 0.1);
            for (FakeModuleIO module : io) {
                module.turnRad = backwards ? Math.PI : 0.0;
            }
            roll(0.0, 0.1);
            roll(backwards ? -2.0 : 2.0, 0.1);
            for (FakeModuleIO module : io) {
                module.answering = false;
                module.late = true;
            }
            roll(backwards ? -2.0 : 2.0, 0.04);
            assertEquals(driven + 0.2, drive.getPose().getX(), 1e-6, "nothing moves in the pause");
            for (FakeModuleIO module : io) {
                module.answering = true;
            }
            roll(backwards ? -2.0 : 2.0, 0.1);
            driven += 2.0 * 0.24;
            assertEquals(driven, drive.getPose().getX(), 1e-6);
            assertEquals(0.0, drive.getPose().getY(), 1e-6);
        }
    }

    // --- The guard alone ----------------------------------------------------------------------

    private static SwerveModulePosition[] positions(double meters) {
        SwerveModulePosition[] out = new SwerveModulePosition[4];
        Arrays.setAll(out, i -> new SwerveModulePosition(meters, Rotation2d.ZERO));
        return out;
    }

    private static final boolean[] ALL = {true, true, true, true};
    private static final boolean[] NEVER_LATE = new boolean[4];

    @Test
    void theMissingModuleGetsTheMotionOfATurningRobot() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NEVER_LATE, positions(0.0));
        // Robot motion: 1 cm forward, 0.5 cm left and 0.02 rad counterclockwise.
        double dTheta = 0.02;
        SwerveModulePosition[] raw = new SwerveModulePosition[4];
        Translation2d[] expected = new Translation2d[4];
        for (int i = 0; i < 4; i++) {
            expected[i] =
                    new Translation2d(
                            0.01 - dTheta * MODULES[i].getY(), 0.005 + dTheta * MODULES[i].getX());
            raw[i] =
                    new SwerveModulePosition(
                            expected[i].getNorm(),
                            new Rotation2d(Math.atan2(expected[i].getY(), expected[i].getX())));
        }
        raw[2] = new SwerveModulePosition(0.0, Rotation2d.ZERO); // frozen
        guard.update(0.02, new boolean[] {true, true, false, true}, NEVER_LATE, raw);

        assertEquals(dTheta, guard.headingChangeRad(), 1e-9);
        SwerveModulePosition filled = guard.positions()[2];
        assertEquals(expected[2].getNorm(), filled.distance, 1e-9);
        assertEquals(Math.atan2(expected[2].getY(), expected[2].getX()), filled.angle.getRadians(), 1e-9);
        assertEquals(Reject.NOT_ANSWERING, guard.reject(2));
        assertEquals(1, guard.rejectCount(2));
        assertFalse(guard.isHolding());
    }

    @Test
    void aReadingThatIsNotARealNumberNeverReachesTheEstimator() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NEVER_LATE, positions(0.0));
        SwerveModulePosition[] raw = positions(0.01);
        raw[0] = new SwerveModulePosition(Double.NaN, Rotation2d.ZERO);
        guard.update(0.02, ALL, NEVER_LATE, raw);
        assertEquals(Reject.NOT_FINITE, guard.reject(0));
        assertEquals(0.01, guard.positions()[0].distance, 1e-9);
        guard.update(0.04, ALL, NEVER_LATE, positions(0.02)); // the good reading after it is only a baseline
        assertEquals(Reject.NEW_BASELINE, guard.reject(0));
        guard.update(0.06, ALL, NEVER_LATE, positions(0.03));
        assertEquals(Reject.NONE, guard.reject(0));
        assertEquals(0.03, guard.positions()[0].distance, 1e-9);
    }

    @Test
    void aBadAngleIsLeftOutToo() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NEVER_LATE, positions(0.0));
        SwerveModulePosition[] raw = positions(0.01);
        raw[1] = new SwerveModulePosition(0.01, new Rotation2d(Double.NaN));
        guard.update(0.02, ALL, NEVER_LATE, raw);
        assertEquals(Reject.NOT_FINITE, guard.reject(1));
        assertEquals(0.01, guard.positions()[1].distance, 1e-9);
    }

    @Test
    void aJumpIsCountedOnceAndABaselineIsNot() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NEVER_LATE, positions(0.0));
        assertEquals(Reject.NEW_BASELINE, guard.reject(3));
        assertEquals(0, guard.rejectCount(3), "a first reading is not a bad one");
        SwerveModulePosition[] raw = positions(0.01);
        raw[3] = new SwerveModulePosition(-5.0, Rotation2d.ZERO);
        guard.update(0.02, ALL, NEVER_LATE, raw);
        assertEquals(Reject.JUMP, guard.reject(3));
        assertEquals(1, guard.rejectCount(3));
        assertEquals(0.01, guard.positions()[3].distance, 1e-9);
        raw = positions(0.02);
        raw[3] = new SwerveModulePosition(-4.99, Rotation2d.ZERO);
        guard.update(0.04, ALL, NEVER_LATE, raw);
        assertEquals(Reject.NONE, guard.reject(3));
        assertEquals(1, guard.rejectCount(3));
    }

    /** The fewest modules that can do it, on a robot that turns in place. */
    @Test
    void twoGoodModulesGiveTheTurn() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NEVER_LATE, positions(0.0));
        double dTheta = 0.02;
        SwerveModulePosition[] raw = positions(0.0);
        for (int i = 0; i < 2; i++) {
            Translation2d arm = MODULES[i];
            raw[i] =
                    new SwerveModulePosition(
                            dTheta * arm.getNorm(),
                            new Rotation2d(Math.atan2(arm.getX(), -arm.getY())));
        }
        guard.update(0.02, new boolean[] {true, true, false, false}, NEVER_LATE, raw);
        assertFalse(guard.isHolding());
        assertEquals(dTheta, guard.headingChangeRad(), 1e-9);
        for (int i = 2; i < 4; i++) {
            assertEquals(dTheta * MODULES[i].getNorm(), guard.positions()[i].distance, 1e-9);
        }
    }

    @Test
    void aLongGapBetweenSamplesAllowsTheTravelThatFitsIt() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NEVER_LATE, positions(0.0));
        guard.update(0.2, ALL, NEVER_LATE, positions(0.8)); // 4 m/s through a 0.2 s stall
        assertEquals(0.8, guard.positions()[0].distance, 1e-9);
    }

    @Test
    void fewerThanTwoGoodModulesHold() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NEVER_LATE, positions(0.0));
        guard.update(0.02, new boolean[] {true, false, false, false}, NEVER_LATE, positions(0.05));
        assertTrue(guard.isHolding());
        assertEquals(0.0, guard.positions()[0].distance, 1e-9);
        assertEquals(0.0, guard.headingChangeRad(), 0.0);
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(MODULES[0]),
                module(MODULES[1]),
                module(MODULES[2]),
                module(MODULES[3]),
                MAX_SPEED,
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
            module(Translation2d location) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = location.getX();
        m.LocationY = location.getY();
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }

    // --- A pause of the bus -------------------------------------------------------------------

    /**
     * Four wheels at speeds and angles that fit one motion of the robot, forward, left and turning. A wheel
     * may run backwards, as half of them do on a robot: a module reverses rather than turn half around.
     */
    private static final class Rolling {
        static final double FORWARD = 2.5;
        static final double LEFT = 1.0;
        static final double TURN = 1.5;
        static final SwerveDriveKinematics KINEMATICS = new SwerveDriveKinematics(MODULES);
        final OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        final int backwards; // one bit for each module
        double time = 0.0;
        double turned = 0.0;
        /** How the guard's positions moved the robot, as the pose estimator sees it. */
        double forward = 0.0;

        double left = 0.0;
        double turnedByWheels = 0.0;

        double sampleSecs = SAMPLE_SECS;
        /** A module that dies restarts, and then counts from somewhere else: too near to look like a jump. */
        final double[] restartedBy = new double[4];

        Rolling() {
            this(0b0110);
        }

        Rolling(int backwards) {
            this.backwards = backwards;
        }

        /** The next sample: one character for each module, g good, l late, d dead, n not a number. */
        void sample(String modules) {
            time += sampleSecs;
            boolean[] answering = new boolean[4];
            boolean[] late = new boolean[4];
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            for (int i = 0; i < 4; i++) {
                char state = modules.charAt(i);
                answering[i] = state == 'g' || state == 'n';
                restartedBy[i] += state == 'd' ? 0.01 : 0.0;
                late[i] = state == 'l';
                // What a module that does not answer reports must not matter: here nonsense
                raw[i] =
                        state == 'g'
                                ? new SwerveModulePosition(
                                        at(i, time).distance + restartedBy[i], at(i, time).angle)
                                : new SwerveModulePosition(state == 'n' ? Double.NaN : 77.0, Rotation2d.ZERO);
            }
            SwerveModulePosition[] before = guard.positions();
            guard.update(time, answering, late, raw);
            turned += guard.headingChangeRad();
            Twist2d moved = KINEMATICS.toTwist2d(before, guard.positions());
            forward += moved.dx;
            left += moved.dy;
            turnedByWheels += moved.dtheta;
        }

        SwerveModulePosition at(int module, double time) {
            double x = FORWARD - TURN * MODULES[module].getY();
            double y = LEFT + TURN * MODULES[module].getX();
            boolean reversed = (backwards >> module & 1) == 1;
            return new SwerveModulePosition(
                    (reversed ? -1.0 : 1.0) * Math.hypot(x, y) * time,
                    new Rotation2d(Math.atan2(y, x) + (reversed ? Math.PI : 0.0)));
        }

        /** How long a time of driving is missing, seconds. */
        double missingSecs() {
            double secs = forward / FORWARD;
            assertEquals(LEFT * secs, left, 1e-9, "left");
            assertEquals(TURN * secs, turnedByWheels, 1e-9, "turned by the wheels");
            assertEquals(TURN * secs, turned, 1e-9, "turned");
            return time - sampleSecs - secs;
        }

        void assertNothingLost(String what) {
            assertEquals(0.0, missingSecs(), 1e-9, what);
            assertFalse(guard.isHolding(), what);
        }
    }

    /**
     * Every module good, late or dead in each of three samples, in every order, and every 37th order of
     * four samples. Without looking back, a sample counts when two modules are good that were good in the
     * one before, and else its time is lost. The guard never loses more than that, and nothing in a pause
     * that begins and ends for all at once.
     */
    @Test
    void whateverIsLateOrDiesNoMoreIsLostThanWithoutLookingBack() {
        int better = 0;
        for (int order = 0; order < 81 * 81 * 81 * 81; order += order < 81 * 81 * 81 ? 1 : 37) {
            Rolling robot = new Rolling(order * 7 % 16); // every mix of wheels that run backwards
            robot.sample("gggg");
            robot.sample("gggg");
            String before = "gggg";
            StringBuilder all = new StringBuilder();
            boolean said = false;
            int lost = 0;
            boolean allAlike = true;
            int rest = order;
            for (int sample = 0; sample < 6; sample++) {
                char[] now = new char[4];
                int both = 0;
                for (int i = 0; i < 4; i++) {
                    now[i] = sample < 4 ? "gld".charAt(rest % 3) : 'g'; // then everyone is back
                    rest /= sample < 4 ? 3 : 1;
                    both += now[i] == 'g' && before.charAt(i) == 'g' ? 1 : 0;
                    allAlike &= now[i] == now[0] && now[i] != 'd';
                }
                lost += both >= 2 ? 0 : 1;
                before = new String(now);
                all.append(before).append(' ');
                robot.sample(before);
                said |= robot.guard.isHolding();
            }
            assertEquals(robot.missingSecs() > 1e-9, said, all + "lost, and said so");
            double limit = allAlike ? 0.0 : lost * SAMPLE_SECS;
            assertTrue(robot.missingSecs() < limit + 1e-9, all + "lost " + robot.missingSecs());
            assertTrue(robot.missingSecs() > -1e-9, all + "counted twice");
            better += robot.missingSecs() < lost * SAMPLE_SECS - 1e-9 ? 1 : 0;
        }
        assertTrue(better > 0);
    }

    /** As long as readings can be late, and no longer: then the position holds, and says so. */
    @Test
    void aPauseMayLastSixtyMilliseconds() {
        for (double sampleSecs : new double[] {0.0041, 0.011}) { // no whole number of them is 60 ms
            int longest = (int) (0.06 / sampleSecs);
            for (int late = 1; late <= 2 * longest; late++) {
                Rolling robot = new Rolling();
                robot.sampleSecs = sampleSecs;
                robot.sample("gggg");
                robot.sample("gggg");
                for (int i = 1; i <= late; i++) {
                    robot.sample("llll");
                    boolean waits = i <= longest;
                    assertEquals(!waits, robot.guard.isHolding(), i + " late samples");
                    assertEquals(waits ? Reject.LATE : Reject.NOT_ANSWERING, robot.guard.reject(2));
                    long bad = Math.max(0, i - longest); // late is not a bad reading
                    assertEquals(bad, robot.guard.rejectCount(2));
                }
                robot.sample("gggg");
                robot.sample("gggg");
                // Lost: the pause, and the sample after it that only starts anew
                double lost = late < longest ? 0.0 : (late + 1) * sampleSecs;
                assertEquals(lost, robot.missingSecs(), 1e-9, late + " late samples");
                assertFalse(robot.guard.isHolding());
            }
        }
    }

    /** With too few modules left to know the motion, there is nothing to wait for. */
    @Test
    void itWaitsOnlyForModulesThatCanMakeItTwo() {
        for (String now : new String[] {"lddd", "gddd", "dddd", "nlnd", "nngd"}) {
            Rolling robot = new Rolling();
            robot.sample("gggg");
            robot.sample("gggg");
            robot.sample(now);
            assertTrue(robot.guard.isHolding(), now);
        }
        for (String now : new String[] {"lldd", "gldd", "nlgd", "nlln"}) {
            Rolling robot = new Rolling();
            robot.sample("gggg");
            robot.sample("gggg");
            robot.sample(now);
            assertFalse(robot.guard.isHolding(), now);
            robot.sample("gggg");
            robot.assertNothingLost(now);
        }
        // A late module that never counted has nothing to go on from
        Rolling robot = new Rolling();
        robot.sample("gddd");
        robot.sample("glll");
        assertTrue(robot.guard.isHolding());
    }

    /** One module was out when the pause began. It and one other are back; two may be late or dead. */
    @Test
    void whenTwoAreBackNobodyWaitsForTheDead() {
        for (String then : new String[] {"ggdd", "ggll", "gggg"}) {
            Rolling robot = new Rolling();
            robot.sample("gggg");
            robot.sample("gggg");
            robot.sample("lggg");
            robot.sample("llll");
            robot.sample("llll");
            robot.sample("ggll"); // module 0 was not good before the pause: it can only start anew
            assertEquals(3 * SAMPLE_SECS, robot.missingSecs(), 1e-9);
            robot.sample("ggll");
            assertEquals(3 * SAMPLE_SECS, robot.missingSecs(), 1e-9, "the two that are back go on alone");
            robot.sample(then);
            // The others were only late: with them the whole pause is known after all
            double lost = then.equals("gggg") ? 0.0 : 3 * SAMPLE_SECS;
            assertEquals(lost, robot.missingSecs(), 1e-9, then);
            // Given up only once the other two are known to be dead, and then said once
            assertEquals(then.equals("ggdd"), robot.guard.isHolding(), then);
            robot.sample(then);
            assertFalse(robot.guard.isHolding(), then);
            if (then.equals("gggg")) {
                robot.assertNothingLost("the turn was not counted twice either");
            }
        }
    }

    /** Two that miss one sample are counted again first; then the other two pause, and come back. */
    @Test
    void wheelsThatRunBackwardsInAPauseLoseNothing() {
        for (int backwards = 0; backwards < 16; backwards++) {
            Rolling robot = new Rolling(backwards);
            for (int i = 1; i < 19; i++) {
                robot.sample("gggg");
            }
            robot.sample("ggll");
            for (int i = 0; i < 6; i++) {
                robot.sample("llgg");
            }
            assertEquals(SAMPLE_SECS, robot.missingSecs(), 1e-9, "the other two count since their second");
            robot.sample("gggg");
            robot.assertNothingLost("backwards " + backwards);
        }
    }

    /** The same with wheels that steer meanwhile: close, as the angles are only known at the end. */
    @Test
    void wheelsThatRunBackwardsInACurveEndClose() {
        double speed = 4.5;
        double steering = 2.0; // radians a second
        for (int backwards = 0; backwards < 16; backwards++) {
            OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
            SwerveModulePosition[] before = guard.positions();
            Translation2d driven = Translation2d.ZERO;
            Translation2d truth = Translation2d.ZERO;
            for (int sample = 0; sample < 30; sample++) {
                double time = sample * SAMPLE_SECS;
                Rotation2d angle = new Rotation2d(steering * time);
                if (sample > 0) {
                    truth = truth.plus(new Translation2d(speed * SAMPLE_SECS, angle));
                }
                boolean firstOut = sample >= 20 && sample < 26;
                boolean secondOut = sample == 19;
                boolean[] late = {firstOut, firstOut, secondOut, secondOut};
                boolean[] answering = {!firstOut, !firstOut, !secondOut, !secondOut};
                SwerveModulePosition[] raw = new SwerveModulePosition[4];
                for (int i = 0; i < 4; i++) {
                    boolean reversed = (backwards >> i & 1) == 1;
                    raw[i] =
                            new SwerveModulePosition(
                                    (reversed ? -1.0 : 1.0) * speed * time,
                                    reversed ? angle.plus(Rotation2d.PI) : angle);
                }
                guard.update(1.0 + time, answering, late, raw);
                Twist2d moved = Rolling.KINEMATICS.toTwist2d(before, guard.positions());
                driven = driven.plus(new Translation2d(moved.dx, moved.dy));
                before = guard.positions();
            }
            assertEquals(0.0, driven.getDistance(truth), 0.005, "backwards " + backwards);
        }
    }

    /** What was counted before a reset in a pause is not taken off again after it. */
    @Test
    void aResetInAPauseForgetsWhatWasCountedInIt() {
        for (int backwards = 0; backwards < 16; backwards++) {
            Rolling robot = new Rolling(backwards);
            robot.sample("gggg");
            robot.sample("ggll");
            robot.sample("llgg");
            robot.sample("llgg");
            robot.sample("llgg");
            assertEquals(SAMPLE_SECS, robot.missingSecs(), 1e-9);
            robot.guard.forgetPause();
            robot.sample("gggg");
            assertEquals(SAMPLE_SECS, robot.missingSecs(), 1e-9, "goes on from there");
            robot.sample("llll");
            robot.sample("gggg");
            assertEquals(SAMPLE_SECS, robot.missingSecs(), 1e-9, "a new pause starts from nothing");
        }
    }

    /** One that died in a pause may have restarted: its old reading says nothing about the new one. */
    @Test
    void aModuleThatDiesInAPauseStartsAnew() {
        for (int module = 0; module < 4; module++) {
            for (boolean notANumber : new boolean[] {false, true}) {
                for (int lateAgain = 0; lateAgain < 3; lateAgain++) {
                    OdometryGuard guard = pausedAt(0.5, 1);
                    boolean[] answering = new boolean[4];
                    boolean[] late = {true, true, true, true};
                    late[module] = false;
                    answering[module] = notANumber;
                    SwerveModulePosition[] raw = positions(0.5);
                    raw[module] = new SwerveModulePosition(Double.NaN, Rotation2d.ZERO);
                    guard.update(1.008, answering, late, raw);
                    for (int i = 0; i < lateAgain; i++) {
                        guard.update(1.012 + i * SAMPLE_SECS, new boolean[4], ALL, positions(0.5));
                    }
                    raw = positions(0.5); // the robot stood still
                    raw[module] = new SwerveModulePosition(0.51, Rotation2d.ZERO);
                    guard.update(1.030, ALL, NEVER_LATE, raw);
                    assertEquals(Reject.NEW_BASELINE, guard.reject(module));
                    assertFalse(guard.isHolding());
                    for (SwerveModulePosition position : guard.positions()) {
                        assertEquals(0.0, position.distance, 1e-9);
                    }
                }
            }
        }
    }

    /** The reading thread can stall in a pause. What a wheel did in all that time nobody knows. */
    @Test
    void afterAStallInAPauseEveryoneStartsAnew() {
        for (double gap : new double[] {0.055, 0.065, 1.0}) {
            OdometryGuard guard = pausedAt(0.5, 1);
            SwerveModulePosition[] raw = positions(0.5);
            raw[1] = new SwerveModulePosition(0.7, Rotation2d.ZERO); // restarted: the robot stood still
            boolean[] two = {true, true, false, false};
            guard.update(1.0 + gap, two, new boolean[4], raw);
            assertEquals(gap < 0.06 ? Reject.NONE : Reject.NEW_BASELINE, guard.reject(1), "after " + gap);
        }
    }

    /** One of the two that are back jumped, but two others go on: their step counts, as without a pause. */
    @Test
    void aJumpAtTheEndOfAPauseDoesNotStopTheOthers() {
        for (double jump : new double[] {3.0, -3.0}) {
            OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
            boolean[] ab = {true, true, false, false};
            boolean[] cd = {false, false, true, true};
            guard.update(1.000, ab, cd, positions(0.500));
            guard.update(1.004, cd, ab, positions(0.510));
            guard.update(1.008, cd, ab, positions(0.520));
            SwerveModulePosition[] jumped = positions(0.530);
            jumped[1] = new SwerveModulePosition(jump, Rotation2d.ZERO);
            guard.update(1.012, ALL, NEVER_LATE, jumped);
            assertTrue(guard.isHolding(), "the first step of the pause is lost");
            assertEquals(0.020, guard.positions()[0].distance, 1e-9);
        }
    }

    /** What a pause cost is said once it is clear that it can't be made up for. */
    @Test
    void aPauseThatIsNotMadeUpForIsReported() {
        Rolling robot = new Rolling();
        robot.sample("ggdd");
        robot.sample("llgg");
        assertFalse(robot.guard.isHolding(), "may still be made up for");
        robot.sample("ddgg");
        assertTrue(robot.guard.isHolding(), "one step is lost");
        assertEquals(SAMPLE_SECS, robot.missingSecs(), 1e-9);
        robot.sample("ddgg");
        assertFalse(robot.guard.isHolding(), "only once");
    }

    /** Two are back, but one of them jumped. What the others counted in the pause stays. */
    @Test
    void aJumpAtTheEndOfAPauseKeepsWhatWasCountedInIt() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        boolean[] ab = {true, true, false, false};
        boolean[] cd = {false, false, true, true};
        guard.update(1.000, ab, cd, positions(0.500));
        guard.update(1.004, ab, cd, positions(0.510));
        guard.update(1.008, cd, ab, positions(0.520)); // the other two start here
        guard.update(1.012, cd, ab, positions(0.530));
        assertEquals(0.020, guard.positions()[0].distance, 1e-9);
        SwerveModulePosition[] jumped = positions(0.540);
        jumped[1] = new SwerveModulePosition(3.0, Rotation2d.ZERO);
        guard.update(1.016, ab, cd, jumped);
        assertEquals(Reject.NEW_BASELINE, guard.reject(1));
        assertTrue(guard.isHolding());
        assertEquals(0.020, guard.positions()[0].distance, 1e-9);
        guard.update(1.020, ab, cd, positions(0.550)); // module 1 jumps back
        guard.update(1.024, ab, cd, positions(0.560));
        assertEquals(0.030, guard.positions()[0].distance, 1e-9);
    }

    /** Two good modules show how the robot moves: nobody waits for the others. */
    @Test
    void whileTwoAreGoodNobodyWaits() {
        Rolling robot = new Rolling();
        robot.sample("gggg");
        for (int i = 0; i < 40; i++) {
            robot.sample("glgl");
            robot.assertNothingLost("sample " + i);
        }
        assertEquals(Reject.NOT_ANSWERING, robot.guard.reject(1));
        assertEquals(40, robot.guard.rejectCount(1));
    }

    /** Twelve times in a second, whichever modules it is, and only while that is a second ago at most. */
    @Test
    void modulesThatDropOutTooOftenAreReported() {
        for (double sampleSecs : new double[] {0.004, 0.015, 0.045, 0.046}) {
            Rolling robot = new Rolling();
            robot.sampleSecs = sampleSecs;
            robot.sample("gggg");
            assertFalse(robot.guard.isLosingMessages());
            for (int i = 1; i <= 40; i++) {
                robot.sample(new String[] {"lggg", "gdgg", "ggdg"}[i % 3]);
                assertFalse(robot.guard.isHolding());
                // The twelfth last one was eleven dropouts of two samples ago
                boolean often = i >= 12 && 11 * 2 * sampleSecs <= 1.0;
                assertEquals(often, robot.guard.isLosingMessages(), i + " times, " + sampleSecs);
                robot.sample("gggg");
            }
            for (int i = 1; i * sampleSecs < 1.0; i++) {
                robot.sample("gggg");
            }
            assertFalse(robot.guard.isLosingMessages(), "over");
        }
    }

    /** What stays silent, or a pause now and then, is no reason for that alert. A bus that keeps pausing is. */
    @Test
    void aDeadModuleOrTwoPausesDoNotCountAsManyDropouts() {
        Rolling robot = new Rolling();
        robot.sample("gggg");
        for (int i = 0; i < 300; i++) {
            robot.sample(i % 2 == 0 ? "gldg" : "gddg");
            assertFalse(robot.guard.isLosingMessages());
        }
        robot = new Rolling();
        for (int i = 0; i < 40; i++) {
            robot.sample(i % 2 == 0 ? "gggg" : "nggg"); // a bad reading, but the message came
            assertFalse(robot.guard.isLosingMessages());
        }
        robot = new Rolling();
        robot.sample("gggg");
        for (int pause = 1; pause <= 3; pause++) {
            for (String now : "glgg gllg llll llll llll gggg gggg".split(" ")) {
                robot.sample(now);
            }
            assertEquals(pause == 3, robot.guard.isLosingMessages(), "pause " + pause);
            robot.assertNothingLost("pause " + pause);
        }
    }

    /** A pause makes a step long. One wheel that says it went farther than the others jumped. */
    @Test
    void aJumpDuringAPauseIsSeenByTheOtherWheels() {
        for (double others : new double[] {0.0, 0.05, -0.05}) {
            for (boolean allGood : new boolean[] {true, false}) {
                // While one is missing, only what a wheel can do in 36 ms
                double room = allGood ? 1.5 * Math.abs(others) + 0.02 : MAX_SPEED * 1.25 * 0.036 + 0.02;
                for (double travel : new double[] {room - 0.001, room + 0.001, 0.001 - room, -0.001 - room}) {
                    OdometryGuard guard = pausedAt(0.5, 8);
                    SwerveModulePosition[] raw = positions(0.5 + others);
                    raw[1] = new SwerveModulePosition(0.5 + travel, Rotation2d.ZERO);
                    guard.update(1.036, new boolean[] {true, true, true, allGood}, NEVER_LATE, raw);
                    Reject wanted = Math.abs(travel) < room ? Reject.NONE : Reject.JUMP;
                    assertEquals(wanted, guard.reject(1), others + " others, " + travel);
                    assertEquals(Reject.NONE, guard.reject(0));
                    // Only that one step: the next has the usual room again
                    raw[1] = new SwerveModulePosition(0.5 + travel + 0.1, Rotation2d.ZERO);
                    guard.update(1.040, ALL, NEVER_LATE, raw);
                    assertEquals(Reject.NONE, guard.reject(1));
                }
            }
        }
    }

    /** A module that only starts anew after the pause cannot say how far the others went. */
    @Test
    void aModuleThatWasOutBeforeThePauseIsStillMissingRightAfterIt() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(1.0, ALL, NEVER_LATE, positions(0.5));
        guard.update(1.004, new boolean[] {false, true, true, true}, NEVER_LATE, positions(0.5));
        for (int i = 2; i <= 8; i++) {
            guard.update(1.0 + i * SAMPLE_SECS, new boolean[4], ALL, positions(0.5));
        }
        SwerveModulePosition[] raw = positions(0.5);
        raw[1] = new SwerveModulePosition(0.6, Rotation2d.ZERO);
        guard.update(1.036, ALL, NEVER_LATE, raw);
        assertEquals(Reject.NEW_BASELINE, guard.reject(0));
        assertEquals(Reject.NONE, guard.reject(1));
    }

    /** Two wheels, or all that jump together, have only the limit of what a wheel can do in that time. */
    @Test
    void afterAPauseNoWheelWentFartherThanItCan() {
        for (int late = 5; late <= 13; late++) {
            double room = MAX_SPEED * 1.25 * (late + 1) * SAMPLE_SECS + 0.02;
            for (int good = 2; good <= 4; good++) {
                for (double travel : new double[] {room - 0.001, room + 0.001}) {
                    OdometryGuard guard = pausedAt(0.5, late);
                    boolean[] answering = {true, true, good > 2, good > 3};
                    guard.update(
                            1.0 + (late + 1) * SAMPLE_SECS, answering, NEVER_LATE, positions(0.5 + travel));
                    // Too far for all of them: nobody knows the pause, so everyone starts anew
                    Reject wanted = travel < room ? Reject.NONE : Reject.NEW_BASELINE;
                    assertEquals(wanted, guard.reject(1), late + " late samples, " + travel);
                    assertEquals(travel > room, guard.isHolding());
                }
            }
            OdometryGuard guard = pausedAt(0.5, late); // one of two stands still: which one is wrong?
            SwerveModulePosition[] raw = positions(0.5);
            raw[1] = new SwerveModulePosition(0.5 + room - 0.001, Rotation2d.ZERO);
            guard.update(
                    1.0 + (late + 1) * SAMPLE_SECS, new boolean[] {true, true, false, false}, NEVER_LATE, raw);
            assertEquals(Reject.NONE, guard.reject(1));
        }
    }

    /** All wheels at {@code meters} at 1 s, and late for so many samples after it. */
    private static OdometryGuard pausedAt(double meters, int late) {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(1.0, ALL, NEVER_LATE, positions(meters));
        for (int i = 1; i <= late; i++) {
            guard.update(1.0 + i * SAMPLE_SECS, new boolean[4], ALL, positions(meters));
        }
        return guard;
    }

    /** Driving and turning at once makes one wheel much faster than another. None of that is a jump. */
    @Test
    void noWayOfDrivingLooksLikeAJumpAfterAPause() {
        for (int out = -1; out < 4; out++) {
            for (int late = 1; late <= 9; late++) {
                for (double wheelTurn = -2.0; wheelTurn <= 2.0; wheelTurn += 0.25) {
                    for (int direction = 0; direction < 24; direction++) {
                        double turn = wheelTurn / MODULES[0].getNorm();
                        Translation2d drive =
                                new Translation2d(4.0 - Math.abs(wheelTurn), Rotation2d.fromDegrees(15 * direction));
                        OdometryGuard guard = pausedAt(0.0, late);
                        double secs = (late + 1) * SAMPLE_SECS;
                        SwerveModulePosition[] raw = new SwerveModulePosition[4];
                        boolean[] answering = new boolean[4];
                        for (int i = 0; i < 4; i++) {
                            double x = drive.getX() - turn * MODULES[i].getY();
                            double y = drive.getY() + turn * MODULES[i].getX();
                            raw[i] =
                                    new SwerveModulePosition(
                                            Math.hypot(x, y) * secs, new Rotation2d(Math.atan2(y, x)));
                            answering[i] = i != out;
                        }
                        guard.update(1.0 + secs, answering, NEVER_LATE, raw);
                        for (int i = 0; i < 4; i++) {
                            Reject wanted = i == out ? Reject.NOT_ANSWERING : Reject.NONE;
                            assertEquals(wanted, guard.reject(i), out + " out, " + drive + ", " + turn);
                        }
                    }
                }
            }
        }
    }
}
