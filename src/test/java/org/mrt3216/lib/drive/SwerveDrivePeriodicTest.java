// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.ArrayDeque;
import java.util.Queue;
import java.util.Arrays;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.simulation.AlertSim;
import org.littletonrobotics.junction.LogTable;
import org.mrt3216.lib.util.ImuMountCheck;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.vision.HeadingSource;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * {@link SwerveDrive#periodic}'s odometry replay: several samples per loop, the gyro-disconnected
 * fallback, and unequal sample counts between modules.
 *
 * <p>Alert IDs are global to a JVM, so the whole class shares one drive; each scenario first
 * flushes the module-position history at the current absolute position, then replays its samples.
 */
class SwerveDrivePeriodicTest {
    private static final double EPS = 1e-6;
    private static final double WHEEL_RADIUS = 0.05;

    /** Scripted odometry samples for one module. */
    private static final class FakeModuleIO implements ModuleIO {
        double[] timestamps = new double[] {};
        double[] drivePositionsRad = new double[] {};
        Rotation2d[] turnPositions = new Rotation2d[] {};
        double driveVelocityRadPerSec = 0.0;
        Rotation2d turnPosition = Rotation2d.ZERO;

        /** One sample at the given absolute travel, so the drive's history catches up. */
        void flush(double meters, double t) {
            timestamps = new double[] {t};
            drivePositionsRad = new double[] {meters / WHEEL_RADIUS};
            turnPositions = new Rotation2d[] {Rotation2d.ZERO};
        }

        /** Two samples: the absolute position before and after driving {@code deltaMeters}. */
        void drive(double baseMeters, double deltaMeters, double t0, double t1, Rotation2d angle) {
            timestamps = new double[] {t0, t1};
            drivePositionsRad =
                    new double[] {baseMeters / WHEEL_RADIUS, (baseMeters + deltaMeters) / WHEEL_RADIUS};
            turnPositions = new Rotation2d[] {angle, angle};
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.driveVelocityRadPerSec = driveVelocityRadPerSec;
            inputs.turnPosition = turnPosition;
            inputs.odometryTimestamps = timestamps;
            inputs.odometryDrivePositionsRad = drivePositionsRad;
            inputs.odometryTurnPositions = turnPositions;
        }
    }

    /** Scripted gyro. The samples of the loop in which it returns or reports a reboot are old. */
    private static final class FakeGyroIO implements GyroIO {
        private boolean wasGone = false;
        boolean connected = true;
        boolean resetOccurred = false;
        Rotation2d[] yawPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = connected;
            inputs.resetOccurred = resetOccurred;
            inputs.yawPosition =
                    yawPositions.length > 0 ? yawPositions[yawPositions.length - 1] : Rotation2d.ZERO;
            inputs.odometryYawTimestamps = new double[yawPositions.length];
            inputs.odometryYawPositions = yawPositions;
            inputs.odometryYawIsNew = new boolean[yawPositions.length];
            Arrays.fill(inputs.odometryYawIsNew, !resetOccurred && !wasGone);
            wasGone = !connected || yawPositions.length == 0;
        }
    }

    private final FakeGyroIO gyro = new FakeGyroIO();
    private final FakeModuleIO[] modules = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private final SwerveDrive drive =
            new SwerveDrive(config(), gyro, modules[0], modules[1], modules[2], modules[3]);

    /** Absolute wheel travel shared by every module, advanced as scenarios run. */
    private double base = 0.0;
    private double clock = 0.0;

    /** Catches the drive's history up at {@code base} and resets the estimate to the origin. */
    private void flush() {
        for (FakeModuleIO m : modules) {
            m.flush(base, clock);
        }
        gyro.yawPositions = new Rotation2d[] {Rotation2d.ZERO};
        drive.periodic();
        drive.setPose(Pose2d.ZERO);
    }

    /** Every module drives {@code deltaMeters} at wheel angle {@code angle} over two samples. */
    private void driveTwoSamples(double deltaMeters, Rotation2d angle) {
        for (FakeModuleIO m : modules) {
            m.drive(base, deltaMeters, clock, clock + 0.01, angle);
        }
        gyro.yawPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};
        drive.periodic();
        base += deltaMeters;
        clock += 0.02;
    }

    /**
     * A robot stood at the wrong spot and angle must show in sim: once it was placed, resetting the
     * pose does not put it right, and it drives off in the direction it really faces.
     */
    @Test
    void aPoseResetDoesNotMoveASimulatedRobotThatWasPlaced() {
        flush();
        Pose2d first = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(20.0));
        drive.setPose(first);
        assertEquals(first, drive.getSimTruePose(), "nobody placed it, so it goes along");
        drive.setPose(Pose2d.ZERO);

        Pose2d standing = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90.0));
        drive.setSimTruePose(standing);
        assertEquals(standing, drive.getSimTruePose());
        assertEquals(Pose2d.ZERO, drive.getPose(), "placing it tells the robot nothing");

        Pose2d believed = new Pose2d(5.0, 1.0, Rotation2d.fromDegrees(180.0));
        drive.setPose(believed);
        assertEquals(standing, drive.getSimTruePose());

        driveTwoSamples(0.05, Rotation2d.ZERO);
        assertEquals(4.95, drive.getPose().getX(), EPS);
        assertEquals(1.0, drive.getPose().getY(), EPS);
        assertEquals(2.0, drive.getSimTruePose().getX(), EPS);
        assertEquals(3.05, drive.getSimTruePose().getY(), EPS);
        assertEquals(90.0, drive.getSimTruePose().getRotation().getDegrees(), EPS);
    }

    /** Away from the field's corner, so that turning around that corner would show. */
    @Test
    void turningTheHeadingKeepsThePlace() {
        flush();
        drive.setPose(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(20.0)));
        int sets = drive.headingSetCount();
        Pose2d truth = drive.getSimTruePose();
        assertTrue(drive.turnHeading(Rotation2d.fromDegrees(-90.0)));
        assertEquals(3.0, drive.getPose().getX(), EPS);
        assertEquals(4.0, drive.getPose().getY(), EPS);
        assertEquals(-70.0, drive.getPose().getRotation().getDegrees(), EPS);
        assertEquals(sets, drive.headingSetCount());
        assertEquals(truth, drive.getSimTruePose());
        driveTwoSamples(0.05, Rotation2d.ZERO);
        assertEquals(-70.0, drive.getRotation().getDegrees(), EPS, "and it stays");
        drive.setPose(Pose2d.ZERO);
        assertEquals(sets + 1, drive.headingSetCount());
    }

    /** A replay takes it from the log, whatever the Driver Station of that computer says. */
    @Test
    void whoSetTheHeadingIsLogged() {
        for (boolean driver : new boolean[] {true, false}) {
            HeadingSetInputs logged = new HeadingSetInputs();
            logged.byDriver = driver;
            logged.byAuto = !driver;
            LogTable table = new LogTable(0);
            logged.toLog(table);
            HeadingSetInputs replayed = new HeadingSetInputs();
            replayed.byDriver = !driver;
            replayed.byAuto = driver;
            replayed.fromLog(table);
            assertEquals(driver, replayed.byDriver);
            assertEquals(!driver, replayed.byAuto);
        }
    }

    @Test
    void whereTheHeadingComesFromFollowsWhoSetIt() {
        DriverStationSim.setDsAttached(false);
        DriverStationBackend.refreshData();
        drive.setPose(Pose2d.ZERO);
        assertEquals(HeadingSource.GUESS, drive.headingSource(), "the robot code's own start");
        drive.setPoseForAuto(Pose2d.ZERO);
        assertEquals(HeadingSource.GUESS, drive.headingSource(), "no auto runs yet");
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        int pressed = drive.headingSetByDriverCount();
        drive.setPoseForAuto(Pose2d.ZERO);
        assertEquals(HeadingSource.AUTO, drive.headingSource());
        assertEquals(pressed, drive.headingSetByDriverCount(), "an auto is not the driver");
        drive.setPose(Pose2d.ZERO);
        assertEquals(HeadingSource.DRIVER, drive.headingSource(), "the button, during auto");
        assertEquals(pressed + 1, drive.headingSetByDriverCount());
        assertFalse(drive.guessPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO)));
        assertEquals(Pose2d.ZERO, drive.getPose());
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        drive.setPose(Pose2d.ZERO);
        assertEquals(HeadingSource.DRIVER, drive.headingSource());
        drive.turnHeading(Rotation2d.fromDegrees(5.0));
        assertEquals(HeadingSource.CAMERAS, drive.headingSource());
        drive.doubtHeading();
        int byDriver = drive.headingSetByDriverCount();
        int sets = drive.headingSetCount();
        assertTrue(drive.guessPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO)));
        assertEquals(new Pose2d(1.0, 1.0, Rotation2d.ZERO), drive.getPose());
        assertEquals(HeadingSource.GUESS, drive.headingSource());
        assertEquals(byDriver, drive.headingSetByDriverCount(), "a guess is not the driver's");
        assertEquals(sets + 1, drive.headingSetCount(), "what the cameras saw before is about another heading");
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
    }

    @Test
    void severalSamplesPerLoopAreAllReplayed() {
        flush();
        // Straight ahead: turn angle zero, +X travel
        driveTwoSamples(0.06, Rotation2d.ZERO);
        driveTwoSamples(0.04, Rotation2d.ZERO);
        assertEquals(0.10, drive.getPose().getX(), EPS);
        assertEquals(0.0, drive.getPose().getY(), EPS);
        assertEquals(0.0, drive.getPose().getRotation().getRadians(), EPS);
    }

    @Test
    void gyroDisconnectedFallsBackToModuleKinematics() {
        flush();
        gyro.connected = false;
        // Spinning in place: each module travels d = driveBaseRadius * theta along its own tangent.
        double theta = 0.2;
        double d = Math.hypot(0.3, 0.3) * theta;
        Rotation2d[] tangents = {
            Rotation2d.fromDegrees(135),
            Rotation2d.fromDegrees(45),
            Rotation2d.fromDegrees(-135),
            Rotation2d.fromDegrees(-45)
        };
        for (int i = 0; i < 4; i++) {
            modules[i].drive(base, d, clock, clock + 0.01, tangents[i]);
        }
        drive.periodic();
        base += d;
        clock += 0.02;
        // CCW tangents as mounted integrate to a CCW heading change even with no gyro
        assertEquals(theta, drive.getRotation().getRadians(), 1e-3);
        gyro.connected = true;
    }

    /**
     * One late yaw velocity frame, through the Pigeon's own status filter: heading stays on the gyro
     * and no disconnect is counted. An outage longer than the debounce is counted.
     */
    @Test
    void lateGyroFrameKeepsGyroHeadingAndCountsNoDisconnect() {
        try (FakeMathClock mathClock = new FakeMathClock()) {
            LateFrameGyroIO lateGyro = new LateFrameGyroIO();
            SwerveDrive lateDrive =
                    new SwerveDrive(config(), lateGyro, modules[0], modules[1], modules[2], modules[3]);
            straightLoop(lateDrive);
            String before = canDisconnects();

            // The gyro turns while the wheels roll straight, so only the gyro can supply the heading.
            mathClock.nowSecs += 0.02;
            lateGyro.allOk = false;
            lateGyro.yawDegrees = 10.0;
            straightLoop(lateDrive);
            assertTrue(lateDrive.isGyroYawFromGyro());
            assertEquals(10.0, lateDrive.getRotation().getDegrees(), EPS);

            mathClock.nowSecs += 0.02;
            lateGyro.allOk = true;
            lateGyro.yawDegrees = 20.0;
            straightLoop(lateDrive);
            assertEquals(20.0, lateDrive.getRotation().getDegrees(), EPS);
            assertEquals(before, canDisconnects());

            lateGyro.allOk = false;
            mathClock.nowSecs += 0.6;
            straightLoop(lateDrive);
            assertFalse(lateDrive.isGyroYawFromGyro());
            assertNotEquals(before, canDisconnects());
        }
    }

    /**
     * The gyro's rate signal dies at rest, then the robot spins inside the connected debounce: the
     * rate, and the history vision checks, must come from the wheels and not the old zero.
     */
    @Test
    void staleYawRateFallsBackToWheelsWhileStillConnected() {
        try (FakeMathClock mathClock = new FakeMathClock()) {
            LateFrameGyroIO lateGyro = new LateFrameGyroIO();
            SwerveDrive lateDrive =
                    new SwerveDrive(
                            config(), lateGyro, modules[0], modules[1], modules[2], modules[3]);
            // Wheels turning the robot CCW at 3 rad/s
            double omega = 3.0;
            spinWheels(omega);

            // Fresh rate: the gyro's zero is used, whatever the wheels say.
            straightLoop(lateDrive);
            assertEquals(0.0, lateDrive.yawRateRadPerSec(), EPS);

            mathClock.nowSecs += 0.02;
            lateGyro.allOk = false;
            straightLoop(lateDrive);
            assertTrue(lateDrive.isGyroYawFromGyro());
            assertEquals(omega, lateDrive.yawRateRadPerSec(), 1e-3);
            double now = Timer.getTimestamp();
            assertEquals(omega, lateDrive.maxAbsYawRateBetween(now - 0.5, now), 1e-3);

            mathClock.nowSecs += 0.02;
            lateGyro.allOk = true;
            lateGyro.yawRateRadPerSec = 1.0;
            straightLoop(lateDrive);
            assertEquals(1.0, lateDrive.yawRateRadPerSec(), EPS);
        }
    }

    /**
     * A reversed gyro whose rate signal goes stale: the old rate is no evidence for the mount check,
     * although the rest of the gyro is fresh. The check goes on when the rate comes back.
     */
    @Test
    void mountCheckSkipsLoopsWithAStaleYawRate() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        try (FakeMathClock mathClock = new FakeMathClock()) {
            LateFrameGyroIO lateGyro = new LateFrameGyroIO();
            lateGyro.diagnosticsConnected = true;
            lateGyro.yawRateRadPerSec = -3.0;
            SwerveDrive lateDrive =
                    new SwerveDrive(
                            config(), lateGyro, modules[0], modules[1], modules[2], modules[3]);
            spinWheels(3.0);
            // A verdict takes 0.5 s of evidence: 0.4 s fresh, then 0.4 s stale, is not enough.
            timedLoops(lateDrive, mathClock, 20);
            lateGyro.allOk = false;
            timedLoops(lateDrive, mathClock, 20);
            assertTrue(lateDrive.isGyroYawFromGyro(), "still inside the connected debounce");
            assertEquals(ImuMountCheck.Verdict.UNKNOWN, lateDrive.imuMountCheck().yawSense());

            lateGyro.allOk = true;
            timedLoops(lateDrive, mathClock, 10);
            assertEquals(ImuMountCheck.Verdict.WRONG, lateDrive.imuMountCheck().yawSense());
        } finally {
            SimHooks.resumeTiming();
        }
    }

    /** Loops of 20 ms on every clock the drive reads. */
    private void timedLoops(SwerveDrive target, FakeMathClock mathClock, int loops) {
        for (int i = 0; i < loops; i++) {
            SimHooks.stepTiming(0.02);
            mathClock.nowSecs += 0.02;
            straightLoop(target);
        }
    }

    /** Sets the wheels' measured speeds and angles to turn the robot in place, CCW positive. */
    private void spinWheels(double omega) {
        double[] tangentDegrees = {135, 45, -135, -45};
        for (int i = 0; i < 4; i++) {
            modules[i].turnPosition = Rotation2d.fromDegrees(tangentDegrees[i]);
            modules[i].driveVelocityRadPerSec = omega * Math.hypot(0.3, 0.3) / WHEEL_RADIUS;
        }
    }

    /**
     * Gyro inputs read back from a log, as in replay. A log from before {@code yawVelocityValid}
     * replays as recorded: the missing field reads as true, so the gyro's rate is used while connected
     * and the wheels' while not. A recorded flag decides in the same way as it did on the robot.
     */
    @Test
    void replayedGyroInputsChooseTheRecordedYawRateSource() {
        spinWheels(3.0);

        LogGyroIO oldLog = new LogGyroIO();
        SwerveDrive oldLogDrive = replayDrive(oldLog);
        oldLog.table.put("YawVelocityRadPerSec", 1.0);
        oldLog.table.put("Connected", true);
        straightLoop(oldLogDrive);
        assertEquals(1.0, oldLogDrive.yawRateRadPerSec(), EPS);
        oldLog.table.put("Connected", false);
        straightLoop(oldLogDrive);
        assertEquals(3.0, oldLogDrive.yawRateRadPerSec(), 1e-3);

        LogGyroIO newLog = new LogGyroIO();
        SwerveDrive newLogDrive = replayDrive(newLog);
        GyroIOInputsAutoLogged recorded = new GyroIOInputsAutoLogged();
        recorded.connected = true;
        recorded.yawVelocityRadPerSec = 1.0;
        recorded.yawVelocityValid = false;
        recorded.toLog(newLog.table);
        straightLoop(newLogDrive);
        assertEquals(3.0, newLogDrive.yawRateRadPerSec(), 1e-3);
        recorded.yawVelocityValid = true;
        recorded.toLog(newLog.table);
        straightLoop(newLogDrive);
        assertEquals(1.0, newLogDrive.yawRateRadPerSec(), EPS);
    }

    private SwerveDrive replayDrive(GyroIO log) {
        return new SwerveDrive(config(), log, modules[0], modules[1], modules[2], modules[3]);
    }

    /** Fills the drive's own inputs from a log table, as AdvantageKit does in replay. */
    private static final class LogGyroIO implements GyroIO {
        final LogTable table = new LogTable(0);

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            ((GyroIOInputsAutoLogged) inputs).fromLog(table);
        }
    }

    /** A dead gyro sends no samples, so heading comes from the wheels even before the debounce ends. */
    @Test
    void missingGyroSamplesFallBackToWheelsWhileStillConnected() {
        flush();
        gyro.yawPositions = new Rotation2d[] {};
        spinInPlace(0.2);
        assertFalse(drive.isGyroYawFromGyro());
        assertEquals(0.2, drive.getGyroRotation().getRadians(), 1e-3);
        assertEquals(0.2, drive.getRotation().getRadians(), 1e-3);
    }

    /** Logs from before the IO dropped stale samples hold them with connected false: not used. */
    @Test
    void staleSamplesAreIgnoredWhileDisconnected() {
        flush();
        gyro.connected = false;
        gyro.yawPositions = new Rotation2d[] {new Rotation2d(1.0), new Rotation2d(1.0)};
        spinInPlace(0.2);
        assertEquals(0.2, drive.getRotation().getRadians(), 1e-3);
    }

    /** Issue #118: the gyro restarts at 0 while the robot faces 90 degrees. */
    @Test
    void aGyroRebootKeepsTheHeadingAndRaisesAnAlertUntilTheHeadingIsReset() {
        for (double facing : new double[] {90.0, -120.0}) {
            flush();
            int before = rebootsInSummary();
            gyroLoops(facing, 30); // a jump, so believed after half a second
            assertEquals(facing, drive.getRotation().getDegrees(), EPS);
            assertFalse(isRebootAlertOn());

            gyro.resetOccurred = true;
            gyroLoops(0.0, 1);
            gyro.resetOccurred = false;
            assertEquals(facing, drive.getRotation().getDegrees(), EPS);
            assertTrue(isRebootAlertOn());
            gyroLoops(0.0, 3);
            assertEquals(facing, drive.getRotation().getDegrees(), EPS);
            assertTrue(drive.isGyroYawFromGyro(), "it is used again");
            gyroLoops(8.0, 1);
            assertEquals(facing + 8.0, drive.getRotation().getDegrees(), EPS, "and still turns it");
            assertTrue(isRebootAlertOn());
            assertEquals(before + 1, rebootsInSummary());

            drive.setPose(new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(10.0)));
            gyroLoops(13.0, 1);
            assertEquals(15.0, drive.getRotation().getDegrees(), EPS);
            assertFalse(isRebootAlertOn());
            gyroLoops(13.0, 30); // the half second after the report is over
        }
    }

    /** The wheels supply the turn while it is gone, and its own zero is not believed after. */
    @Test
    void aGyroThatWasGoneAndRebootedGoesOnFromTheWheels() {
        flush();
        gyroLoops(90.0, 30);
        gyro.connected = false;
        gyro.yawPositions = new Rotation2d[] {};
        spinInPlace(0.2);
        gyro.connected = true;
        gyro.resetOccurred = true;
        gyroLoops(0.0, 1);
        gyro.resetOccurred = false;
        gyroLoops(0.0, 3);
        assertEquals(90.0 + Math.toDegrees(0.2), drive.getRotation().getDegrees(), 0.1);
        drive.setPose(Pose2d.ZERO);
    }

    /**
     * Facing 90 degrees and driving at 1 m/s, so any wrong heading, even for one loop, also shows in
     * the position. The gyro drops out for three loops each time.
     */
    @Test
    void aGyroRebootWhileDrivingMovesNeitherHeadingNorPosition() {
        startFacing90();
        driveLoops(5, 90.0);
        driveLoops(3, null);
        driveLoops(20, 0.0); // it rebooted, and nobody has said so yet
        reportReboot(0.0);
        driveLoops(40, 0.0);
        assertDrovePerfectly(69);
    }

    @Test
    void aSeparateRebootSoonAfterADropoutMovesNeitherHeadingNorPosition() {
        startFacing90();
        driveLoops(5, 90.0);
        driveLoops(3, null);
        driveLoops(10, 95.0); // the gap healed; the gyro knows better, but is not trusted yet
        reportReboot(95.0);
        driveLoops(40, 0.0);
        assertDrovePerfectly(59);
    }

    @Test
    void twoDropoutsAndALateReportMoveNeitherHeadingNorPosition() {
        startFacing90();
        driveLoops(5, 90.0);
        driveLoops(3, null);
        driveLoops(8, 0.0);
        driveLoops(3, null);
        driveLoops(20, 0.0);
        reportReboot(0.0);
        driveLoops(40, 0.0);
        assertDrovePerfectly(80);
    }

    /** It never misses a loop: only its yaw gives it away until the report comes. */
    @Test
    void aZeroBeforeItsReportWhileDrivingMovesNeitherHeadingNorPosition() {
        startFacing90();
        driveLoops(5, 90.0);
        driveLoops(20, 0.0);
        reportReboot(0.0);
        driveLoops(40, 0.0);
        assertDrovePerfectly(66);
    }

    private void startFacing90() {
        flush();
        gyroLoops(90.0, 1);
        drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0)));
    }

    /** Straight ahead, 2 cm per loop, checked in every loop; no yaw: the gyro does not answer. */
    private void driveLoops(int loops, Double yawDegrees) {
        for (int i = 0; i < loops; i++) {
            for (FakeModuleIO m : modules) {
                m.drive(base, 0.02, clock, clock + 0.01, Rotation2d.ZERO);
            }
            gyro.connected = yawDegrees != null;
            Rotation2d yaw = Rotation2d.fromDegrees(yawDegrees != null ? yawDegrees : 0.0);
            gyro.yawPositions = yawDegrees != null ? new Rotation2d[] {yaw, yaw} : new Rotation2d[] {};
            drive.periodic();
            base += 0.02;
            clock += 0.02;
            assertEquals(90.0, drive.getRotation().getDegrees(), EPS, "loop " + i);
            assertEquals(0.0, drive.getPose().getX(), EPS, "loop " + i);
        }
    }

    private void reportReboot(double yawDegrees) {
        gyro.resetOccurred = true;
        driveLoops(1, yawDegrees);
        gyro.resetOccurred = false;
    }

    private void assertDrovePerfectly(int loops) {
        assertEquals(loops * 0.02, drive.getPose().getY(), 1e-6);
    }

    /** Loops at rest with the gyro reading {@code yawDegrees}. */
    private void gyroLoops(double yawDegrees, int loops) {
        for (int i = 0; i < loops; i++) {
            clock += 0.02;
            for (FakeModuleIO m : modules) {
                m.flush(base, clock);
            }
            gyro.yawPositions = new Rotation2d[] {Rotation2d.fromDegrees(yawDegrees)};
            drive.periodic();
        }
    }

    private static boolean isRebootAlertOn() {
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.text.startsWith("Gyro rebooted."));
    }

    private static int rebootsInSummary() {
        var match =
                Pattern.compile("\"Drive/GyroRebooted\":(\\d+)").matcher(MatchSummary.shared().toJson());
        return match.find() ? Integer.parseInt(match.group(1)) : 0;
    }

    /** Two samples in which the wheels turn the robot CCW by {@code theta} radians. */
    private void spinInPlace(double theta) {
        double d = Math.hypot(0.3, 0.3) * theta;
        double[] tangentDegrees = {135, 45, -135, -45};
        for (int i = 0; i < 4; i++) {
            modules[i].drive(base, d, clock, clock + 0.01, Rotation2d.fromDegrees(tangentDegrees[i]));
        }
        drive.periodic();
        base += d;
        clock += 0.02;
    }

    /** One loop of one sample, the wheels rolling straight. */
    private void straightLoop(SwerveDrive target) {
        base += 0.02;
        clock += 0.02;
        for (FakeModuleIO m : modules) {
            m.flush(base, clock);
        }
        target.periodic();
    }

    /** The shared summary's disconnect counts, as JSON. */
    private static String canDisconnects() {
        String json = MatchSummary.shared().toJson();
        int start = json.indexOf("\"canDisconnects\":");
        return json.substring(start, json.indexOf('}', start));
    }

    /** Stand-in for the Pigeon: good yaw samples, and a status that can be late for a loop. */
    private static final class LateFrameGyroIO implements GyroIO {
        private final GyroStatusFilter filter = new GyroStatusFilter();
        private final Queue<Double> timestamps = new ArrayDeque<>();
        private final Queue<Double> yaws = new ArrayDeque<>();
        boolean allOk = true;
        boolean diagnosticsConnected = false;
        double yawDegrees = 0.0;
        double yawRateRadPerSec = 0.0;

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            timestamps.add(0.0);
            yaws.add(yawDegrees);
            filter.update(inputs, allOk, true, allOk, timestamps, yaws, new ArrayDeque<>(), 0.0);
            inputs.yawVelocityRadPerSec = yawRateRadPerSec;
            inputs.diagnosticsConnected = diagnosticsConnected;
        }
    }

    @Test
    void unequalSampleCountsReplayOnlyTheShortest() {
        flush();
        // Three modules report two samples, the fourth only one: just the first sample counts.
        for (int i = 0; i < 3; i++) {
            modules[i].drive(base, 0.10, clock, clock + 0.01, Rotation2d.ZERO);
        }
        modules[3].flush(base, clock);
        gyro.yawPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};
        drive.periodic();
        assertEquals(0.0, drive.getPose().getX(), EPS);
        // Now the fourth module has caught up, and one more sample each replays the remaining 0.10.
        driveTwoSamples(0.10, Rotation2d.ZERO);
        assertEquals(0.10, drive.getPose().getX(), EPS);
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

    static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }
}
