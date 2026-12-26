// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.lang.reflect.Field;
import java.util.Arrays;
import java.util.concurrent.locks.ReentrantLock;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.CapturedLog;
import org.mrt3216.lib.util.EnergyTracker;
import org.mrt3216.lib.util.ImuMountCheck.Verdict;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.HALUtil;
import org.wpilib.hardware.hal.simulation.SimulatorJNI;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.RobotController;

/**
 * {@link SwerveDrive} when one part of it fails, with modules and a gyro that fail one at a time as
 * the real ones do: each reports its own samples, says for every sample whether it was good, and
 * keeps its last values when it stops answering.
 */
class SwerveDriveFaultsTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double HALF_BASE = 0.3;
    private static final double LOOP_SECS = 0.02;
    private static final int SAMPLES = 2;
    private static final int FL = 0;
    private static final int FR = 1;
    private static final int BL = 2;
    private static final int BR = 3;

    /** The lock that keeps the odometry thread from writing. */
    private static final ReentrantLock LOCK = (ReentrantLock) PhoenixOdometryThread.ODOMETRY_LOCK;

    /** One module: what it reports next, and what it was last told. */
    private static final class FakeModuleIO implements ModuleIO {
        double[] timestamps = {};
        double[] meters = {};
        boolean[] valid = {};
        double turnRad = 0.0;
        double lastMeters = 0.0;
        double metersPerSec = 0.0;
        double driveSupplyAmps = 0.0;
        double turnSupplyAmps = 0.0;
        RuntimeException failure = null;
        boolean readUnderLock = false;

        double driveOutput = Double.NaN;
        double turnOutput = Double.NaN;
        double driveRadPerSec = Double.NaN;
        double turnTargetRad = Double.NaN;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            readUnderLock = LOCK.isHeldByCurrentThread();
            if (failure != null) {
                throw failure;
            }
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.drivePositionRad = lastMeters / WHEEL_RADIUS;
            inputs.driveVelocityRadPerSec = metersPerSec / WHEEL_RADIUS;
            inputs.driveSupplyCurrentAmps = driveSupplyAmps;
            inputs.turnSupplyCurrentAmps = turnSupplyAmps;
            inputs.turnPosition = new Rotation2d(turnRad);
            inputs.odometryTimestamps = timestamps;
            inputs.odometryValid = valid;
            inputs.odometryDrivePositionsRad =
                    Arrays.stream(meters).map(value -> value / WHEEL_RADIUS).toArray();
            inputs.odometryTurnPositions = new Rotation2d[meters.length];
            Arrays.fill(inputs.odometryTurnPositions, new Rotation2d(turnRad));
        }

        @Override
        public void setDriveOpenLoop(double output) {
            driveOutput = output;
        }

        @Override
        public void setTurnOpenLoop(double output) {
            turnOutput = output;
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            driveRadPerSec = velocityRadPerSec;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            turnTargetRad = rotation.getRadians();
        }
    }

    /** A gyro whose readings each fail on their own. */
    private static final class FakeGyroIO implements GyroIO {
        final GyroIOInputs next = new GyroIOInputs();
        /** For each sample its own yaw, where one for all of them will not do. */
        Rotation2d[] yaws = null;
        boolean readUnderLock = false;

        FakeGyroIO() {
            next.connected = true;
        }

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            readUnderLock = LOCK.isHeldByCurrentThread();
            inputs.connected = next.connected;
            inputs.connectedRaw = next.connected;
            inputs.yawVelocityValid = next.yawVelocityValid;
            inputs.yawVelocityRadPerSec = next.yawVelocityRadPerSec;
            inputs.odometryYawTimestamps = new double[next.connected ? SAMPLES : 0];
            inputs.odometryYawPositions = new Rotation2d[next.connected ? SAMPLES : 0];
            Arrays.fill(inputs.odometryYawPositions, next.yawPosition);
            if (yaws != null) {
                inputs.odometryYawPositions = yaws;
            }
            inputs.odometryYawIsNew = next.odometryYawIsNew;
            inputs.resetOccurred = next.resetOccurred;
            inputs.diagnosticsConnected = next.diagnosticsConnected;
            inputs.pitchPosition = next.pitchPosition;
            inputs.rollPosition = next.rollPosition;
            inputs.accelXMetersPerSecSq = next.accelXMetersPerSecSq;
            inputs.accelYMetersPerSecSq = next.accelYMetersPerSecSq;
            inputs.collisionSignalsValid = next.collisionSignalsValid;
            inputs.accelXG = next.accelXG;
            inputs.accelYG = next.accelYG;
            inputs.accelZG = next.accelZG;
            inputs.gravityXG = next.gravityXG;
            inputs.gravityYG = next.gravityYG;
            inputs.gravityZG = next.gravityZG;
        }
    }

    private static final class FakeCanBusIO implements CanBusIO {
        int reads = 0;
        boolean readUnderLock = false;

        @Override
        public void updateInputs(CanBusIOInputs inputs) {
            reads++;
            readUnderLock = LOCK.isHeldByCurrentThread();
            inputs.available = true;
            inputs.busOffCount = 7;
        }
    }

    private final FakeModuleIO[] io = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private final FakeGyroIO gyro = new FakeGyroIO();
    private final FakeCanBusIO canBus = new FakeCanBusIO();
    private SwerveDrive drive;
    /** Robot time, seconds. */
    private double clock = 10.0;

    private CapturedLog log;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        RobotController.setTimeSource(() -> Math.round(clock * 1e9)); // as AdvantageKit does
        setEnabled(true);
        log = new CapturedLog();
        drive = new SwerveDrive(config(), gyro, canBus, io[FL], io[FR], io[BL], io[BR]);
        loop(0.0); // sets the starting positions
    }

    @AfterEach
    void tearDown() {
        log.close();
        CommandScheduler.getInstance().unregisterSubsystem(drive);
        RobotController.setTimeSource(RobotController::getMonotonicTime);
        setEnabled(false);
    }

    private static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    /** Lets every wheel roll on for one loop, all readings good, and hands it to the drive. */
    private void loop(double metersPerSec) {
        roll(metersPerSec);
        drive.periodic();
    }

    private void loops(double metersPerSec, int count) {
        for (int i = 0; i < count; i++) {
            loop(metersPerSec);
        }
    }

    /** The samples of one loop, for a test to spoil before the drive reads them. */
    private void roll(double metersPerSec) {
        roll(metersPerSec, SAMPLES);
    }

    private void roll(double metersPerSec, int samples) {
        double start = clock;
        clock += LOOP_SECS;
        for (FakeModuleIO module : io) {
            module.metersPerSec = metersPerSec;
            module.timestamps = new double[samples];
            module.meters = new double[samples];
            module.valid = new boolean[samples];
            Arrays.fill(module.valid, true);
            for (int i = 0; i < samples; i++) {
                module.timestamps[i] = start + (i + 1) * LOOP_SECS / samples;
                module.lastMeters += metersPerSec * LOOP_SECS / samples;
                module.meters[i] = module.lastMeters;
            }
        }
    }

    // --- Who reads what, and when -------------------------------------------------------------

    /** A slow CAN status read must not hold up the odometry thread; the queues must be locked. */
    @Test
    void onlyTheOdometryQueuesAreReadUnderTheOdometryLock() {
        int before = canBus.reads;
        loop(0.0);
        assertEquals(before + 1, canBus.reads);
        assertFalse(canBus.readUnderLock, "the bus status holds up odometry sampling");
        assertTrue(gyro.readUnderLock);
        for (FakeModuleIO module : io) {
            assertTrue(module.readUnderLock);
        }
        assertFalse(LOCK.isHeldByCurrentThread());
    }

    @Test
    void aReadThatThrowsDoesNotLeaveTheOdometryThreadLockedOut() {
        io[BL].failure = new IllegalStateException("simulated read error");
        try {
            assertThrows(IllegalStateException.class, () -> loop(0.0));
            assertFalse(LOCK.isHeldByCurrentThread(), "the odometry thread can never sample again");
        } finally {
            while (LOCK.isHeldByCurrentThread()) {
                LOCK.unlock();
            }
        }
    }

    @Test
    void everyDeviceIsLoggedAsItWasRead() {
        gyro.next.yawVelocityRadPerSec = 0.25;
        for (int i = 0; i < 4; i++) {
            io[i].driveSupplyAmps = 10.0 + i;
        }
        loop(0.0);
        assertEquals(0.25, log.inputs().get("Drive/Gyro/YawVelocityRadPerSec", Double.NaN));
        assertEquals(7, log.inputs().get("Drive/CanBus/BusOffCount", -1L));
        for (int i = 0; i < 4; i++) {
            assertEquals(
                    10.0 + i,
                    log.inputs().get("Drive/Module" + i + "/DriveSupplyCurrentAmps", Double.NaN),
                    "module " + i);
        }
    }

    /** Four corners that all differ, so a swapped pair or a repeated one shows. */
    @Test
    void eachCornersReadingsStayInTheirOwnPlace() {
        for (int i = 0; i < 4; i++) {
            io[i].lastMeters = 1.0 + i;
            io[i].driveSupplyAmps = 10.0 * (i + 1);
            io[i].turnSupplyAmps = i + 1;
        }
        loop(0.0);
        assertArrayEquals(
                new double[] {1.0 / 0.05, 2.0 / 0.05, 3.0 / 0.05, 4.0 / 0.05},
                drive.getWheelRadiusCharacterizationPositions(),
                1e-9);
        EnergyTracker tracker = new EnergyTracker(1.0);
        tracker.setBatteryVoltage(1.0);
        drive.reportEnergy(tracker);
        for (int i = 0; i < 4; i++) {
            assertEquals(1.0 + i, drive.getModulePositions()[i].distance, 1e-9, "module " + i);
            assertEquals(11.0 * (i + 1), tracker.getJoules("Drive/Module" + i), 1e-9, "module " + i);
        }
    }

    /** Wheels wear, so a robot can have four sizes. Each module must reckon with its own. */
    @Test
    void everyModuleUsesItsOwnWheelRadius() {
        double[] radii = {0.04, 0.05, 0.06, 0.07};
        SwerveDrive uneven =
                new SwerveDrive(config(radii), gyro, io[FL], io[FR], io[BL], io[BR]);
        CommandScheduler.getInstance().unregisterSubsystem(uneven);
        roll(1.0);
        uneven.periodic();
        for (int i = 0; i < 4; i++) {
            // The module reports turns of the wheel, here 1 m/s on a wheel of 0.05 m: 20 rad/s.
            assertEquals(20.0 * radii[i], uneven.getModuleVelocities()[i].velocity, 1e-9, "module " + i);
        }
    }

    // --- Odometry samples ---------------------------------------------------------------------

    /** A reading a wheel cannot have made at the robot's top speed, but nearly could. */
    @Test
    void aJumpFasterThanTheRobotsTopSpeedDoesNotMoveIt() {
        loops(0.0, 5);
        roll(0.0);
        // 0.2 m between two samples; at 4 m/s a wheel makes 0.12 m, room to spare included.
        Arrays.fill(io[FL].meters, 0.2);
        io[FL].lastMeters = 0.2;
        drive.periodic();
        assertEquals(0.0, drive.getPose().getX(), 1e-9);
        assertEquals(0.0, drive.getPose().getY(), 1e-9);
    }

    /** Whichever module is short of a sample, the drive uses only those that all four have. */
    @Test
    void aModuleShortOfASampleOnlyLosesThatSample() {
        for (int shortOne = 0; shortOne < 4; shortOne++) {
            double before = drive.getPose().getX();
            roll(1.0);
            io[shortOne].timestamps = Arrays.copyOf(io[shortOne].timestamps, 1);
            io[shortOne].meters = Arrays.copyOf(io[shortOne].meters, 1);
            io[shortOne].valid = Arrays.copyOf(io[shortOne].valid, 1);
            drive.periodic();
            assertEquals(before + 0.01, drive.getPose().getX(), 1e-9, "module " + shortOne);
            loop(1.0);
            assertEquals(before + 0.04, drive.getPose().getX(), 1e-9, "module " + shortOne);
        }
    }

    /** Only one sample of one module is bad, so only that one may be left out. */
    @Test
    void theRejectsNameTheModuleAndStayForTheWholeLoop() {
        loop(1.0);
        assertRejects("", "", "", "");
        roll(1.0);
        io[BL].valid[0] = false; // the first sample: the last one is only its new baseline
        drive.periodic();
        assertRejects("", "", "NEW_BASELINE", "");
        assertArrayEquals(
                new long[] {0, 0, 1, 0},
                log.outputs().get("Drive/OdometryGuard/RejectCounts", new long[0]));

        roll(1.0);
        io[FR].valid[1] = false;
        drive.periodic();
        assertRejects("", "NOT_ANSWERING", "", "");
        assertArrayEquals(
                new long[] {0, 1, 1, 0},
                log.outputs().get("Drive/OdometryGuard/RejectCounts", new long[0]));
        assertEquals(0.06, drive.getPose().getX(), 1e-9, "the other modules stood in");

        // Back: the loop's first sample is a baseline, its second counts. Seen in the log all the same.
        loop(1.0);
        assertRejects("", "NEW_BASELINE", "", "");
        loop(1.0);
        assertRejects("", "", "", "");
    }

    private void assertRejects(String... expected) {
        assertArrayEquals(
                expected, log.outputs().get("Drive/OdometryGuard/Rejects", new String[0]));
    }

    /** Held for one sample is held: the robot's position missed that part of the drive. */
    @Test
    void holdingInOneSampleIsLoggedAndRaisesTheAlertUntilALoopWithNoneOfIt() {
        loop(1.0);
        assertHeld(false);
        roll(1.0);
        for (int i = 0; i < 3; i++) {
            io[i].valid[0] = false;
        }
        drive.periodic();
        assertHeld(true);

        // A loop with no samples at all says nothing new about the modules.
        for (FakeModuleIO module : io) {
            module.timestamps = new double[0];
            module.meters = new double[0];
            module.valid = new boolean[0];
        }
        drive.periodic();
        assertTrue(isAlertOn("Too few swerve modules"));
        loop(1.0); // baselines in its first sample
        loop(1.0);
        assertHeld(false);
    }

    /** The loop ends well: only its first samples were held. */
    @Test
    void holdingAtTheStartOfALoopStillCountsAtItsEnd() {
        loop(1.0);
        roll(1.0, 4);
        for (int i = 0; i < 3; i++) {
            io[i].valid[0] = false; // held; the next sample is a baseline; the last two count
        }
        drive.periodic();
        assertHeld(true);
        assertEquals(0.02 + 0.01, drive.getPose().getX(), 1e-9, "half of the loop was held");
        loop(1.0);
        assertHeld(false);
    }

    private void assertHeld(boolean held) {
        assertEquals(held, log.outputs().get("Drive/OdometryGuard/Held", !held));
        assertEquals(held, isAlertOn("Too few swerve modules"));
    }

    private static boolean isAlertOn(String textStart) {
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.text.startsWith(textStart));
    }

    /** Each sample at its own time: vision and shots look up where the robot was in between. */
    @Test
    void everySampleIsPlacedAtItsOwnTime() {
        loops(1.0, 5);
        double loopEnd = clock;
        double x = drive.getPose().getX();
        assertEquals(x, drive.getPoseAt(loopEnd).orElseThrow().getX(), 1e-6);
        assertEquals(x - 0.01, drive.getPoseAt(loopEnd - 0.01).orElseThrow().getX(), 1e-6);
        assertEquals(x - 0.03, drive.getPoseAt(loopEnd - 0.03).orElseThrow().getX(), 1e-6);
    }

    /** The same for the heading, while the robot turns. */
    @Test
    void theHeadingOfAnEarlierMomentIsFromThatMoment() {
        for (int i = 1; i <= 5; i++) {
            gyro.next.yawPosition = Rotation2d.fromDegrees(i);
            loop(0.0);
        }
        assertEquals(5.0, drive.headingAt(clock).orElseThrow().getDegrees(), 1e-6);
        assertEquals(3.0, drive.headingAt(clock - 2 * LOOP_SECS).orElseThrow().getDegrees(), 1e-6);
    }

    /** A sample that only one module has was not used, so it is no odometry to correct either. */
    @Test
    void aSampleThatWasNotUsedDoesNotMakeACameraFrameOld() {
        loops(0.0, 5);
        double used = clock + LOOP_SECS / 2;
        roll(0.0);
        io[FL].timestamps[1] = used + 5.0;
        for (int i = 1; i < 4; i++) {
            io[i].meters = Arrays.copyOf(io[i].meters, 1);
        }
        drive.periodic();
        drive.addVisionMeasurement(
                new Pose2d(2.0, 0.0, Rotation2d.ZERO), used, VecBuilder.fill(0.01, 0.01, 1e9));
        assertTrue(drive.getPose().getX() > 1.0, "the frame was thrown away: " + drive.getPose());
    }

    // --- Outputs ------------------------------------------------------------------------------

    @Test
    void disablingStopsEveryMotorAndForgetsTheCommand() {
        drive.runVelocity(new ChassisVelocities(2.0, 0.0, 0.0));
        loop(1.0);
        for (FakeModuleIO module : io) {
            assertTrue(Double.isNaN(module.driveOutput), "stopped while enabled");
        }
        assertEquals(2.0, drive.getCommandedFieldVelocities().vx, 1e-6);
        assertTrue(log.outputs().get("SwerveStates/Setpoints").getRaw().length > 0);
        assertTrue(log.outputs().get("SwerveStates/SetpointsOptimized").getRaw().length > 0);

        setEnabled(false);
        loop(1.0);
        for (FakeModuleIO module : io) {
            assertEquals(0.0, module.driveOutput);
            assertEquals(0.0, module.turnOutput);
        }
        assertEquals(1.0, drive.getCommandedFieldVelocities().vx, 1e-6, "now the measured one");
        assertEquals(0, log.outputs().get("SwerveStates/Setpoints").getRaw().length);
        assertEquals(0, log.outputs().get("SwerveStates/SetpointsOptimized").getRaw().length);
    }

    @Test
    void anOpenLoopTestIsNotReportedAsAVelocityCommand() {
        drive.runVelocity(new ChassisVelocities(2.0, 0.0, 0.0));
        drive.runCharacterization(1.0);
        loop(0.5);
        assertEquals(0.5, drive.getCommandedFieldVelocities().vx, 1e-6);
    }

    // --- The simulated robot ------------------------------------------------------------------

    /** The simulated robot rolls on while odometry holds: that gap is what a camera must close. */
    @Test
    void theSimulatedRobotKeepsMovingWhileOdometryHolds() {
        loops(1.0, 5);
        assertEquals(0.1, drive.getSimTruePose().getX(), 1e-9);
        roll(1.0);
        for (FakeModuleIO module : io) {
            Arrays.fill(module.valid, false);
        }
        drive.periodic();
        assertEquals(0.1, drive.getPose().getX(), 1e-9);
        assertEquals(0.12, drive.getSimTruePose().getX(), 1e-9);
        assertEquals(
                0.12, log.outputs().get("Drive/SimTruePose", Pose2d.ZERO).getX(), 1e-9, "logged");
        assertEquals(0.1, log.outputs().get("Odometry/Robot", Pose2d.ZERO).getX(), 1e-9, "logged");
    }

    /** The two poses agree again after a reset, however much odometry missed before it. */
    @Test
    void aPoseResetPutsTheSimulatedRobotThereToo() {
        loops(1.0, 5);
        roll(1.0);
        for (FakeModuleIO module : io) {
            Arrays.fill(module.valid, false);
        }
        drive.periodic();
        loop(0.0); // baselines
        drive.setPose(new Pose2d(3.0, 1.0, Rotation2d.ZERO));
        loops(1.0, 5);
        assertEquals(3.1, drive.getPose().getX(), 1e-9);
        assertEquals(3.1, drive.getSimTruePose().getX(), 1e-9);
        assertEquals(1.0, drive.getSimTruePose().getY(), 1e-9);
    }

    @Test
    void slipSlowsTheSimulatedRobotOnly() {
        drive.setSimSlipFraction(0.25);
        loops(1.0, 5);
        assertEquals(0.1, drive.getPose().getX(), 1e-9);
        assertEquals(0.075, drive.getSimTruePose().getX(), 1e-9);
    }

    // --- The gyro -----------------------------------------------------------------------------

    /** Sim has no gyro and no CAN wiring to check: its alerts are for a real robot. */
    @Test
    void aMissingGyroRaisesNoAlertInSim() {
        String before = alertCounts();
        gyro.next.connected = false;
        loop(0.0);
        assertFalse(isAlertOn("Disconnected gyro"));
        assertEquals(before, alertCounts());
    }

    private static String alertCounts() {
        String json = MatchSummary.shared().toJson();
        int start = json.indexOf("\"alertsRaised\"");
        assertTrue(start >= 0, json);
        return json.substring(start, json.indexOf('}', start));
    }

    @Test
    void everySampleTurnsTheRobotByItsOwnYaw() {
        loop(0.0);
        gyro.yaws = new Rotation2d[] {Rotation2d.fromDegrees(1.0), Rotation2d.fromDegrees(4.0)};
        loop(0.0);
        assertEquals(4.0, drive.headingAt(clock).orElseThrow().getDegrees(), 1e-6);
        assertEquals(1.0, drive.headingAt(clock - 0.01).orElseThrow().getDegrees(), 1e-6);
    }

    /** Its turn rate stopped arriving, so it does not count as connected; its yaw goes on. */
    @Test
    void aGyroThatIsNotConnectedDoesNotTurnTheRobotWithTheYawsItStillSends() {
        loops(0.0, 3);
        gyro.next.connected = false;
        for (int i = 1; i <= 10; i++) {
            gyro.yaws = new Rotation2d[] {Rotation2d.fromDegrees(i), Rotation2d.fromDegrees(i)};
            loop(0.0);
        }
        assertEquals(0.0, drive.getGyroRotation().getDegrees(), 1e-9, "the wheels did not turn it");
        assertFalse(drive.isGyroYawFromGyro());
    }

    /** Whoever checks the heading against the gyro must know that this one is not all the gyro's. */
    @Test
    void oneSampleWithoutAGyroYawIsEnoughToSayThatTheWheelsTurnedTheRobot() {
        loops(0.0, 3);
        assertTrue(drive.isGyroYawFromGyro());
        gyro.next.odometryYawIsNew = new boolean[] {false, true};
        loop(0.0);
        assertFalse(drive.isGyroYawFromGyro());
        gyro.next.odometryYawIsNew = new boolean[] {true, true};
        loops(0.0, 20);
        assertTrue(drive.isGyroYawFromGyro());
    }

    @Test
    void aGyroRebootCountsInTheMatchSummary() {
        loops(0.0, 3);
        String before = alertCounts();
        gyro.next.resetOccurred = true;
        loop(0.0);
        gyro.next.resetOccurred = false;
        assertTrue(isAlertOn("Gyro rebooted"));
        assertNotEquals(before, alertCounts());
        drive.setPose(drive.getPose()); // the alert's own advice, and it leaves no alert behind
        loop(0.0);
        assertFalse(isAlertOn("Gyro rebooted"));
    }

    @Test
    void aGyroThatDropsOutCountsInTheMatchSummary() {
        loop(0.0);
        String before = MatchSummary.shared().toJson();
        gyro.next.connected = false;
        loop(0.0);
        gyro.next.connected = true;
        loop(0.0);
        assertEquals(gyroDisconnects(before) + 1, gyroDisconnects(MatchSummary.shared().toJson()));
    }

    private static int gyroDisconnects(String json) {
        String all = json.substring(json.indexOf("\"canDisconnects\""));
        Matcher count = Pattern.compile("\"Drive/Gyro\":(\\d+)").matcher(all);
        return count.find() ? Integer.parseInt(count.group(1)) : 0;
    }

    /** One yaw rate per loop is kept for the last second. */
    @Test
    void aFastTurnIsRememberedForASecond() {
        gyro.next.yawVelocityRadPerSec = -4.0;
        loop(0.0);
        double turned = clock;
        gyro.next.yawVelocityRadPerSec = 0.0;
        loops(0.0, 40);
        assertEquals(4.0, drive.maxAbsYawRateBetween(turned - 0.01, turned + 0.01), 1e-9);
        assertEquals(0.0, drive.maxAbsYawRateBetween(turned + 0.1, clock), 1e-9);
    }

    /** A time before the first loop is no reason to say that the robot stood still. */
    @Test
    void beforeAnyHistoryTheYawRateNowIsUsed() {
        SwerveDrive fresh = new SwerveDrive(config(), gyro, io[FL], io[FR], io[BL], io[BR]);
        CommandScheduler.getInstance().unregisterSubsystem(fresh);
        gyro.next.yawVelocityRadPerSec = -4.0;
        clock += LOOP_SECS;
        fresh.periodic();
        assertEquals(4.0, fresh.maxAbsYawRateBetween(clock - 6.0, clock - 5.0), 1e-9);
    }

    // --- Collisions ---------------------------------------------------------------------------

    /** Level and at rest: the accelerometer reads gravity alone. */
    private void levelGyro() {
        gyro.next.collisionSignalsValid = true;
        gyro.next.accelXG = 0.0;
        gyro.next.accelYG = 0.0;
        gyro.next.accelZG = 1.0;
    }

    private void assertCollisions(boolean hit, long count, String when) {
        assertEquals(hit, log.outputs().get("Drive/Collision/Hit", !hit), when);
        assertEquals(count, log.outputs().get("Drive/Collision/Count", -1L), when);
    }

    /** 0.9 g to the left within one loop of 20 ms: 45 g/s. */
    @Test
    void aHitFromTheSideIsLoggedWithItsDirectionAndRememberedForASecond() {
        levelGyro();
        loops(0.0, 3);
        assertCollisions(false, 0, "at rest");
        gyro.next.accelYG = 0.9;
        loop(0.0);
        assertCollisions(true, 1, "hit");
        assertArrayEquals(
                new double[] {0.0, 0.9, 0.0},
                log.outputs().get("Drive/Collision/LastImpactG", new double[0]),
                1e-9);
        assertEquals(45.0, log.outputs().get("Drive/Collision/JerkGPerSec", 0.0), 1e-6);
        assertTrue(log.outputs().get("Drive/Collision/BumpedRecently", false));
        loop(0.0);
        assertCollisions(false, 1, "after it");
        assertEquals(0.0, log.outputs().get("Drive/Collision/JerkGPerSec", 1.0), 1e-6);
        loops(0.0, 60);
        assertFalse(log.outputs().get("Drive/Collision/BumpedRecently", true), "1.2 s later");
    }

    /** Tipping over onto a slope changes the reading as much as a hit does, but gravity with it. */
    @Test
    void tippingIsNotAHit() {
        levelGyro();
        loops(0.0, 3);
        gyro.next.accelXG = 0.5;
        gyro.next.accelYG = -0.5;
        gyro.next.accelZG = Math.sqrt(0.5);
        gyro.next.gravityXG = 0.5;
        gyro.next.gravityYG = -0.5;
        gyro.next.gravityZG = Math.sqrt(0.5);
        loop(0.0);
        assertCollisions(false, 0, "gravity moved with the reading");
    }

    /**
     * Readings from a gyro that is gone, or whose acceleration did not arrive, are old: they are no
     * hit, and neither is the difference to the first good one.
     */
    @Test
    void oldAccelerationIsNoHitAndNeitherIsTheFirstGoodReadingAfterIt() {
        levelGyro();
        loops(0.0, 3);
        for (boolean wholeGyro : new boolean[] {true, false}) {
            String what = wholeGyro ? "gyro gone" : "acceleration late";
            gyro.next.connected = !wholeGyro;
            gyro.next.collisionSignalsValid = wholeGyro; // each on its own
            gyro.next.accelXG = 3.0;
            loop(0.0);
            assertCollisions(false, 0, what);
            assertEquals(0.0, log.outputs().get("Drive/Collision/JerkGPerSec", 1.0), what);
            gyro.next.connected = true;
            gyro.next.collisionSignalsValid = true;
            gyro.next.accelXG = 0.0;
            loops(0.0, 3);
            assertCollisions(false, 0, "back after " + what);
        }
    }

    /** One loop without readings, and the robot leans on something afterwards: that is no hit. */
    @Test
    void aReadingFromBeforeAnOutageIsNotComparedWithOneFromAfterIt() {
        levelGyro();
        loops(0.0, 3);
        gyro.next.collisionSignalsValid = false;
        loop(0.0);
        gyro.next.collisionSignalsValid = true;
        gyro.next.accelYG = 3.0; // 3 g more than two loops ago, 75 g/s if they were compared
        loop(0.0);
        assertCollisions(false, 0, "first reading after the outage");
        assertEquals(0.0, log.outputs().get("Drive/Collision/JerkGPerSec", 1.0));
    }

    // --- The gyro mount -----------------------------------------------------------------------

    /** Straight ahead and back, twice a second; the gyro feels {@code accel} times that. */
    private void shuttle(int loops, double accelX, double accelY) {
        double speed = 0.0;
        for (int i = 0; i < loops; i++) {
            double acceleration = i / 12 % 2 == 0 ? 6.0 : -6.0;
            speed += acceleration * LOOP_SECS;
            gyro.next.accelXMetersPerSecSq = accelX * acceleration;
            gyro.next.accelYMetersPerSecSq = accelY * acceleration;
            loop(speed);
        }
        gyro.next.accelXMetersPerSecSq = 0.0;
        gyro.next.accelYMetersPerSecSq = 0.0;
        loop(0.0);
    }

    @Test
    void theAccelerationIsComparedAxisByAxis() {
        gyro.next.diagnosticsConnected = true;
        shuttle(96, 1.0, 0.0);
        assertEquals(Verdict.OK, drive.imuMountCheck().accelDirection());
        assertEquals("OK", log.outputs().get("Drive/ImuMount/AccelDirection", ""));
    }

    @Test
    void aGyroTurnedSidewaysIsLoggedAsAWrongDirectionOnly() {
        gyro.next.diagnosticsConnected = true;
        shuttle(96, 0.0, 1.0);
        loops(0.0, 60);
        assertEquals("WRONG", log.outputs().get("Drive/ImuMount/AccelDirection", ""));
        assertEquals("OK", log.outputs().get("Drive/ImuMount/LevelAtRest", ""));
        assertEquals("UNKNOWN", log.outputs().get("Drive/ImuMount/YawSense", ""));
        assertFalse(isAlertOn("Gyro mount looks wrong"), "in sim there is no mount to fix");
    }

    /** Tilted by 12 degrees either way is a wrong mount; 3 degrees is a level one. */
    @Test
    void pitchAndRollAreBothJudgedInDegreesThatMakeSense() {
        double[][] tilts = {{3.0, -3.0}, {12.0, 0.0}, {0.0, 12.0}};
        Verdict[] expected = {Verdict.OK, Verdict.WRONG, Verdict.WRONG};
        gyro.next.diagnosticsConnected = true;
        shuttle(48, 1.0, 0.0);
        for (int i = 0; i < tilts.length; i++) {
            drive.imuMountCheck().reset();
            shuttle(48, 1.0, 0.0);
            gyro.next.pitchPosition = Rotation2d.fromDegrees(tilts[i][0]);
            gyro.next.rollPosition = Rotation2d.fromDegrees(tilts[i][1]);
            loops(0.0, 60);
            assertEquals(
                    expected[i],
                    drive.imuMountCheck().levelAtRest(),
                    "pitch " + tilts[i][0] + ", roll " + tilts[i][1]);
        }
    }

    /** At rest with one bad loop in the middle: two short rests are not one long one. */
    @Test
    void aLoopWithBadReadingsStartsTheMountChecksRestAgain() {
        gyro.next.diagnosticsConnected = true;
        shuttle(48, 1.0, 0.0);
        loops(0.0, 35);
        gyro.next.diagnosticsConnected = false;
        loop(0.0);
        gyro.next.diagnosticsConnected = true;
        loops(0.0, 35);
        assertEquals(Verdict.UNKNOWN, drive.imuMountCheck().levelAtRest());
        loops(0.0, 20);
        assertEquals(Verdict.OK, drive.imuMountCheck().levelAtRest());
    }

    /** Without wheels to say so, nobody knows that the robot stands: it may be on a ramp. */
    @Test
    void aTiltWhileTheWheelsAreSilentSaysNothingAboutTheMount() {
        gyro.next.diagnosticsConnected = true;
        shuttle(48, 1.0, 0.0);
        gyro.next.pitchPosition = Rotation2d.fromDegrees(20.0);
        for (int i = 0; i < 60; i++) {
            roll(0.0);
            for (FakeModuleIO module : io) {
                Arrays.fill(module.valid, false);
            }
            drive.periodic();
        }
        assertEquals(Verdict.UNKNOWN, drive.imuMountCheck().levelAtRest());
        loops(0.0, 60);
        assertEquals(Verdict.WRONG, drive.imuMountCheck().levelAtRest());
    }

    /** The robot turns left; the gyro's old rate says right. Old readings are no evidence. */
    @Test
    void aMountIsNotJudgedByAGyroThatIsGoneOrHasOldReadings() {
        double[] tangentDegrees = {135, 45, -135, -45};
        for (int i = 0; i < 4; i++) {
            io[i].turnRad = Math.toRadians(tangentDegrees[i]);
        }
        gyro.next.yawVelocityRadPerSec = -3.0;
        gyro.next.connected = false;
        gyro.next.diagnosticsConnected = true;
        loops(1.0, 50);
        assertEquals(Verdict.UNKNOWN, drive.imuMountCheck().yawSense(), "gyro gone");
        gyro.next.connected = true;
        gyro.next.diagnosticsConnected = false;
        loops(1.0, 50);
        assertEquals(Verdict.UNKNOWN, drive.imuMountCheck().yawSense(), "readings old");

        // Half a second of evidence, no sooner.
        gyro.next.diagnosticsConnected = true;
        loops(1.0, 20);
        assertEquals(Verdict.UNKNOWN, drive.imuMountCheck().yawSense(), "0.4 s");
        loops(1.0, 10);
        assertEquals(Verdict.WRONG, drive.imuMountCheck().yawSense(), "0.6 s");
        assertEquals("WRONG", log.outputs().get("Drive/ImuMount/YawSense", ""));
        assertFalse(isAlertOn("Gyro yaw turns"), "in sim there is no mount to fix");
    }

    /** Another gyro may have no pitch, roll or acceleration to give. Nothing is not "level". */
    @Test
    void aGyroThatGivesNoMountReadingsGetsNoVerdict() {
        GyroIO yawOnly =
                new GyroIO() {
                    @Override
                    public void updateInputs(GyroIOInputs inputs) {
                        inputs.connected = true;
                        inputs.yawVelocityRadPerSec = gyro.next.yawVelocityRadPerSec;
                    }
                };
        SwerveDrive simple =
                new SwerveDrive(config(), yawOnly, io[FL], io[FR], io[BL], io[BR]);
        CommandScheduler.getInstance().unregisterSubsystem(simple);
        for (int i = 0; i < 100; i++) {
            boolean driving = i < 40;
            gyro.next.yawVelocityRadPerSec = driving ? 3.0 : 0.0;
            roll(driving ? 1.0 : 0.0);
            simple.periodic();
        }
        assertEquals(Verdict.UNKNOWN, simple.imuMountCheck().levelAtRest());
    }

    // --- On a real robot ----------------------------------------------------------------------

    /** WPILib then says that it runs on a robot. Back to simulation after it, all alerts off. */
    private void onARealRobot(Runnable body) {
        SimulatorJNI.setRuntimeType(HALUtil.RUNTIME_SYSTEMCORE);
        try {
            assertTrue(RobotBase.isReal());
            body.run();
        } finally {
            SimulatorJNI.setRuntimeType(HALUtil.RUNTIME_SIMULATION);
            gyro.next.connected = true;
            gyro.next.diagnosticsConnected = true;
            loop(0.0);
        }
    }

    @Test
    void aMissingGyroRaisesItsAlertUntilItIsBack() {
        onARealRobot(
                () -> {
                    loop(0.0);
                    assertFalse(isAlertOn("Disconnected gyro"));
                    String before = alertCounts();
                    gyro.next.connected = false;
                    loop(0.0);
                    assertTrue(isAlertOn("Disconnected gyro"));
                    assertNotEquals(before, alertCounts(), "missing from the match summary");
                    gyro.next.connected = true;
                    loop(0.0);
                    assertFalse(isAlertOn("Disconnected gyro"));
                });
    }

    @Test
    void aGyroTurnedSidewaysRaisesTheMountAlertOnly() {
        onARealRobot(
                () -> {
                    gyro.next.diagnosticsConnected = true;
                    shuttle(96, 0.0, 1.0);
                    assertTrue(isAlertOn("Gyro mount looks wrong"));
                    assertFalse(isAlertOn("Gyro yaw turns"));
                    drive.imuMountCheck().reset();
                    loop(0.0);
                    assertFalse(isAlertOn("Gyro mount looks wrong"));
                });
    }

    @Test
    void aTiltedGyroRaisesTheMountAlert() {
        onARealRobot(
                () -> {
                    gyro.next.diagnosticsConnected = true;
                    shuttle(96, 1.0, 0.0);
                    gyro.next.rollPosition = Rotation2d.fromDegrees(20.0);
                    loops(0.0, 60);
                    assertEquals(Verdict.OK, drive.imuMountCheck().accelDirection());
                    assertTrue(isAlertOn("Gyro mount looks wrong"));
                    drive.imuMountCheck().reset();
                });
    }

    @Test
    void aGyroThatCountsTheOtherWayRoundRaisesTheYawAlertOnly() {
        double[] tangentDegrees = {135, 45, -135, -45};
        for (int i = 0; i < 4; i++) {
            io[i].turnRad = Math.toRadians(tangentDegrees[i]);
        }
        onARealRobot(
                () -> {
                    gyro.next.diagnosticsConnected = true;
                    gyro.next.yawVelocityRadPerSec = -3.0;
                    loops(1.0, 40);
                    assertTrue(isAlertOn("Gyro yaw turns"));
                    assertFalse(isAlertOn("Gyro mount looks wrong"));
                    drive.imuMountCheck().reset();
                });
    }

    /** There is no simulated robot to ask, so the pose that odometry has must do. */
    @Test
    void theTruePoseIsTheEstimatedOne() {
        onARealRobot(
                () -> {
                    SwerveDrive real =
                            new SwerveDrive(config(), gyro, io[FL], io[FR], io[BL], io[BR]);
                    CommandScheduler.getInstance().unregisterSubsystem(real);
                    real.setSimSlipFraction(0.5);
                    real.setPose(new Pose2d(3.0, 1.0, Rotation2d.ZERO));
                    real.setSimTruePose(new Pose2d(9.0, 9.0, Rotation2d.ZERO)); // does nothing
                    for (int i = 0; i < 6; i++) {
                        roll(1.0);
                        real.periodic();
                    }
                    assertEquals(3.11, real.getSimTruePose().getX(), 1e-9); // less one baseline
                    assertEquals(real.getPose(), real.getSimTruePose());
                });
    }

    // --- The odometry thread ------------------------------------------------------------------

    /** Nothing else starts it, and without it a real robot gets no odometry samples at all. */
    @Test
    void buildingADriveStartsTheOdometryThread() throws Exception {
        Field instance = PhoenixOdometryThread.class.getDeclaredField("instance");
        instance.setAccessible(true);
        PhoenixOdometryThread before = (PhoenixOdometryThread) instance.get(null);
        PhoenixOdometryThread thread = new PhoenixOdometryThread();
        thread.makeTimestampQueue();
        instance.set(null, thread);
        try {
            SwerveDrive other = new SwerveDrive(config(), gyro, io[FL], io[FR], io[BL], io[BR]);
            CommandScheduler.getInstance().unregisterSubsystem(other);
            assertTrue(thread.isAlive());
        } finally {
            instance.set(null, before);
            thread.interrupt();
            thread.join(5000);
        }
        assertFalse(thread.isAlive(), "left running for the tests after this one");
    }

    private static SwerveConfig config() {
        return config(WHEEL_RADIUS, WHEEL_RADIUS, WHEEL_RADIUS, WHEEL_RADIUS);
    }

    private static SwerveConfig config(double... wheelRadii) {
        return new SwerveConfig(
                null,
                0,
                null,
                module(HALF_BASE, HALF_BASE, wheelRadii[0]),
                module(HALF_BASE, -HALF_BASE, wheelRadii[1]),
                module(-HALF_BASE, HALF_BASE, wheelRadii[2]),
                module(-HALF_BASE, -HALF_BASE, wheelRadii[3]),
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
            module(double x, double y, double wheelRadius) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = wheelRadius;
        return m;
    }
}
