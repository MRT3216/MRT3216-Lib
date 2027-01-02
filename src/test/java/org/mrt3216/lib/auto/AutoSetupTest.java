// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * The warmup must not take the path of a real command, with the real scheduler, PathPlanner and
 * pathfinder. Time stands still except for the 20 ms steps; only the pathfinder's own thread runs in
 * real time, and every step that needs its path waits for it.
 */
class AutoSetupTest {
    private static final double DT = 0.02;
    private static final Pose2d START = new Pose2d(2.0, 4.0, Rotation2d.ZERO);
    private static final Pose2d GOAL = new Pose2d(6.0, 4.0, Rotation2d.ZERO);

    /** A drive that moves exactly as it is told; it keeps the last speed, as the real one does. */
    private static final class PerfectDrive extends SwerveDrive {
        Pose2d pose = START;
        ChassisVelocities velocities = new ChassisVelocities();
        boolean positionLost = false;

        PerfectDrive() {
            super(config(), new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {});
        }

        @Override
        public void periodic() {}

        @Override
        public Pose2d getPose() {
            return pose;
        }

        @Override
        public boolean isPositionLost() {
            return positionLost;
        }

        @Override
        public ChassisVelocities getChassisVelocities() {
            return velocities;
        }

        @Override
        public void runVelocity(ChassisVelocities commanded) {
            velocities = commanded;
        }

        void move() {
            Translation2d step =
                    new Translation2d(velocities.vx * DT, velocities.vy * DT).rotateBy(pose.getRotation());
            pose =
                    new Pose2d(
                            pose.getTranslation().plus(step),
                            pose.getRotation().plus(new Rotation2d(velocities.omega * DT)));
        }
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SlipCurrent = 60.0;
        return m;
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
                5.0, // near the motor's free speed: PathPlanner takes the torque left there as friction
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                DCMotor.getKrakenX60(1),
                new PIDConstants(5.0),
                new PIDConstants(5.0));
    }

    private final CommandScheduler scheduler = CommandScheduler.getInstance();
    private PerfectDrive drive;

    @BeforeEach
    void boot() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        setEnabled(false);
        scheduler.cancelAll();
        AutoBuilder.resetForTesting();
        drive = new PerfectDrive();
        AutoSetup.configurePathPlanner(drive, 2.5);
    }

    @AfterEach
    void shutDown() {
        scheduler.cancelAll();
        scheduler.unregisterSubsystem(drive);
        AutoBuilder.resetForTesting();
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    private static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(DT);
            scheduler.run();
            drive.move();
        }
    }

    /** Until the pathfinder has a path, and has stopped improving it: no other one will follow. */
    private static void awaitTheLastPath() throws InterruptedException {
        long end = System.nanoTime() + 10_000_000_000L;
        while (!Pathfinding.isNewPathAvailable() && System.nanoTime() < end) {
            Thread.sleep(5);
        }
        Thread.sleep(300);
        assertTrue(Pathfinding.isNewPathAvailable(), "the pathfinder never answered");
    }

    /**
     * @param loopsBefore how long the robot had been disabled since the code started
     */
    private void drivesToTheGoal(int loopsBefore) throws InterruptedException {
        awaitTheLastPath();
        loops(loopsBefore);
        setEnabled(true);
        Command toGoal = AutoBuilder.pathfindToPose(GOAL, new PathConstraints(3.0, 3.0, 6.0, 6.0));
        scheduler.schedule(toGoal);
        awaitTheLastPath(); // the worst case: it is ready before the first loop
        loops(150); // 3 s for 4 m
        assertFalse(scheduler.isScheduled(toGoal), "still driving, at " + drive.pose);
        assertEquals(GOAL.getX(), drive.pose.getX(), 0.1);
        assertEquals(GOAL.getY(), drive.pose.getY(), 0.1);
        assertEquals(0.0, drive.velocities.vx, 1e-9, "stopped at the end");
    }

    @Test
    void aPathRightAfterARestartIsDriven() throws InterruptedException {
        drivesToTheGoal(0);
    }

    @Test
    void aPathWhileTheWarmupIsHalfwayIsDriven() throws InterruptedException {
        drivesToTheGoal(50);
    }

    /** Whether the warmup has ended since this was called. */
    private boolean[] warmupEnds() {
        boolean[] ended = {false};
        scheduler.onCommandFinish(command -> ended[0] |= command.getName().equals("PathfindingWarmup"));
        return ended;
    }

    /** Robots get the no-auto alert from the chooser alone, with no code of their own. */
    @Test
    void theAutoChooserIsWatchedForNone() {
        LoggedNetworkChooser<Command> chooser = AutoSetup.buildAutoChooser("Auto Choices");
        assertEquals("None", chooser.get().getName(), "PathPlanner's default is now ours");
    }

    /** For good: it must not go on at the next disable, with a path that is not its own. */
    @Test
    void theWarmupEndsWhenTheRobotIsEnabled() throws InterruptedException {
        boolean[] ended = warmupEnds();
        awaitTheLastPath();
        loops(10);
        assertFalse(ended[0]);
        setEnabled(true);
        loops(1);
        assertTrue(ended[0]);
    }

    @Test
    void theWarmupRunsToItsEndWhileDisabled() throws InterruptedException {
        boolean[] ended = warmupEnds();
        awaitTheLastPath();
        loops(1);
        assertFalse(Pathfinding.isNewPathAvailable(), "the warmup did not take its path");
        loops(100);
        assertFalse(ended[0], "it has not followed the path yet");
        loops(300);
        assertTrue(ended[0]);
    }

    /** A 4 m path planned for 2 m/s. */
    private static Command straightPath() {
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(START, GOAL),
                        new PathConstraints(2.0, 2.0, 6.0, 6.0),
                        null,
                        new GoalEndState(0.0, Rotation2d.ZERO));
        path.preventFlipping = true;
        return AutoBuilder.followPath(path);
    }

    /** A fresh start with this limit, or with none. */
    private void bootWithLimit(double limit) {
        shutDown();
        boot();
        AutoBuilder.resetForTesting();
        if (Double.isInfinite(limit)) {
            AutoSetup.configurePathPlanner(drive);
        } else {
            AutoSetup.configurePathPlanner(drive, limit);
        }
    }

    /** Along {@link #straightPath}; the position jumps back by some meters after so many loops. */
    private double[] fastestAndLastX(double jump, int jumpAtLoop) {
        setEnabled(true);
        loops(1);
        Command follow = straightPath();
        scheduler.schedule(follow);
        double fastest = 0.0;
        for (int i = 0; i < 400 && (i == 0 || scheduler.isScheduled(follow)); i++) {
            if (i == jumpAtLoop) {
                drive.pose = new Pose2d(drive.pose.getX() - jump, drive.pose.getY(), Rotation2d.ZERO);
            }
            loops(1);
            fastest = Math.max(fastest, Math.hypot(drive.velocities.vx, drive.velocities.vy));
        }
        assertFalse(scheduler.isScheduled(follow));
        return new double[] {fastest, drive.pose.getX()};
    }

    /** The whole auto ends, not only the path: what came after it would run from the wrong place. */
    @Test
    void anAutoEndsWhenThePositionIsLostAndDoesNotDriveAgain() {
        setEnabled(true);
        loops(1);
        boolean[] nextStep = {false};
        Command auto = Commands.sequence(straightPath(), Commands.runOnce(() -> nextStep[0] = true));
        scheduler.schedule(auto);
        loops(50);
        assertTrue(drive.velocities.vx > 0.5, "driving first");
        drive.positionLost = true;
        loops(1);
        assertFalse(scheduler.isScheduled(auto));
        assertStopped();
        drive.positionLost = false;
        loops(150);
        assertStopped();
        assertFalse(nextStep[0], "the step after the path ran");
    }

    @Test
    void anAutoStartedWithThePositionAlreadyLostDoesNotDriveOrGoOn() {
        setEnabled(true);
        loops(1);
        boolean[] nextStep = {false};
        drive.positionLost = true;
        Command auto = Commands.sequence(straightPath(), Commands.runOnce(() -> nextStep[0] = true));
        scheduler.schedule(auto);
        loops(50);
        assertFalse(scheduler.isScheduled(auto));
        assertStopped();
        assertFalse(nextStep[0], "the step after the path ran");
    }

    /** At the goal already, pathfinding commands once, as it starts. */
    @Test
    void pathfindingWithThePositionAlreadyLostAtTheGoalDoesNotGoOn() {
        setEnabled(true);
        loops(1);
        boolean[] nextStep = {false};
        drive.pose = GOAL;
        drive.positionLost = true;
        Command auto =
                Commands.sequence(
                        AutoBuilder.pathfindToPose(GOAL, new PathConstraints(2.0, 2.0, 6.0, 6.0)),
                        Commands.runOnce(() -> nextStep[0] = true));
        scheduler.schedule(auto);
        loops(50);
        assertFalse(scheduler.isScheduled(auto));
        assertStopped();
        assertFalse(nextStep[0], "the step after the pathfinding ran");
    }

    private void assertStopped() {
        assertEquals(0.0, drive.velocities.vx, 1e-9);
        assertEquals(0.0, drive.velocities.vy, 1e-9);
        assertEquals(0.0, drive.velocities.omega, 1e-9);
    }

    @Test
    void aPositionJumpInAPathIsNotChasedFasterThanTheCap() {
        for (double limit : new double[] {2.5, 2.2}) {
            for (double jump : new double[] {0.3, 1.0}) {
                bootWithLimit(limit);
                double[] result = fastestAndLastX(jump, 50);
                String what = " after a jump of " + jump + " m with a limit of " + limit;
                assertEquals(limit, result[0], 1e-6, "top speed" + what);
                assertEquals(GOAL.getX(), result[1], 0.05, "the end" + what);
            }
        }
    }

    /**
     * 0.2 s before the planned end there is no time to make up a jump: the command ends on time and the
     * robot stops short, with a limit or without one. The limit can only add to the distance.
     */
    @Test
    void aJumpLateInAPathLeavesTheRobotShortWithOrWithoutALimit() {
        for (double jump : new double[] {0.3, 1.0}) {
            bootWithLimit(Double.POSITIVE_INFINITY);
            double shortFree = GOAL.getX() - fastestAndLastX(jump, 140)[1];
            bootWithLimit(2.5);
            double[] capped = fastestAndLastX(jump, 140);
            double shortCapped = GOAL.getX() - capped[1];
            String what = " for a jump of " + jump + " m: " + shortFree + " free, " + shortCapped + " capped";

            assertTrue(capped[0] <= 2.5 + 1e-6, "top speed " + capped[0] + what);
            assertTrue(shortFree > 0.05, "short without a limit" + what);
            assertTrue(shortCapped >= shortFree - 0.005, "no better with a limit" + what);
            assertTrue(shortCapped < 0.6 * jump, "most of the way still" + what);
        }
    }

    /** What the drive is told right after the position jumped sideways, back and around in a path. */
    private ChassisVelocities commandAfterADiagonalJump() {
        setEnabled(true);
        loops(1);
        scheduler.schedule(straightPath());
        loops(50);
        drive.pose =
                new Pose2d(drive.pose.getX() - 0.6, drive.pose.getY() + 0.4, Rotation2d.fromDegrees(20.0));
        loops(1);
        return drive.velocities;
    }

    @Test
    void theCapKeepsTheDirectionAndTheTurningSpeedAndIsOffUnlessAskedFor() {
        ChassisVelocities capped = commandAfterADiagonalJump();
        bootWithLimit(Double.POSITIVE_INFINITY);
        ChassisVelocities free = commandAfterADiagonalJump();

        // 2 m/s planned, plus 5 times the error of 0.6 m and 0.4 m; turning back at 5 times 20 degrees.
        double freeSpeed = Math.hypot(free.vx, free.vy);
        assertEquals(Math.hypot(2.0 + 5.0 * 0.6, 5.0 * 0.4), freeSpeed, 0.3);
        assertEquals(-5.0 * Math.toRadians(20.0), free.omega, 0.1);

        assertEquals(free.vx * 2.5 / freeSpeed, capped.vx, 1e-6);
        assertEquals(free.vy * 2.5 / freeSpeed, capped.vy, 1e-6);
        assertEquals(free.omega, capped.omega, 1e-6);

        // A limit above what is asked for changes nothing.
        bootWithLimit(freeSpeed + 0.5);
        ChassisVelocities underTheLimit = commandAfterADiagonalJump();
        assertEquals(free.vx, underTheLimit.vx, 1e-6);
        assertEquals(free.vy, underTheLimit.vy, 1e-6);
        assertEquals(free.omega, underTheLimit.omega, 1e-6);
    }

    @Test
    void pathfindingIsCappedToo() throws InterruptedException {
        awaitTheLastPath();
        setEnabled(true);
        Command toGoal = AutoBuilder.pathfindToPose(GOAL, new PathConstraints(4.0, 4.0, 6.0, 6.0));
        scheduler.schedule(toGoal);
        awaitTheLastPath();
        double fastest = 0.0;
        for (int i = 0; i < 500 && scheduler.isScheduled(toGoal); i++) {
            loops(1);
            fastest = Math.max(fastest, Math.hypot(drive.velocities.vx, drive.velocities.vy));
        }
        assertFalse(scheduler.isScheduled(toGoal), "never ended, at " + drive.pose);
        assertEquals(2.5, fastest, 1e-6);
    }

    /** Passes already and must keep passing. */
    @Test
    void aPathWithoutAJumpIsDrivenAsPlanned() {
        double[] result = fastestAndLastX(0.0, 50);
        assertEquals(2.0, result[0], 0.05);
        assertEquals(GOAL.getX(), result[1], 0.05);
    }

    @Test
    void aLimitThatIsNotAboveZeroIsRefused() {
        for (double limit : new double[] {0.0, -1.0, Double.NaN}) {
            assertThrows(
                    IllegalArgumentException.class, () -> AutoSetup.configurePathPlanner(drive, limit));
        }
    }
}
