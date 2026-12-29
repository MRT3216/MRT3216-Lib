// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.Arrays;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.auto.DriveToPose;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * {@link DriveToPose} on a whole {@link SwerveDrive} whose wheels stop reporting while the motors go
 * on turning at the last speed they were told.
 */
class LostPositionTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double DT = 0.02;

    /** A wheel that does what it is told at once, whether or not anybody hears from it. */
    private static final class FakeModuleIO implements ModuleIO {
        double speedRadPerSec = 0.0;
        double positionRad = 0.0;
        Rotation2d angle = Rotation2d.ZERO;
        boolean answers = true;
        /** The reading thread stopped, for every wheel: no samples, but the motors still answer. */
        boolean sampled = true;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.driveVelocityRadPerSec = speedRadPerSec;
            inputs.turnPosition = angle;
            int count = sampled ? 1 : 0;
            inputs.odometryTimestamps = new double[count];
            inputs.odometryDrivePositionsRad = new double[count];
            inputs.odometryTurnPositions = new Rotation2d[count];
            inputs.odometryValid = new boolean[count];
            Arrays.fill(inputs.odometryTimestamps, Timer.getTimestamp());
            Arrays.fill(inputs.odometryDrivePositionsRad, positionRad);
            Arrays.fill(inputs.odometryTurnPositions, angle);
            Arrays.fill(inputs.odometryValid, answers);
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            speedRadPerSec = velocityRadPerSec;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            speedRadPerSec = 0.0; // only ever told to stop here
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            angle = rotation;
        }
    }

    private final FakeModuleIO[] modules = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private SwerveDrive drive;

    @BeforeEach
    void start() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        drive = new SwerveDrive(config(), new GyroIO() {}, modules[0], modules[1], modules[2], modules[3]);
        loop();
        loop();
    }

    @AfterEach
    void putRight() {
        answerAll();
        loop(); // alerts are shared by every drive in this JVM, so none may stay on
        loop();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    private void answerAll() {
        for (FakeModuleIO module : modules) {
            module.answers = true;
            module.sampled = true;
        }
    }

    /** Lets the wheels turn for one loop, then reads them. */
    private void loop() {
        SimHooks.stepTiming(DT);
        for (FakeModuleIO module : modules) {
            module.positionRad += module.speedRadPerSec * DT;
        }
        drive.periodic();
    }

    private double trueX() {
        return modules[0].positionRad * WHEEL_RADIUS;
    }

    private DriveToPose underWay(double toX) {
        DriveToPose command =
                new DriveToPose(
                        drive,
                        () -> new Pose2d(toX, 0.0, Rotation2d.ZERO),
                        DriveToPose.Config.defaults(),
                        true);
        command.initialize();
        for (int i = 0; i < 40; i++) {
            command.execute();
            assertFalse(command.isFinished());
            loop();
        }
        assertTrue(drive.getChassisVelocities().vx > 2.0, "under way");
        return command;
    }

    /** Runs the command until it ends, as the scheduler does. */
    private int loopsUntilItEnds(DriveToPose command) {
        for (int i = 1; i <= 300; i++) {
            command.execute();
            if (command.isFinished()) {
                boolean arrived = command.atGoal();
                command.end(false);
                assertEquals(arrived, command.atGoal());
                return i;
            }
            loop();
        }
        throw new AssertionError("still driving after 6 s, at " + trueX() + " m");
    }

    private static boolean heldAlert() {
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.text.startsWith("Too few swerve modules"));
    }

    @Test
    void withTooFewWheelsHeardTheCommandStopsWithinTheLimitAndHasNotArrived() {
        for (int lost = 3; lost <= 4; lost++) {
            answerAll();
            loop();
            loop();
            drive.setPose(Pose2d.ZERO);
            DriveToPose command = underWay(8.0);
            for (int i = 0; i < lost; i++) {
                modules[i].answers = false;
            }
            double from = trueX();
            loop();
            int loops = loopsUntilItEnds(command);
            assertTrue(loops * DT >= 0.2 && loops * DT <= 0.3, lost + " lost: " + loops + " loops");
            assertFalse(command.atGoal());
            assertTrue(trueX() - from < 1.0, "drove on for " + (trueX() - from) + " m");
            double stopped = trueX();
            loop();
            loop();
            assertEquals(stopped, trueX(), 1e-9, "stands still");
            assertTrue(drive.isPositionLost());
        }
    }

    @Test
    void whenTheReadingThreadStopsTheCommandStopsAndTheAlertComesOn() {
        DriveToPose command = underWay(8.0);
        assertFalse(heldAlert());
        for (FakeModuleIO module : modules) {
            module.sampled = false;
        }
        loop();
        assertFalse(heldAlert(), "one loop without samples is normal");
        int loops = loopsUntilItEnds(command);
        assertTrue(loops * DT >= 0.2 && loops * DT <= 0.3, loops + " loops");
        assertFalse(command.atGoal());
        assertTrue(heldAlert());
    }

    /** One or two silent wheels, and a stall of three loops (60 ms), are not a lost position. */
    @Test
    void lostWheelsThatTheOthersCoverAndAShortStallChangeNothing() {
        DriveToPose command = underWay(4.0);
        for (FakeModuleIO module : modules) {
            module.sampled = false;
        }
        for (int i = 0; i < 3; i++) {
            loop();
            command.execute();
            assertFalse(command.isFinished());
        }
        answerAll();
        modules[0].answers = false;
        modules[3].answers = false;
        loop();
        loopsUntilItEnds(command);
        assertTrue(command.atGoal());
        assertEquals(drive.getPose().getX(), 4.0, 0.02);
        assertFalse(drive.isPositionLost());
    }

    /** On the target at speed, one missing sample made the speed zero and the command "arrived". */
    @Test
    void oneMissingSampleOnTheTargetAtSpeedIsNotArrived() {
        underWay(8.0);
        DriveToPose onTarget =
                new DriveToPose(drive, drive::getPose, DriveToPose.Config.defaults(), true);
        for (int i = 0; i < 3; i++) {
            modules[i].answers = false;
        }
        loop();
        assertTrue(modules[0].speedRadPerSec * WHEEL_RADIUS > 1.8);
        assertFalse(onTarget.atGoal());
        assertFalse(onTarget.isFinished());
    }

    @Test
    void aDriveThatNeverHeardItsWheelsHasNoPosition() {
        for (FakeModuleIO module : modules) {
            module.answers = false;
        }
        SwerveDrive silent =
                new SwerveDrive(config(), new GyroIO() {}, modules[0], modules[1], modules[2], modules[3]);
        assertTrue(silent.isPositionLost());
        silent.periodic();
        assertTrue(silent.isPositionLost());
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
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }
}
