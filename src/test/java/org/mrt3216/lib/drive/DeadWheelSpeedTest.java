// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.TestScheduler;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.command3.Scheduler;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.util.ImuMountCheck;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.SimHooks;

/** A module that stops answering keeps its last speed, which must not count as the robot's. */
class DeadWheelSpeedTest {
    private static final double EPS = 1e-6;
    private static final double WHEEL_RADIUS = 0.05;

    /** What is wrong with a module, and so why its speed is not what it does now. */
    enum Fault {
        DRIVE_MOTOR,
        TURN_MOTOR,
        /** Silent, but still inside the half second before it counts as disconnected. */
        LAST_SAMPLE,
        SPEED_NOT_A_NUMBER,
        ANGLE_NOT_A_NUMBER
    }

    private static final class FakeModuleIO implements ModuleIO {
        double speed = 0.0;
        Rotation2d angle = Rotation2d.ZERO;
        Fault fault = null;
        /** An older sample says nothing about now, so a module that works misses it here. */
        boolean missesTheFirstSample = true;

        void set(Translation2d motion) {
            speed = motion.getNorm();
            angle = motion.getAngle().orElse(Rotation2d.ZERO);
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = fault != Fault.DRIVE_MOTOR;
            inputs.turnConnected = fault != Fault.TURN_MOTOR;
            inputs.turnEncoderConnected = true;
            inputs.driveVelocityRadPerSec =
                    fault == Fault.SPEED_NOT_A_NUMBER ? Double.NaN : speed / WHEEL_RADIUS;
            inputs.turnPosition = fault == Fault.ANGLE_NOT_A_NUMBER ? new Rotation2d(Double.NaN) : angle;
            inputs.odometryTimestamps = new double[2];
            inputs.odometryDrivePositionsRad = new double[2];
            inputs.odometryTurnPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};
            inputs.odometryValid =
                    new boolean[] {
                        fault == Fault.LAST_SAMPLE || !missesTheFirstSample, fault != Fault.LAST_SAMPLE
                    };
        }
    }

    private static final class FakeGyroIO implements GyroIO {
        boolean connected = true;
        double yawRate = 0.0;

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = connected;
            inputs.diagnosticsConnected = connected;
            inputs.yawVelocityValid = connected;
            inputs.yawVelocityRadPerSec = yawRate;
            inputs.odometryYawTimestamps = new double[2];
            inputs.odometryYawPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};
        }
    }

    // Not a square: a robot whose center is not in the middle of its modules.
    private static final Translation2d[] PLACES = {
        new Translation2d(0.35, 0.25),
        new Translation2d(0.35, -0.25),
        new Translation2d(-0.2, 0.25),
        new Translation2d(-0.2, -0.25)
    };

    private final FakeGyroIO gyro = new FakeGyroIO();
    private final FakeModuleIO[] modules = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private SwerveDrive drive;

    @BeforeEach
    void start() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        drive = new SwerveDrive(config(), gyro, modules[0], modules[1], modules[2], modules[3]);
    }

    @AfterEach
    void putRight() {
        for (FakeModuleIO module : modules) {
            module.fault = null;
            module.missesTheFirstSample = false;
        }
        drive.periodic(); // twice: the first sample only sets the baselines
        drive.periodic(); // alerts are shared by every drive in this JVM, so none may stay on
        SimHooks.resumeTiming();
    }

    /** Every module that works measures this motion of the robot. The others keep what they had. */
    private void move(double vx, double vy, double omega) {
        for (int i = 0; i < 4; i++) {
            if (modules[i].fault == null) {
                modules[i].set(
                        new Translation2d(vx - omega * PLACES[i].getY(), vy + omega * PLACES[i].getX()));
            }
        }
        drive.periodic();
    }

    private void assertMeasured(double vx, double vy, double omega, String what) {
        ChassisVelocities measured = drive.getChassisVelocities();
        assertEquals(vx, measured.vx, EPS, what);
        assertEquals(vy, measured.vy, EPS, what);
        assertEquals(omega, measured.omega, EPS, what);
    }

    /** Any one or two modules, for any reason: the others know how the robot moves. */
    @Test
    void theModulesThatAnswerGiveTheSpeed() {
        for (Fault fault : Fault.values()) {
            for (int dead = 0; dead < 16; dead++) {
                if (Integer.bitCount(dead) > 2) {
                    continue;
                }
                for (FakeModuleIO module : modules) {
                    module.fault = null;
                }
                move(1.5, -2.0, 2.5);
                assertMeasured(1.5, -2.0, 2.5, "all answer");
                for (int i = 0; i < 4; i++) {
                    modules[i].fault = (dead >> i & 1) == 1 ? fault : null;
                }
                String what = fault + ", modules " + Integer.toBinaryString(dead);
                move(-0.5, 1.0, -1.5);
                assertMeasured(-0.5, 1.0, -1.5, what);
                move(0.0, 0.0, 0.0);
                assertMeasured(0.0, 0.0, 0.0, what + ", at rest");
            }
        }
    }

    /** One module can't tell driving from turning. The pose holds then, so the speed is zero too. */
    @Test
    void withOneModuleOrNoneTheSpeedIsZero() {
        for (int left = 0; left <= 4; left++) {
            for (FakeModuleIO module : modules) {
                module.fault = null;
            }
            move(1.5, -2.0, 2.5);
            for (int i = 0; i < 4; i++) {
                modules[i].fault = i == left ? null : Fault.DRIVE_MOTOR;
            }
            move(1.0, 1.0, 1.0);
            assertMeasured(0.0, 0.0, 0.0, "module " + left + " left");
        }
    }

    @Test
    void withoutTheGyroTheTurnRateLeavesTheDeadModuleOutToo() {
        move(0.0, 0.0, 3.0);
        gyro.connected = false;
        modules[2].fault = Fault.DRIVE_MOTOR;
        move(0.0, 0.0, 0.0);
        assertEquals(0.0, drive.yawRateRadPerSec(), EPS);
    }

    /** The robot stands on its target. Before, the lost motor's last speed kept the command going. */
    @Test
    void driveToPoseFinishesWithADeadDriveMotor() {
        move(2.5, 0.0, 0.0);
        modules[1].fault = Fault.DRIVE_MOTOR;
        move(1.0, 0.0, 0.0);
        DriveToPose command =
                new DriveToPose(drive, drive::getPose, DriveToPose.Config.defaults(), true);
        TestScheduler.clear(); // move() runs the drive's periodic itself
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        try {
            Scheduler scheduler = Scheduler.getDefault();
            scheduler.schedule(command);
            scheduler.run();
            assertTrue(scheduler.isRunning(command), "it still moves");
            move(0.0, 0.0, 0.0);
            scheduler.run();
            assertFalse(scheduler.isRunning(command));
        } finally {
            TestScheduler.clear();
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
        }
    }

    /** The gyro turns the other way than wheels that no longer answer: that proves nothing. */
    @Test
    void theMountCheckSkipsLoopsWithTooFewModules() {
        gyro.yawRate = -3.0;
        try (FakeMathClock clock = new FakeMathClock()) {
            move(0.0, 0.0, 3.0);
            for (int i = 1; i < 4; i++) {
                modules[i].fault = Fault.DRIVE_MOTOR;
            }
            spin(clock);
            assertEquals(ImuMountCheck.Verdict.UNKNOWN, drive.imuMountCheck().yawSense());
            modules[1].fault = null;
            spin(clock);
            assertEquals(ImuMountCheck.Verdict.WRONG, drive.imuMountCheck().yawSense());
        }
    }

    private void spin(FakeMathClock clock) {
        for (int i = 0; i < 100; i++) {
            SimHooks.stepTiming(0.02);
            clock.nowSecs += 0.02;
            move(0.0, 0.0, 3.0);
        }
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(PLACES[0]),
                module(PLACES[1]),
                module(PLACES[2]),
                module(PLACES[3]),
                4.0,
                250.0,
                true,
                null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(Translation2d place) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = place.getX();
        m.LocationY = place.getY();
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }
}
