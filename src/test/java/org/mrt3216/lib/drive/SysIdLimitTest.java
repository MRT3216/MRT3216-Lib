// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** The drive SysId tests end before the robot runs out of floor. */
class SysIdLimitTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double DT = 0.02;
    /** Written out, not read from the code: a bigger default must fail here before it meets a wall. */
    private static final double DEFAULT_ROOM_METERS = 5.0;
    /** Speed per volt and how fast the speed gets there: a robot that tops out at 4.5 m/s. */
    private static final double MPS_PER_VOLT = 4.5 / 12.0;

    private static final double TIME_CONSTANT_SECS = 0.25;
    /** How the robot slows at 0 V with the motors in brake mode. */
    private static final double BRAKING_MPS2 = 3.0;

    private static final class FakeModuleIO implements ModuleIO {
        double volts = 0.0;
        double speed = 0.0;
        double meters = 7.0; // the count never starts at zero on a real robot
        boolean reporting = true;
        boolean broken = false;

        void step() {
            double wanted = volts * MPS_PER_VOLT;
            if (volts == 0.0) {
                speed -= Math.clamp(speed, -BRAKING_MPS2 * DT, BRAKING_MPS2 * DT);
            } else {
                speed += (wanted - speed) * DT / TIME_CONSTANT_SECS;
            }
            meters += speed * DT;
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            if (reporting) {
                inputs.drivePositionRad = meters / WHEEL_RADIUS;
                inputs.driveVelocityRadPerSec = speed / WHEEL_RADIUS;
            }
            if (broken) {
                inputs.drivePositionRad = Double.NaN;
            }
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnPosition = Rotation2d.ZERO;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            volts = output;
        }
    }

    private final FakeModuleIO[] io = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private final SwerveDrive drive =
            new SwerveDrive(config(), new GyroIO() {}, io[0], io[1], io[2], io[3]);
    private double topSpeed = 0.0;

    @BeforeEach
    void pause() {
        assertTrue(HAL.initialize());
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        SimHooks.pauseTiming();
    }

    @AfterEach
    void resume() {
        SimHooks.resumeTiming();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private void step() {
        for (FakeModuleIO module : io) {
            module.step();
            topSpeed = Math.max(topSpeed, Math.abs(module.speed));
        }
        SimHooks.stepTiming(DT);
        drive.periodic();
    }

    /** Runs the test until it ends by itself, lets the robot roll to a stop; meters travelled. */
    private double run(Command test) {
        double start = io[0].meters;
        step();
        test.initialize();
        int loops = 0;
        while (!test.isFinished() && loops++ < 1000) {
            test.execute();
            step();
        }
        assertTrue(test.isFinished(), "it must end by itself");
        test.end(false);
        assertEquals(0.0, io[0].volts, 0.0, "the motors are off after the test");
        while (Math.abs(io[0].speed) > 1e-6) {
            step();
        }
        return io[0].meters - start;
    }

    @Test
    void theStepTestStaysInsideTheDefaultRoom() {
        double traveled = run(drive.sysIdDynamic(Direction.FORWARD));
        assertTrue(traveled < DEFAULT_ROOM_METERS + 0.1, "used " + traveled + " m");
        assertTrue(traveled > 3.0, "still long enough to be useful, used " + traveled + " m");
    }

    @Test
    void theRampTestStaysInsideTheDefaultRoomInReverse() {
        double traveled = run(drive.sysIdQuasistatic(Direction.REVERSE));
        assertTrue(traveled > -DEFAULT_ROOM_METERS - 0.1, "used " + traveled + " m");
        assertTrue(traveled < -3.0, "still long enough to be useful, used " + traveled + " m");
    }

    @Test
    void aSmallerRoomIsRespected() {
        double traveled = run(drive.sysIdDynamic(Direction.FORWARD, 2.5));
        assertTrue(traveled < 2.6, "used " + traveled + " m");
        assertTrue(traveled > 1.5, "it does use the room, used " + traveled + " m");
    }

    @Test
    void theSpeedLimitEndsALongRamp() {
        run(drive.sysIdQuasistatic(Direction.FORWARD, 100.0));
        assertTrue(topSpeed < SwerveDrive.SYSID_MAX_SPEED_MPS + 0.1, "reached " + topSpeed + " m/s");
        assertTrue(topSpeed > SwerveDrive.SYSID_MAX_SPEED_MPS - 0.1, "reached " + topSpeed + " m/s");
    }

    /** Refused while the command is built, so there is nothing to schedule and no voltage. */
    @Test
    void aRoomThatIsNotARealDistanceIsRefused() {
        double[] rooms = {
            Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, 0.0, -0.0, -5.0
        };
        for (double room : rooms) {
            for (Direction direction : Direction.values()) {
                assertThrows(
                        IllegalArgumentException.class,
                        () -> drive.sysIdDynamic(direction, room),
                        "step test in " + room + " m");
                assertThrows(
                        IllegalArgumentException.class,
                        () -> drive.sysIdQuasistatic(direction, room),
                        "ramp test in " + room + " m");
            }
        }
        step();
        for (FakeModuleIO module : io) {
            assertEquals(0.0, module.volts, "no voltage");
        }
    }

    /** With no distance to go by, the test must end, not run on to its time limit. */
    @Test
    void aWheelDistanceThatIsNotARealNumberEndsTheTest() {
        step();
        io[0].broken = true;
        double traveled = run(drive.sysIdDynamic(Direction.FORWARD));
        assertTrue(traveled < 0.1, "used " + traveled + " m");
    }

    @Test
    void aModuleThatStopsReportingDoesNotHideTheDistance() {
        step();
        io[0].reporting = false;
        double traveled = run(drive.sysIdDynamic(Direction.FORWARD));
        assertTrue(traveled < DEFAULT_ROOM_METERS + 0.1, "used " + traveled + " m");
        assertTrue(traveled > 3.0, "the test still runs, used " + traveled + " m");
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
                4.5,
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
