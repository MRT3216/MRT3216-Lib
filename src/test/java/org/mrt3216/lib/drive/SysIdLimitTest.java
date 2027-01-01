// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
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

    /**
     * A wheel on the floor. As on a robot, what it reports is one loop old and the motor acts on a
     * voltage one loop after it was sent.
     */
    private static final class FakeModuleIO implements ModuleIO {
        /** The newest voltage sent, and the extremes so far. */
        double commandedVolts = 0.0;

        double highestVolts = 0.0;
        double lowestVolts = 0.0;
        private double appliedVolts = 0.0;
        double speed = 0.0;
        double meters = 7.0; // the count never starts at zero on a real robot
        private double lastSpeed = speed;
        private double lastMeters = meters;
        boolean reporting = true;
        /** Gains speed as hard as the tires allow, 10 m/s^2, all the way up. */
        boolean strong = false;
        /** Reported in place of the truth when set. */
        Double wrongSpeed = null;

        Double wrongMeters = null;

        void step() {
            lastSpeed = speed;
            lastMeters = meters;
            if (appliedVolts == 0.0) {
                speed -= Math.clamp(speed, -BRAKING_MPS2 * DT, BRAKING_MPS2 * DT);
            } else if (strong) {
                speed += Math.clamp(appliedVolts * MPS_PER_VOLT - speed, -10.0 * DT, 10.0 * DT);
            } else {
                speed += (appliedVolts * MPS_PER_VOLT - speed) * DT / TIME_CONSTANT_SECS;
            }
            meters += speed * DT;
            appliedVolts = commandedVolts;
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            if (reporting) {
                inputs.drivePositionRad = (wrongMeters != null ? wrongMeters : lastMeters) / WHEEL_RADIUS;
                inputs.driveVelocityRadPerSec =
                        (wrongSpeed != null ? wrongSpeed : lastSpeed) / WHEEL_RADIUS;
            }
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnPosition = Rotation2d.ZERO;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            commandedVolts = output;
            highestVolts = Math.max(highestVolts, output);
            lowestVolts = Math.min(lowestVolts, output);
        }
    }

    private FakeModuleIO[] io;
    private SwerveDrive drive;
    private double topSpeed;

    @BeforeEach
    void pause() {
        assertTrue(HAL.initialize());
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        SimHooks.pauseTiming();
        newRobot();
    }

    @AfterEach
    void resume() {
        clearScheduler();
        SimHooks.resumeTiming();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private static void clearScheduler() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
    }

    /** A robot standing still, alone in the scheduler, that has had its first loop. */
    private void newRobot() {
        clearScheduler();
        io =
                new FakeModuleIO[] {
                    new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
                };
        drive = new SwerveDrive(config(), new GyroIO() {}, io[0], io[1], io[2], io[3]);
        topSpeed = 0.0;
        step();
        step();
    }

    /** One robot loop, in WPILib's own order: read, then execute, then ask whether it is done. */
    private void step() {
        for (FakeModuleIO module : io) {
            module.step();
            topSpeed = Math.max(topSpeed, Math.abs(module.speed));
        }
        SimHooks.stepTiming(DT);
        CommandScheduler.getInstance().run();
    }

    private boolean isRunning(Command test) {
        return CommandScheduler.getInstance().isScheduled(test);
    }

    /** Runs the test until it ends by itself, lets the robot roll to a stop; meters travelled. */
    private double run(Command test) {
        double start = io[1].meters;
        CommandScheduler.getInstance().schedule(test);
        assertTrue(isRunning(test));
        for (int loops = 0; isRunning(test) && loops < 1500; loops++) {
            step();
        }
        assertFalse(isRunning(test), "it must end by itself");
        return rollToAStop() - start;
    }

    private double rollToAStop() {
        for (int loops = 0; loops < 200; loops++) {
            for (FakeModuleIO module : io) {
                assertEquals(0.0, module.commandedVolts, "the motors are off after the test");
            }
            step();
        }
        assertEquals(0.0, io[1].speed, 1e-9);
        return io[1].meters;
    }

    private Command test(boolean ramp, Direction direction, double room) {
        return ramp ? drive.sysIdQuasistatic(direction, room) : drive.sysIdDynamic(direction, room);
    }

    private static int sign(Direction direction) {
        return direction == Direction.FORWARD ? 1 : -1;
    }

    /** Not a centimeter over, and still long enough to be useful. */
    private static void assertUsedMostOf(double room, double traveled, String what) {
        assertTrue(traveled <= room, what + " used " + traveled + " m");
        assertTrue(traveled > 0.6 * room, what + " used only " + traveled + " m");
    }

    @Test
    void bothTestsStayInsideTheDefaultRoomInBothDirections() {
        for (Direction direction : Direction.values()) {
            newRobot();
            double step = run(drive.sysIdDynamic(direction)) * sign(direction);
            assertUsedMostOf(DEFAULT_ROOM_METERS, step, "step " + direction);
            newRobot();
            double ramp = run(drive.sysIdQuasistatic(direction)) * sign(direction);
            assertUsedMostOf(DEFAULT_ROOM_METERS, ramp, "ramp " + direction);
        }
    }

    /** In the shortest rooms the robot is still gaining speed when it has to stop. */
    @Test
    void bothTestsStayInsideTheRoomTheyAreGiven() {
        for (double room : new double[] {0.4, 0.7, 1.0, 1.5, 2.5, 4.0}) {
            for (Direction direction : Direction.values()) {
                for (boolean ramp : new boolean[] {false, true}) {
                    newRobot();
                    double traveled = run(test(ramp, direction, room)) * sign(direction);
                    String what = (ramp ? "ramp " : "step ") + direction + " in " + room + " m";
                    assertTrue(traveled <= room, what + " used " + traveled + " m");
                    assertTrue(traveled > 0.3 * room, what + " used only " + traveled + " m");
                }
            }
        }
    }

    /** The hardest case to stop: no reserve is left over for a braking distance set too short. */
    @Test
    void aRobotGainingSpeedAsFastAsItCanStaysInsideTheRoom() {
        for (double room : new double[] {0.8, 1.2, 1.6}) {
            for (Direction direction : Direction.values()) {
                newRobot();
                for (FakeModuleIO module : io) {
                    module.strong = true;
                }
                double traveled = run(drive.sysIdDynamic(direction, room)) * sign(direction);
                assertTrue(traveled <= room, "in " + room + " m used " + traveled + " m");
                assertTrue(traveled > 0.8 * room, "in " + room + " m used only " + traveled + " m");
            }
        }
    }

    @Test
    void theSecondTestMeasuresItsRoomFromWhereItStarts() {
        assertUsedMostOf(5.0, run(drive.sysIdDynamic(Direction.FORWARD)), "first");
        assertUsedMostOf(5.0, run(drive.sysIdDynamic(Direction.FORWARD)), "second");
    }

    /** 3.0 m/s is written out: a higher limit in the code must fail here. */
    @Test
    void threeMetersPerSecondEndsALongRampInBothDirections() {
        for (Direction direction : Direction.values()) {
            newRobot();
            run(drive.sysIdQuasistatic(direction, 100.0));
            // A ramp gains less than 0.01 m/s per loop, and has three loops to notice and react.
            assertEquals(3.0, topSpeed, 0.03, direction.toString());
        }
    }

    @Test
    void aRobotAlreadyAtTheSpeedLimitGetsNoVoltage() {
        for (double speed : new double[] {3.0, -3.0, 20.0, -20.0}) {
            for (boolean ramp : new boolean[] {false, true}) {
                newRobot();
                io[2].wrongSpeed = speed;
                run(test(ramp, Direction.FORWARD, 100.0));
                assertNoVoltageWasSent("reading " + speed + " m/s");
            }
        }
        newRobot();
        io[2].wrongSpeed = 2.99;
        Command test = drive.sysIdDynamic(Direction.FORWARD, 100.0);
        CommandScheduler.getInstance().schedule(test);
        runSeconds(1.5);
        assertTrue(isRunning(test));
        assertEquals(7.0, io[2].commandedVolts, 1e-9, "just under it, the test runs");
    }

    /** A button holds one command object and schedules it each time it is pressed. */
    @Test
    void theSameCommandRunsAgainFromWhereItThenStarts() {
        Command test = drive.sysIdDynamic(Direction.FORWARD, 2.0);
        double first = run(test);
        assertUsedMostOf(2.0, first, "the first run");
        assertUsedMostOf(2.0, run(test), "the second run"); // measured from its own start
    }

    /** It could not stop inside this room again after even one loop of driving. */
    @Test
    void aRoomTooSmallToStopInGetsNoVoltage() {
        for (Direction direction : Direction.values()) {
            newRobot();
            run(drive.sysIdDynamic(direction, 0.05));
            assertNoVoltageWasSent("in 5 cm");
        }
    }

    private void runSeconds(double seconds) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            step();
        }
    }

    private void assertNoVoltageWasSent(String when) {
        for (FakeModuleIO module : io) {
            assertEquals(0.0, module.highestVolts, when);
            assertEquals(0.0, module.lowestVolts, when);
        }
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
            assertEquals(0.0, module.commandedVolts, "no voltage");
        }
    }

    private static final double[] NOT_REAL = {
        Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
    };

    private static void breakReading(FakeModuleIO module, boolean speed, double value) {
        if (speed) {
            module.wrongSpeed = value;
        } else {
            module.wrongMeters = value;
        }
    }

    @Test
    void aReadingThatIsNotARealNumberAtTheStartMeansNoVoltage() {
        for (double bad : NOT_REAL) {
            for (boolean speed : new boolean[] {false, true}) {
                for (Direction direction : Direction.values()) {
                    for (int wheel : new int[] {0, 3}) {
                        newRobot();
                        breakReading(io[wheel], speed, bad);
                        run(drive.sysIdDynamic(direction));
                        assertNoVoltageWasSent((speed ? "speed " : "position ") + bad);
                    }
                }
            }
        }
    }

    /**
     * The voltage of that loop itself is checked: the command's end turns the motors off anyway, but
     * only after one more loop of driving if the limit is not checked first.
     */
    private void assertStopsBeforeDrivingAgain(boolean speed, double reading) {
        for (Direction direction : Direction.values()) {
            for (int wheel : new int[] {0, 3}) {
                String when = (speed ? "speed " : "position ") + reading + " " + direction;
                newRobot();
                Command test = drive.sysIdDynamic(direction);
                CommandScheduler.getInstance().schedule(test);
                runSeconds(1.5);
                assertTrue(isRunning(test), when);
                assertEquals(7.0 * sign(direction), io[wheel].commandedVolts, 1e-9, when);

                breakReading(io[wheel], speed, reading);
                for (FakeModuleIO module : io) {
                    module.highestVolts = 0.0;
                    module.lowestVolts = 0.0;
                }
                step();
                assertFalse(isRunning(test), when);
                assertNoVoltageWasSent(when);
                assertEquals(0.0, io[wheel].commandedVolts, when);
            }
        }
    }

    @Test
    void aReadingThatStopsBeingARealNumberStopsTheTestBeforeItDrivesAgain() {
        for (double bad : NOT_REAL) {
            assertStopsBeforeDrivingAgain(false, bad);
            assertStopsBeforeDrivingAgain(true, bad);
        }
    }

    @Test
    void reachingALimitStopsTheTestBeforeItDrivesAgain() {
        for (int way : new int[] {-1, 1}) {
            assertStopsBeforeDrivingAgain(true, 3.0 * way);
            assertStopsBeforeDrivingAgain(false, 7.0 + DEFAULT_ROOM_METERS * way); // it began at 7
        }
    }

    @Test
    void aModuleThatStopsReportingDoesNotHideTheDistance() {
        io[0].reporting = false;
        assertUsedMostOf(DEFAULT_ROOM_METERS, run(drive.sysIdDynamic(Direction.FORWARD)), "step");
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
