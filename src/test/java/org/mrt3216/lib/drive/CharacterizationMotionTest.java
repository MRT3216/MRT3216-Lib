// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * What the characterization commands make the robot do, loop by loop: how much voltage or speed, when
 * it starts and how fast it grows, and what they work out from the motion.
 */
class CharacterizationMotionTest {
    private static final double LOOP = 0.02;

    /** A drive motor that turns as soon as it gets a voltage: 0.15 V to start, 0.12 V per turn/s. */
    private static final class LinearModuleIO implements ModuleIO {
        double volts = 0.0;
        double easeOfTurning = 1.0;
        Rotation2d turnCommand = null;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.driveVelocityRadPerSec = (volts - 0.15) / 0.12 * easeOfTurning * 2.0 * Math.PI;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            volts = output;
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            turnCommand = rotation;
        }
    }

    /** A drive whose gyro, wheel angles and commanded turn the test handles itself. */
    private static final class SpinningDrive extends SwerveDrive {
        double yaw = 0.0;
        double[] wheels = {10.0, -20.0, 30.0, 0.0}; // the count never starts at zero on a real robot
        double omega = 0.0;
        /** Whether the yaw comes from the gyro in the loop where the measuring starts. */
        boolean gyroAtFirst = true;

        private int loop = 0;
        private int startLoop = -1;

        SpinningDrive() {
            super(
                    config(), new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {});
        }

        void turn(double radians, double wheelRadians) {
            yaw += radians;
            // Two wheels run backwards: which way a wheel points says nothing about its size.
            for (int i = 0; i < wheels.length; i++) {
                wheels[i] += i % 2 == 0 ? wheelRadians : -wheelRadians;
            }
        }

        @Override
        public Rotation2d getGyroRotation() {
            return new Rotation2d(yaw);
        }

        @Override
        public boolean isGyroYawFromGyro() {
            return loop != startLoop || gyroAtFirst;
        }

        @Override
        public double[] getWheelRadiusCharacterizationPositions() {
            startLoop = startLoop < 0 ? loop : startLoop;
            return wheels.clone();
        }

        @Override
        public void runVelocity(ChassisVelocities velocities) {
            assertEquals(0.0, velocities.vx);
            assertEquals(0.0, velocities.vy);
            omega = velocities.omega;
            loop++;
        }
    }

    private final ByteArrayOutputStream captured = new ByteArrayOutputStream();
    private PrintStream originalOut;
    private FakeMathClock mathClock;
    private SwerveDrive drive;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        originalOut = System.out;
        System.setOut(new PrintStream(captured, true, StandardCharsets.UTF_8));
        SimHooks.pauseTiming();
        mathClock = new FakeMathClock(); // the limit on the spin's speed-up reads this clock
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        if (drive != null) {
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        mathClock.close();
        SimHooks.resumeTiming();
        System.setOut(originalOut);
    }

    private void loops(double seconds) {
        for (int i = 0; i < Math.round(seconds / LOOP); i++) {
            SimHooks.stepTiming(LOOP);
            mathClock.nowSecs += LOOP;
            CommandScheduler.getInstance().run();
        }
    }

    private static void start(Command command) {
        CommandScheduler.getInstance().schedule(command);
        assertTrue(CommandScheduler.getInstance().isScheduled(command));
    }

    /** What the command printed, and forgets it. */
    private String cancel(Command command) {
        CommandScheduler.getInstance().cancel(command);
        CommandScheduler.getInstance().run();
        String text = captured.toString(StandardCharsets.UTF_8);
        captured.reset();
        return text;
    }

    private static double printed(String output, String name) {
        Matcher number = Pattern.compile(name + ": (-?[0-9.]+)").matcher(output);
        assertTrue(number.find(), "no " + name + " in: " + output);
        return Double.parseDouble(number.group(1));
    }

    private LinearModuleIO[] linearDrive() {
        LinearModuleIO[] io = {
            new LinearModuleIO(), new LinearModuleIO(), new LinearModuleIO(), new LinearModuleIO()
        };
        drive = new SwerveDrive(config(), new GyroIO() {}, io[0], io[1], io[2], io[3]);
        return io;
    }

    private static void assertVolts(double expected, double tolerance, LinearModuleIO[] io, String when) {
        for (LinearModuleIO module : io) {
            assertEquals(expected, module.volts, tolerance, when);
        }
    }

    /** Two seconds for the modules to turn straight, then a tenth of a volt more every second. */
    @Test
    void theFeedforwardRampWaitsForTheModulesAndThenGrowsSlowly() {
        LinearModuleIO[] io = linearDrive();
        Command ramp = DriveCommands.feedforwardCharacterization(drive);
        for (int run = 0; run < 2; run++) { // the second starts at nothing again
            start(ramp);
            for (int i = 0; i < 19; i++) {
                loops(0.1);
                assertVolts(0.0, 0.0, io, "run " + run + " after " + 0.1 * (i + 1) + " s");
                assertEquals(Rotation2d.ZERO, io[3].turnCommand);
            }
            loops(1.1);
            assertVolts(0.1, 0.01, io, "run " + run + ", 1 s into the ramp");
            loops(5.0);
            assertVolts(0.6, 0.01, io, "run " + run + ", 6 s into the ramp");
            cancel(ramp);
        }
    }

    /**
     * No two modules turn equally easily; the result is for their average, here 1. Each speed is read
     * one loop after its voltage, which is 0.002 V on the ramp.
     */
    @Test
    void theFeedforwardResultIsTheMotorsOwn() {
        LinearModuleIO[] io = linearDrive();
        io[0].easeOfTurning = 1.3;
        io[1].easeOfTurning = 0.9;
        io[2].easeOfTurning = 1.1;
        io[3].easeOfTurning = 0.7;
        Command ramp = DriveCommands.feedforwardCharacterization(drive);
        for (int run = 0; run < 2; run++) {
            start(ramp);
            loops(8.0);
            String output = cancel(ramp);
            assertEquals(0.15, printed(output, "kS"), 0.004, "run " + run);
            assertEquals(0.12, printed(output, "kV"), 0.002, "run " + run);
        }
    }

    /** With loops of another length, the first run's voltages belong to none of the second's speeds. */
    @Test
    void aFeedforwardRunUsesNothingOfTheOneBefore() {
        linearDrive();
        Command ramp = DriveCommands.feedforwardCharacterization(drive);
        start(ramp);
        for (int i = 0; i < 100; i++) {
            SimHooks.stepTiming(5 * LOOP);
            CommandScheduler.getInstance().run();
        }
        cancel(ramp);
        start(ramp);
        loops(8.0);
        String output = cancel(ramp);
        assertEquals(0.15, printed(output, "kS"), 0.004);
        assertEquals(0.12, printed(output, "kV"), 0.002);
    }

    @Test
    void aFitNeedsTwoDifferentSpeedsAndRealNumbers() {
        assertArrayEquals(
                new double[] {0.5, 0.25},
                DriveCommands.fitFeedforward(List.of(2.0, 6.0), List.of(1.0, 2.0)),
                1e-9,
                "two points make a line");
        double[] narrow =
                DriveCommands.fitFeedforward(List.of(10.0, 10.1, 10.2), List.of(2.7, 2.725, 2.75));
        assertNotNull(narrow, "a small range of speeds is still a range");
        assertEquals(0.25, narrow[1], 1e-6);

        assertNull(
                DriveCommands.fitFeedforward(
                        List.of(0.3, 0.3 + 1e-12, 0.3 - 1e-12), List.of(0.0, 0.1, 0.2)),
                "rounding noise is no speed");
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertNull(DriveCommands.fitFeedforward(List.of(1.0, bad, 3.0), List.of(0.1, 0.2, 0.3)), "speed " + bad);
            assertNull(DriveCommands.fitFeedforward(List.of(1.0, 2.0, 3.0), List.of(0.1, bad, 0.3)), "volts " + bad);
        }
    }

    /** It gains 0.05 rad/s every second, up to 0.25: too slow for the wheels to slip. */
    @Test
    void theWheelRadiusSpinSpeedsUpSlowlyAndStaysSlow() {
        SpinningDrive spinning = new SpinningDrive();
        drive = spinning;
        Command spin = DriveCommands.wheelRadiusCharacterization(drive);
        for (int run = 0; run < 2; run++) { // the second starts from standstill again
            start(spin);
            loops(1.0);
            assertEquals(0.05, spinning.omega, 0.003, "run " + run + " after 1 s");
            loops(3.0);
            assertEquals(0.20, spinning.omega, 0.003, "run " + run + " after 4 s");
            loops(6.0);
            assertEquals(0.25, spinning.omega, 1e-9, "run " + run + " after 10 s");
            cancel(spin);
        }
    }

    /** What the robot turns in the first second is not counted, on the gyro or on the wheels. */
    @Test
    void theWheelRadiusCountsOnlyTheTurningAfterTheFirstSecond() {
        SpinningDrive spinning = new SpinningDrive();
        drive = spinning;
        Command spin = DriveCommands.wheelRadiusCharacterization(drive);
        double base = drive.getConfig().driveBaseRadiusMeters();
        for (int way : new int[] {1, -1}) {
            start(spin);
            for (int i = 0; i < 9; i++) {
                loops(0.1);
                spinning.turn(way * 0.3, 7.0); // slipping
            }
            loops(0.2);
            for (int i = 0; i < 20; i++) {
                spinning.turn(way * 0.2, 0.2 * base / 0.05); // as a 5 cm wheel does
                loops(LOOP);
            }
            String output = cancel(spin);
            assertEquals(4.0, printed(output, "Gyro Delta"), 1e-3);
            assertEquals(4.0 * base / 0.05, printed(output, "Wheel Delta"), 1e-3);
            assertEquals(0.050, printed(output, "Wheel Radius"), 1e-9);
        }
    }

    @Test
    void aWheelRadiusNeedsHalfATurn() {
        for (double total : new double[] {3.1, 3.2}) { // half a turn is 3.14 rad
            SpinningDrive spinning = new SpinningDrive();
            drive = spinning;
            Command spin = DriveCommands.wheelRadiusCharacterization(drive);
            start(spin);
            loops(1.1);
            for (int i = 0; i < 10; i++) {
                spinning.turn(total / 10.0, 1.0);
                loops(LOOP);
            }
            String output = cancel(spin);
            assertEquals(total > Math.PI, output.contains("Characterization Results"), output);
            assertEquals(total < Math.PI, output.contains("the gyro turned only"), output);
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
    }

    /** The very first yaw came from the wheels, all the others from the gyro. */
    @Test
    void aGyroMissingOnlyAtTheStartSpoilsTheWheelRadiusToo() {
        for (boolean gyroAtFirst : new boolean[] {true, false}) {
            SpinningDrive spinning = new SpinningDrive();
            spinning.gyroAtFirst = gyroAtFirst;
            drive = spinning;
            Command spin = DriveCommands.wheelRadiusCharacterization(drive);
            start(spin);
            loops(1.1);
            for (int i = 0; i < 20; i++) {
                spinning.turn(0.2, 1.0);
                loops(LOOP);
            }
            String output = cancel(spin);
            assertEquals(gyroAtFirst, output.contains("Characterization Results"), output);
            assertEquals(!gyroAtFirst, output.contains("the gyro yaw came from the wheels"), output);
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
    }

    /** With the wheels still crooked, a SysId test would push the robot sideways. */
    @Test
    void aSysIdTestPointsTheWheelsStraightForASecondFirst() {
        for (boolean ramp : new boolean[] {false, true}) {
            LinearModuleIO[] io = linearDrive();
            Command test =
                    ramp ? drive.sysIdQuasistatic(Direction.FORWARD) : drive.sysIdDynamic(Direction.FORWARD);
            start(test);
            for (int i = 0; i < 9; i++) {
                loops(0.1);
                assertTrue(CommandScheduler.getInstance().isScheduled(test));
                for (LinearModuleIO module : io) {
                    assertEquals(Rotation2d.ZERO, module.turnCommand, "straight");
                    assertEquals(0.0, module.volts, "not driving yet");
                }
            }
            CommandScheduler.getInstance().cancel(test);
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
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
        m.WheelRadius = 0.05;
        return m;
    }
}
