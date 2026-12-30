// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.io.ByteArrayOutputStream;
import java.io.OutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * {@link DriveCommands} characterization: cancelling early prints why there is no result instead
 * of NaN (issue 69), and each run starts from fresh samples. The fake drive never moves, so a run
 * that gets past its start delay must also report that, not divide by zero.
 */
class DriveCharacterizationTest {
    private static final double LOOP = 0.02;

    private final ByteArrayOutputStream captured = new ByteArrayOutputStream();
    private PrintStream originalOut;

    @BeforeAll
    static void initHal() {
        HAL.initialize();
    }

    @BeforeEach
    void setUp() {
        originalOut = System.out;
        System.setOut(new PrintStream(new TeeStream(originalOut, captured), true, StandardCharsets.UTF_8));
        SimHooks.pauseTiming();
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
        System.setOut(originalOut);
    }

    @Test
    void feedforwardCancelledDuringSettleSaysNoSamples() {
        SwerveDrive drive = newDrive();
        Command ff = DriveCommands.feedforwardCharacterization(drive);

        schedule(ff);
        step(0.5); // still inside the 2 s settle delay
        cancel(ff);

        String out = output();
        assertTrue(out.contains("Drive FF Characterization: no samples collected"), out);
        assertFalse(out.contains("NaN"), out);
        assertFalse(out.contains("Results"), out);
    }

    @Test
    void feedforwardResetsItsSamplesOnEachRun() {
        SwerveDrive drive = newDrive();
        Command ff = DriveCommands.feedforwardCharacterization(drive);

        // First run gets past the settle delay and samples a drive that never speeds up.
        schedule(ff);
        step(2.1);
        for (int i = 0; i < 10; i++) {
            step(LOOP);
        }
        cancel(ff);
        String first = output();
        assertTrue(first.contains("Drive FF Characterization: the drive did not speed up"), first);
        assertFalse(first.contains("NaN"), first);

        // Second run cancelled in the settle delay: the first run's samples must be gone.
        captured.reset();
        schedule(ff);
        step(0.5);
        cancel(ff);
        String second = output();
        assertTrue(second.contains("Drive FF Characterization: no samples collected"), second);
        assertFalse(second.contains("NaN"), second);
    }

    @Test
    void wheelRadiusCancelledDuringFirstSecondSaysNoSamples() {
        SwerveDrive drive = newDrive();
        Command radius = DriveCommands.wheelRadiusCharacterization(drive);

        schedule(radius);
        step(0.5); // inside the 1 s wait before the first sample
        cancel(radius);

        String out = output();
        assertTrue(out.contains("Wheel Radius Characterization: no samples collected"), out);
        assertFalse(out.contains("NaN"), out);
        assertFalse(out.contains("Results"), out);
    }

    @Test
    void wheelRadiusResetsItsSampleFlagOnEachRun() {
        FakeGyroIO gyro = new FakeGyroIO();
        SwerveDrive drive = newDrive(gyro, new Wheels());
        Command radius = DriveCommands.wheelRadiusCharacterization(drive);

        // First run takes its sample, but the fake wheels never turn.
        schedule(radius);
        step(1.1);
        step(LOOP);
        step(LOOP);
        cancel(radius);
        String first = output();
        assertTrue(first.contains("Wheel Radius Characterization: the wheels did not move"), first);
        assertFalse(first.contains("NaN"), first);

        // Second run cancelled during the wait: the first run's flag must not carry over.
        captured.reset();
        schedule(radius);
        step(0.5);
        cancel(radius);
        String second = output();
        assertTrue(second.contains("Wheel Radius Characterization: no samples collected"), second);
        assertFalse(second.contains("NaN"), second);
    }

    @Test
    void wheelRadiusReportsTheRadiusFromGyroAndWheels() {
        FakeGyroIO gyro = new FakeGyroIO();
        Wheels wheels = new Wheels();
        SwerveDrive drive = newDrive(gyro, wheels);
        Command radius = DriveCommands.wheelRadiusCharacterization(drive);
        double baseRadius = drive.getConfig().driveBaseRadiusMeters();
        // Per loop: the gyro turns 0.2 rad and each wheel turns enough for a 0.05 m wheel.
        double gyroStep = 0.2;
        double wheelStep = gyroStep * baseRadius / 0.05;
        wheels.anglesDegrees = new double[] {135, 45, -135, -45}; // so they report the turn too

        schedule(radius);
        step(1.1);
        step(LOOP);
        for (int i = 0; i < 25; i++) {
            gyro.yawRad += gyroStep;
            wheels.positionRad += wheelStep;
            step(LOOP);
        }
        cancel(radius);

        String out = output();
        assertTrue(out.contains("Wheel Radius Characterization Results"), out);
        assertTrue(out.contains("Wheel Radius: 0.050 meters"), out);
        assertFalse(out.contains("NaN"), out);
    }

    @Test
    void wheelRadiusRefusesAResultWhenTheGyroDisconnects() {
        FakeGyroIO gyro = new FakeGyroIO();
        Wheels wheels = new Wheels();
        SwerveDrive drive = newDrive(gyro, wheels);
        Command radius = DriveCommands.wheelRadiusCharacterization(drive);

        schedule(radius);
        step(1.1);
        step(LOOP);
        for (int i = 0; i < 25; i++) {
            gyro.yawRad += 0.2;
            wheels.positionRad += 1.0;
            // Drops out partway: yaw would then be integrated from the wheels themselves.
            gyro.connected = i < 10;
            step(LOOP);
        }
        cancel(radius);

        String out = output();
        assertTrue(out.contains("Wheel Radius Characterization: the gyro yaw came from the wheels"), out);
        assertFalse(out.contains("Results"), out);
        assertFalse(out.contains("NaN"), out);
    }

    @Test
    void wheelRadiusRefusesAResultWhenAConnectedGyroMissesSamples() {
        FakeGyroIO gyro = new FakeGyroIO();
        Wheels wheels = new Wheels();
        SwerveDrive drive = newDrive(gyro, wheels);
        Command radius = DriveCommands.wheelRadiusCharacterization(drive);

        schedule(radius);
        step(1.1);
        step(LOOP);
        for (int i = 0; i < 25; i++) {
            gyro.yawRad += 0.2;
            wheels.positionRad += 1.0;
            // Still connected, but some loops have no yaw sample: those updates come from the wheels.
            gyro.sendSamples = i % 5 != 2;
            step(LOOP);
        }
        cancel(radius);

        String out = output();
        assertTrue(out.contains("Wheel Radius Characterization: the gyro yaw came from the wheels"), out);
        assertFalse(out.contains("Results"), out);
        assertFalse(out.contains("NaN"), out);
    }

    @Test
    void wheelRadiusRefusesAResultWhenTheGyroBarelyTurned() {
        FakeGyroIO gyro = new FakeGyroIO();
        Wheels wheels = new Wheels();
        SwerveDrive drive = newDrive(gyro, wheels);
        Command radius = DriveCommands.wheelRadiusCharacterization(drive);

        schedule(radius);
        step(1.1);
        step(LOOP);
        for (int i = 0; i < 5; i++) {
            gyro.yawRad += 0.1; // 0.5 rad in all, under half a turn
            wheels.positionRad += 1.0;
            step(LOOP);
        }
        cancel(radius);

        String out = output();
        assertTrue(out.contains("Wheel Radius Characterization: the gyro turned only"), out);
        assertFalse(out.contains("Results"), out);
        assertFalse(out.contains("NaN"), out);
    }

    @Test
    void fitFeedforwardRecoversALine() {
        List<Double> velocities = new ArrayList<>();
        List<Double> voltages = new ArrayList<>();
        for (int i = 0; i < 20; i++) {
            double v = i * 0.5;
            velocities.add(v);
            voltages.add(0.2 + 0.8 * v);
        }
        double[] fit = DriveCommands.fitFeedforward(velocities, voltages);
        assertNotNull(fit);
        assertEquals(0.2, fit[0], 1e-9);
        assertEquals(0.8, fit[1], 1e-9);
    }

    @Test
    void fitFeedforwardRefusesDataThatCannotGiveALine() {
        assertNull(DriveCommands.fitFeedforward(List.of(), List.of()));
        assertNull(DriveCommands.fitFeedforward(List.of(1.0), List.of(0.5)));
        // Every velocity the same (wheels never moved): the old code divided by zero here.
        assertNull(DriveCommands.fitFeedforward(List.of(0.0, 0.0, 0.0), List.of(0.0, 0.1, 0.2)));
        assertNull(DriveCommands.fitFeedforward(List.of(0.3, 0.3, 0.3), List.of(0.0, 0.1, 0.2)));
    }

    private static void schedule(Command command) {
        CommandScheduler scheduler = CommandScheduler.getInstance();
        scheduler.schedule(command);
        scheduler.run();
        assertTrue(scheduler.isScheduled(command), "command should be running");
    }

    /** Advances simulated time, then runs one scheduler loop. */
    private static void step(double seconds) {
        SimHooks.stepTiming(seconds);
        CommandScheduler.getInstance().run();
    }

    private static void cancel(Command command) {
        CommandScheduler scheduler = CommandScheduler.getInstance();
        scheduler.cancel(command);
        scheduler.run();
    }

    private String output() {
        System.out.flush();
        return captured.toString(StandardCharsets.UTF_8);
    }

    private static SwerveDrive newDrive() {
        return new SwerveDrive(
                config(), new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {});
    }

    private static SwerveDrive newDrive(FakeGyroIO gyro, Wheels wheels) {
        return new SwerveDrive(
                config(),
                gyro,
                new FakeModuleIO(wheels, 0),
                new FakeModuleIO(wheels, 1),
                new FakeModuleIO(wheels, 2),
                new FakeModuleIO(wheels, 3));
    }

    /** A gyro whose yaw and connection the test sets; one odometry sample per loop. */
    private static final class FakeGyroIO implements GyroIO {
        boolean connected = true;
        boolean sendSamples = true;
        double yawRad = 0.0;

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = connected;
            inputs.yawPosition = new Rotation2d(yawRad);
            inputs.odometryYawTimestamps = sendSamples ? new double[] {Timer.getTimestamp()} : new double[0];
            inputs.odometryYawPositions = sendSamples ? new Rotation2d[] {new Rotation2d(yawRad)} : new Rotation2d[0];
        }
    }

    /** Drive position shared by the four fake modules (all wheels turn together). */
    private static final class Wheels {
        double positionRad = 0.0;
        double[] anglesDegrees = {0, 0, 0, 0};
    }

    /** A module whose angle and drive position the test sets; one odometry sample per loop. */
    private static final class FakeModuleIO implements ModuleIO {
        private final Wheels wheels;
        private final int index;

        FakeModuleIO(Wheels wheels, int index) {
            this.wheels = wheels;
            this.index = index;
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.drivePositionRad = wheels.positionRad;
            inputs.turnPosition = Rotation2d.fromDegrees(wheels.anglesDegrees[index]);
            inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryDrivePositionsRad = new double[] {wheels.positionRad};
            inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
        }
    }

    /** Writes to two streams, so the captured output still shows in the test log. */
    private static final class TeeStream extends OutputStream {
        private final OutputStream a;
        private final OutputStream b;

        TeeStream(OutputStream a, OutputStream b) {
            this.a = a;
            this.b = b;
        }

        @Override
        public void write(int value) throws java.io.IOException {
            a.write(value);
            b.write(value);
        }

        @Override
        public void write(byte[] bytes, int off, int len) throws java.io.IOException {
            a.write(bytes, off, len);
            b.write(bytes, off, len);
        }

        @Override
        public void flush() throws java.io.IOException {
            a.flush();
            b.flush();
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
