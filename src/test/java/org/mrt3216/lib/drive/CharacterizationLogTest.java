// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** The results of the characterization commands in the log, each under its own name. */
class CharacterizationLogTest {
    private static final String KEY = "RealOutputs/Characterization/";
    private static final double LOOP = 0.1;

    @Test
    void theResultsReachTheLogUnderTheirOwnNames(@TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(LogProcess.class, directory, Map.of());
    }

    static final class LogProcess {
        private LogProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(LogProcess::check);
        }

        private static void check() {
            LogCapture log = LogCapture.startLogger();
            SimHooks.pauseTiming();
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            feedforward(log);
            wheelRadius(log);
        }
    }

    private static void loops(LogCapture log, int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(LOOP);
            log.loop(CommandScheduler.getInstance()::run);
        }
    }

    /** Turns the moment it gets a voltage: 0.15 V to start, 0.12 V per turn a second. */
    private static final class LinearModuleIO implements ModuleIO {
        private double volts = 0.0;

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.turnConnected = true;
            inputs.driveVelocityRadPerSec = (volts - 0.15) / 0.12 * 2.0 * Math.PI;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            volts = output;
        }
    }

    private static void feedforward(LogCapture log) {
        SwerveDrive drive =
                new SwerveDrive(
                        config(),
                        new GyroIO() {},
                        new LinearModuleIO(),
                        new LinearModuleIO(),
                        new LinearModuleIO(),
                        new LinearModuleIO());
        Command ramp = DriveCommands.feedforwardCharacterization(drive);
        CommandScheduler.getInstance().schedule(ramp);
        loops(log, 60);
        log.loop(ramp::cancel);
        // Each speed is read one loop after its voltage, and the ramp gains 0.01 V in one of these.
        assertEquals(0.15, log.number(KEY + "Drive/kS"), 0.015);
        assertEquals(0.12, log.number(KEY + "Drive/kV"), 0.005);
        CommandScheduler.getInstance().unregisterSubsystem(drive);
    }

    private static void wheelRadius(LogCapture log) {
        double[] turned = {0.0, 0.0}; // the robot, each wheel
        SwerveDrive drive =
                new SwerveDrive(
                        config(), new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}) {
                    @Override
                    public Rotation2d getGyroRotation() {
                        return new Rotation2d(turned[0]);
                    }

                    @Override
                    public boolean isGyroYawFromGyro() {
                        return true;
                    }

                    @Override
                    public double[] getWheelRadiusCharacterizationPositions() {
                        return new double[] {turned[1], turned[1], turned[1], turned[1]};
                    }
                };
        Command spin = DriveCommands.wheelRadiusCharacterization(drive);
        CommandScheduler.getInstance().schedule(spin);
        loops(log, 15);
        for (int i = 0; i < 20; i++) {
            turned[0] += 0.2;
            turned[1] += 0.2 * Math.sqrt(0.18) / 0.05; // wheels of 5 cm, sqrt(0.18) m from the center
            loops(log, 1);
        }
        log.loop(spin::cancel);
        assertEquals(4.0, log.number(KEY + "WheelRadius/GyroDeltaRad"), 1e-6);
        assertEquals(80.0 * Math.sqrt(0.18), log.number(KEY + "WheelRadius/WheelDeltaRad"), 1e-6);
        assertEquals(0.05, log.number(KEY + "WheelRadius/RadiusMeters"), 1e-9);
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
