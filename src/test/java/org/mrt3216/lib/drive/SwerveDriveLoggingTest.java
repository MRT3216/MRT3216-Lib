// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionParams;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Transform3d;

/**
 * The drive's pose, module velocities and chassis velocities reach the log. These were written
 * with {@code @AutoLogOutput}, which AdvantageKit scans only in the robot's own package, so in
 * this library they were never recorded (issue 31). {@link SwerveDrive#periodic} now writes them
 * with {@code Logger.recordOutput}; this test fails if any of the keys goes missing.
 */
class SwerveDriveLoggingTest {
    private static final String[] REQUIRED_KEYS = {
        "/RealOutputs/SwerveStates/Measured",
        "/RealOutputs/SwerveChassisVelocities/Measured",
        "/RealOutputs/SwerveChassisVelocities/CommandedField",
        "/RealOutputs/Odometry/Robot",
        "/RealOutputs/Drive/OdometryGuard/Rejects",
        "/RealOutputs/Drive/OdometryGuard/RejectCounts",
        "/RealOutputs/Drive/OdometryGuard/Held"
    };

    /** Here because AdvantageKit's logger can start only once in a test run. */
    private static final String[] TAG_MAP_KEYS = {
        "/RealOutputs/Vision/Camera0/TagMapCheck/Mismatched",
        "/RealOutputs/Vision/Camera0/TagMapCheck/MedianErrorMeters",
        "/RealOutputs/Vision/Camera0/TagMapCheck/Samples"
    };

    /** Drive health inputs added for issue 34: supply current, temperature, faults, CAN bus. */
    private static final String[] HEALTH_KEYS = {
        "/Drive/Module0/DriveSupplyCurrentAmps",
        "/Drive/Module0/DriveTemperatureCelsius",
        "/Drive/Module0/DriveFaultField",
        "/Drive/Module0/OdometryValid",
        "/Drive/Module3/TurnSupplyCurrentAmps",
        "/Drive/Module3/TurnTemperatureCelsius",
        "/Drive/Module3/TurnFaultField",
        "/Drive/CanBus/BusUtilization",
        "/Drive/CanBus/BusOffCount",
        "/Drive/CanBus/ReceiveErrorCount",
        "/Drive/CanBus/Available",
        "/Drive/CanBus/StatusCode"
    };

    /** Here because AdvantageKit's logger can start only once in a test run. */
    private static final String MECHANISM_KEY = "/RealOutputs/Test/Logged/PositionLost";

    /** Keeps the newest table the logger sends out. */
    private static final class CaptureReceiver implements LogDataReceiver {
        volatile LogTable last;

        @Override
        public void putTable(LogTable table) {
            last = table;
        }
    }

    @Test
    void periodicRecordsTheDriveOutputs() throws InterruptedException {
        Logger.AdvancedHooks.disableRobotBaseCheck();
        CaptureReceiver receiver = new CaptureReceiver();
        Logger.addDataReceiver(receiver);
        Logger.start();
        try {
            var mechanism = loggedMechanism();
            SwerveDrive drive =
                    new SwerveDrive(
                            config(),
                            new GyroIO() {},
                            new ModuleIO() {},
                            warmModule(),
                            new ModuleIO() {},
                            new ModuleIO() {});

            Vision vision =
                    new Vision(
                            drive,
                            new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", List.of()),
                            Set.of(),
                            VisionParams.defaults(),
                            List.of(new CameraConfig("logged", Transform3d.ZERO)),
                            new VisionIO() {});
            CommandScheduler.getInstance().unregisterSubsystem(vision);

            Logger.AdvancedHooks.invokePeriodicBeforeUser();
            vision.periodic();
            drive.periodic();
            mechanism.periodic();
            Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);

            long deadline = System.currentTimeMillis() + 4000;
            while (receiver.last == null && System.currentTimeMillis() < deadline) {
                Thread.sleep(10);
            }
            assertNotNull(receiver.last, "no log table reached the receiver");
            Map<String, LogTable.LogValue> values = receiver.last.getAll(false);
            StringBuilder present = new StringBuilder();
            for (String k : values.keySet()) {
                if (k.startsWith("/RealOutputs")) {
                    present.append(k).append(" -> ").append(values.get(k).type).append("\n");
                }
            }
            for (String key : REQUIRED_KEYS) {
                assertTrue(values.containsKey(key), () -> "missing log key " + key + "; present:\n" + present);
            }
            for (String key : TAG_MAP_KEYS) {
                assertTrue(values.containsKey(key), () -> "missing tag map key " + key + "; present:\n" + present);
            }
            for (String key : HEALTH_KEYS) {
                assertTrue(
                        values.containsKey(key),
                        () -> "missing drive health key " + key + "; present:\n" + allKeys(values));
            }
            assertEquals(
                    41.0,
                    values.get("/Drive/Module1/DriveTemperatureCelsius").getDouble(),
                    "the log must hold what was read in this loop, not in the one before");
            assertTrue(values.containsKey(MECHANISM_KEY), () -> "missing " + MECHANISM_KEY + "; present:\n" + present);
        } finally {
            Logger.end();
        }
    }

    /** A module with a value to look for in the log. */
    private static ModuleIO warmModule() {
        return new ModuleIO() {
            @Override
            public void updateInputs(ModuleIOInputs inputs) {
                inputs.driveTemperatureCelsius = 41.0;
            }
        };
    }

    private static org.mrt3216.lib.mechanisms.BenchMechanism loggedMechanism() {
        var mechanism =
                new org.mrt3216.lib.mechanisms.BenchMechanism(
                        "Test/Logged", owner -> new org.mrt3216.lib.mechanisms.MechanismIO() {}, 0.02);
        org.wpilib.command2.CommandScheduler.getInstance().unregisterSubsystem(mechanism);
        return mechanism;
    }

    private static String allKeys(Map<String, LogTable.LogValue> values) {
        return String.join("\n", new java.util.TreeSet<>(values.keySet()));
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
