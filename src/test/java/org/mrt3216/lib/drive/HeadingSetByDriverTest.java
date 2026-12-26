// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.lang.reflect.Field;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogReplaySource;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.CapturedLog;
import org.mrt3216.lib.vision.VisionConsumer.HeadingControl;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;

/** Which pose resets can have been the driver, and that a replay takes that from the log. */
class HeadingSetByDriverTest {
    private static final String BY_DRIVER = "Drive/HeadingSet/ByDriver";

    private SwerveDrive drive;
    private HeadingControl control;
    private CapturedLog log;
    private Object replayBefore;

    @BeforeEach
    void start() throws ReflectiveOperationException {
        assertTrue(HAL.initialize());
        replayBefore = replaySource().get(null);
        log = new CapturedLog();
        drive =
                new SwerveDrive(
                        config(),
                        new GyroIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {});
        control = drive.headingControl().orElseThrow();
    }

    @AfterEach
    void stop() throws ReflectiveOperationException {
        replaySource().set(null, replayBefore);
        log.close();
        CommandScheduler.getInstance().unregisterSubsystem(drive);
        station(false, RobotMode.TELEOPERATED);
    }

    private static Field replaySource() throws ReflectiveOperationException {
        Field field = Logger.class.getDeclaredField("replaySource");
        field.setAccessible(true);
        return field;
    }

    private static void station(boolean enabled, RobotMode mode) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(mode);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    /** Any packet marks the station as attached, so this is without one. */
    private static void noStation() {
        station(false, RobotMode.TELEOPERATED);
        DriverStationSim.setDsAttached(false);
        DriverStationBackend.refreshData();
        assertFalse(RobotState.isDSAttached());
    }

    /** Sets the pose once and checks how it was counted. */
    private void assertSetPoseCounts(boolean byDriver, String when) {
        int sets = control.headingSetCount();
        int byDriverBefore = control.headingSetByDriverCount();
        drive.setPose(Pose2d.ZERO);
        assertEquals(sets + 1, control.headingSetCount(), when);
        assertEquals(byDriverBefore + (byDriver ? 1 : 0), control.headingSetByDriverCount(), when);
    }

    @Test
    void onlyAResetWithAStationAndOutsideAutoCanBeTheDriver() {
        noStation();
        assertSetPoseCounts(false, "the robot code's own start");
        assertFalse(log.inputs().get(BY_DRIVER, true));

        RobotMode[] modes = {RobotMode.TELEOPERATED, RobotMode.AUTONOMOUS};
        for (RobotMode mode : modes) {
            for (boolean enabled : new boolean[] {false, true}) {
                station(enabled, mode);
                boolean byDriver = !(enabled && mode == RobotMode.AUTONOMOUS);
                assertSetPoseCounts(byDriver, mode + ", enabled " + enabled);
                assertEquals(byDriver, log.inputs().get(BY_DRIVER, !byDriver), "in the log");
            }
        }
    }

    /** The computer that replays has no Driver Station, or one that says something else. */
    @Test
    void aReplayCountsWhatTheLogSays() throws ReflectiveOperationException {
        LogReplaySource source = table -> true;
        replaySource().set(null, source);

        noStation();
        log.inputs().put(BY_DRIVER, true);
        assertSetPoseCounts(true, "the driver, says the log");

        station(true, RobotMode.TELEOPERATED);
        log.inputs().put(BY_DRIVER, false);
        assertSetPoseCounts(false, "not the driver, says the log");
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
