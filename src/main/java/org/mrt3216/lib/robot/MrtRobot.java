// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit templates, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.robot;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.mrt3216.lib.util.LoggedTracer;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.util.SystemLoadMonitor;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * Shared robot start-up for MRT3216 robots: AdvantageKit logging, build metadata (robot and Lib),
 * the wrong-robot check, command logging, loop timing, the low-battery alert and the system-load alerts. A robot's
 * {@code Robot} extends this, passes a {@link RobotSetup}, and builds its container in
 * {@link #createBody()}, which runs after the logger has started.
 */
public abstract class MrtRobot extends LoggedRobot {
    private final RobotSetup setup;
    private final RobotBody body;
    private final LowBatteryMonitor lowBattery;
    private final SystemLoadMonitor systemLoad = new SystemLoadMonitor();
    private final Timer disabledTimer = new Timer();
    private final Alert lowBatteryAlert =
            new Alert(
                    "Robot/LowBattery",
                    "Battery voltage is very low: turn off the robot or replace the battery.",
                    Alert.Level.MEDIUM);
    private Command autonomousCommand;

    /** @param setup this robot's start-up settings */
    protected MrtRobot(RobotSetup setup) {
        this.setup = setup;
        lowBattery =
                new LowBatteryMonitor(
                        setup.lowBatteryVolts(),
                        setup.lowBatteryDisabledSecs(),
                        setup.lowBatteryHysteresisVolts());

        recordMetadata(setup);

        String serial = "";
        if (setup.mode() == RobotMode.REAL) {
            serial = RobotController.getSerialNumber();
            Logger.recordMetadata("RobotSerial", serial);
        }

        switch (setup.mode()) {
            case REAL -> {
                // Log to a USB stick if one is plugged in, and publish to NetworkTables
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
            }
            case SIM -> Logger.addDataReceiver(new NT4Publisher());
            case REPLAY -> {
                // Run as fast as possible through a log picked in AdvantageScope
                setUseTiming(false);
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
            }
        }

        Logger.start();

        LoggedTunableNumber.setTuningMode(setup.tuningMode());
        if (setup.mode() == RobotMode.REAL) {
            RobotIdentity.checkAndAlert(setup.robotName(), setup.expectedSerial(), serial);
        }
        logActiveCommands();
        disabledTimer.start();

        body = createBody();
    }

    /**
     * Builds the robot's subsystems, bindings and autos. Called once, after logging has started.
     *
     * <p>It runs inside this class's constructor, so the subclass's own fields are not initialized
     * yet: build everything here (for example {@code return new RobotContainer();}) and do not read
     * the subclass's fields.
     *
     * @return the robot body
     */
    protected abstract RobotBody createBody();

    /** @return the robot body built by {@link #createBody()} */
    protected RobotBody body() {
        return body;
    }

    /** @return the setup this robot started with */
    protected RobotSetup setup() {
        return setup;
    }

    private static void recordMetadata(RobotSetup setup) {
        BuildInfo build = setup.build();
        Logger.recordMetadata("RobotName", setup.robotName());
        Logger.recordMetadata("ProjectName", build.projectName());
        Logger.recordMetadata("BuildDate", build.buildDate());
        Logger.recordMetadata("GitSHA", build.gitSha());
        Logger.recordMetadata("GitDate", build.gitDate());
        Logger.recordMetadata("GitBranch", build.gitBranch());
        Logger.recordMetadata("GitDirty", BuildInfo.describeDirty(build.dirty()));
        LibVersion lib = LibVersion.load();
        Logger.recordMetadata("LibGitSHA", lib.sha());
        Logger.recordMetadata("LibGitDate", lib.date());
        Logger.recordMetadata("LibGitDirty", lib.dirty());
        Logger.recordMetadata("TuningMode", Boolean.toString(setup.tuningMode()));
    }

    /** Logs which commands are running, so AdvantageScope can show them on the timeline. */
    private static void logActiveCommands() {
        Map<String, Integer> commandCounts = new HashMap<>();
        BiConsumer<Command, Boolean> logCommand =
                (Command command, Boolean active) -> {
                    String name = command.getName();
                    int count = commandCounts.getOrDefault(name, 0) + (active ? 1 : -1);
                    commandCounts.put(name, count);
                    Logger.recordOutput(
                            "CommandsUnique/" + name + "_" + Integer.toHexString(command.hashCode()),
                            active);
                    Logger.recordOutput("CommandsAll/" + name, count > 0);
                };
        CommandScheduler.getInstance().onCommandInitialize(command -> logCommand.accept(command, true));
        CommandScheduler.getInstance().onCommandFinish(command -> logCommand.accept(command, false));
        CommandScheduler.getInstance()
                .onCommandInterrupt(command -> logCommand.accept(command, false));
    }

    @Override
    public void robotPeriodic() {
        // Times each stage of the loop under LoggedTracer/ (the drive and vision record their own).
        LoggedTracer.reset();
        // Runs the scheduler: polls buttons, runs commands and calls every subsystem's periodic().
        CommandScheduler.getInstance().run();
        LoggedTracer.record("Commands");
        body.periodic();
        LoggedTracer.record("RobotContainer");
        updateLowBattery();
        systemLoad.update();
    }

    private void updateLowBattery() {
        double voltage = RobotController.getBatteryVoltage();
        Logger.recordOutput("Battery/Voltage", voltage);
        boolean enabled = RobotState.isEnabled();
        // The alert is for a battery that sat disabled, not a sag under load: restart the timer
        // every loop while enabled, so it measures time since the robot was last enabled.
        if (enabled) {
            disabledTimer.restart();
        }
        lowBatteryAlert.set(lowBattery.update(enabled, voltage, disabledTimer.get()));
    }

    @Override
    public void autonomousInit() {
        autonomousCommand = body.getAutonomousCommand();
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void teleopInit() {
        // Stop the auto when teleop starts.
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    /** Utility mode (was Test mode before 2027). */
    @Override
    public void utilityInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void simulationInit() {
        // Start the simulator on Blue 1 so alliance-dependent code has an alliance.
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
    }
}
