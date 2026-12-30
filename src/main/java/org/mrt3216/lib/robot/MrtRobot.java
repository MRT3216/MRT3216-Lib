// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit templates, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.robot;

import java.nio.file.Path;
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
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.util.MatchSummaryWriter;
import org.mrt3216.lib.util.SystemLoadMonitor;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.RobotController;
import org.wpilib.util.Alert;

/**
 * Shared robot start-up for MRT3216 robots: AdvantageKit logging, build metadata (robot and Lib),
 * the wrong-robot check, command logging, loop timing, the low-battery alert and the late-loop and stall alerts. A robot's
 * {@code Robot} extends this, passes a {@link RobotSetup}, and builds its container in
 * {@link #createBody()}, which runs after the logger has started.
 */
public abstract class MrtRobot extends LoggedRobot {
    /** Where the log goes on the robot (AdvantageKit's default), so the summary lands next to it. */
    private static final String SUMMARY_DIRECTORY = "/U/logs";

    private final RobotSetup setup;
    private final RobotBody body;
    private final LowBatteryMonitor lowBattery;
    private final SystemLoadMonitor systemLoad = new SystemLoadMonitor();
    private double disabledSinceSecs = Double.NaN;
    private final Alert lowBatteryAlert =
            new Alert(
                    "Robot/LowBattery",
                    "Battery voltage is very low: turn off the robot or replace the battery.",
                    Alert.Level.MEDIUM);
    private final SummaryInputs summaryInputs = new SummaryInputs();
    private final MatchSummary summary = MatchSummary.shared();
    private double lastLoopSecs = Double.NaN;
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
        boolean noStick = RobotBase.isReal() && !RobotStorageLog.stickMounted();

        // Dashboard values keep the names they had before 2027: /Tuning/... and the auto chooser at the
        // top level, not under /Tunables.
        Logger.setTunablePrefix("");
        // The Logs site and older AdvantageScope versions read .wpilog, not the compressed .wpilogxz.
        switch (setup.mode()) {
            case REAL -> {
                // Log to a USB stick if one is plugged in, and publish to NetworkTables
                Logger.addDataReceiver(new WPILOGWriter().withNoCompression());
                Logger.addDataReceiver(new NT4Publisher());
                // No stick yet: also log on the robot. A stick that mounts within 15 s has it all too.
                if (noStick) {
                    Logger.addDataReceiver(new RobotStorageLog(storageLogFolder()));
                }
            }
            case SIM -> Logger.addDataReceiver(new NT4Publisher());
            case REPLAY -> {
                // Run as fast as possible through a log picked in AdvantageScope
                setUseTiming(false);
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(
                        new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")).withNoCompression());
            }
        }

        Logger.start();

        LoggedTunableNumber.setTuningMode(setup.tuningMode());
        if (setup.mode() == RobotMode.REAL) {
            RobotIdentity.checkAndAlert(setup.robotName(), setup.expectedSerial(), serial);
        }
        logActiveCommands();
        if (setup.mode() == RobotMode.REAL) {
            MatchSummaryWriter toStick = MatchSummaryWriter.toDirectory(Path.of(SUMMARY_DIRECTORY));
            MatchSummaryWriter toStorage = MatchSummaryWriter.toDirectory(storageLogFolder());
            MatchSummaryWriter toBoth =
                    (fileName, json) -> {
                        toStick.write(fileName, json);
                        toStorage.write(fileName, json);
                    };
            summary.setOutput(noStick ? toBoth : toStick, "match.summary.json");
        }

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

    /** Where the log and the summary go when the robot starts without a stick (WPILib's choice too). */
    Path storageLogFolder() {
        return Path.of("/home/systemcore/logs");
    }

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
                    String name = command.name();
                    int count = commandCounts.getOrDefault(name, 0) + (active ? 1 : -1);
                    commandCounts.put(name, count);
                    Logger.recordOutput(
                            "CommandsUnique/" + name + "_" + Integer.toHexString(command.hashCode()),
                            active);
                    Logger.recordOutput("CommandsAll/" + name, count > 0);
                };
        Scheduler.getDefault()
                .addEventListener(
                        event -> {
                            switch (event) {
                                case SchedulerEvent.Scheduled e -> logCommand.accept(e.command(), true);
                                case SchedulerEvent.Completed e -> logCommand.accept(e.command(), false);
                                case SchedulerEvent.CompletedWithError e -> logCommand.accept(e.command(), false);
                                case SchedulerEvent.Canceled e -> logCommand.accept(e.command(), false);
                                // An interrupted command is also canceled; mounted and yielded are every loop.
                                case SchedulerEvent.Interrupted e -> {}
                                // A step could not start, so v3 cancels the whole routine and says nothing.
                                case SchedulerEvent.ForkFailure e ->
                                        DriverStationErrors.reportWarning(
                                                "Command \"" + e.command().name()
                                                        + "\" was cancelled: a step could not start. "
                                                        + e.failures(),
                                                false);
                                case SchedulerEvent.Mounted e -> {}
                                case SchedulerEvent.Yielded e -> {}
                            }
                        });
    }

    @Override
    public void robotPeriodic() {
        // Times each stage of the loop under LoggedTracer/ (the drive and vision record their own).
        LoggedTracer.reset();
        // Before any subsystem reports, so a new match's first sample is not cleared by the reset.
        readSummaryInputs();
        // Runs the scheduler: polls buttons, runs commands and calls every mechanism's periodic().
        Scheduler.getDefault().run();
        LoggedTracer.record("Commands");
        body.periodic();
        LoggedTracer.record("RobotContainer");
        // The logged timestamp, not the wall clock, so a replay sees the same loop times and hold
        // times.
        double nowSecs = logTimestampSecs(Logger.getTimestampNanos());
        updateLowBattery(nowSecs);
        updateSummary(nowSecs);
        systemLoad.update();
    }

    /**
     * Seconds from an AdvantageKit log timestamp. {@code Logger.getTimestamp()} is in nanoseconds
     * since AdvantageKit 27 (it was microseconds before).
     */
    static double logTimestampSecs(long timestampNanos) {
        return timestampNanos / 1e9;
    }

    /** Reads the robot-level values as logged inputs and starts a new match before anything reports. */
    private void readSummaryInputs() {
        summaryInputs.batteryVolts = RobotController.getBatteryVoltage();
        summaryInputs.brownedOut = RobotController.isBrownedOut();
        summaryInputs.fmsAttached = RobotState.isFMSAttached();
        summaryInputs.dsAttached = RobotState.isDSAttached();
        summaryInputs.eStopped = RobotState.isEStopped();
        summaryInputs.enabled = RobotState.isEnabled();
        summaryInputs.autonomous = RobotState.isAutonomous();
        summaryInputs.matchKey = matchKey();
        Logger.processInputs("Summary/Inputs", summaryInputs);
        // A new FMS match starts with clean counts; the same match (a DS reconnect, auto re-enabled)
        // keeps them. Outside FMS the counts run on, so practice at the pit keeps its totals.
        if (summaryInputs.fmsAttached) {
            summary.startMatch(summaryInputs.matchKey);
        }
    }

    /** Feeds the robot-level values to the match summary, after the subsystems have reported. */
    private void updateSummary(double nowSecs) {
        if (!Double.isNaN(lastLoopSecs)) {
            summary.recordLoopPeriod(nowSecs - lastLoopSecs);
        }
        lastLoopSecs = nowSecs;
        summary.recordBattery(summaryInputs.batteryVolts);
        summary.recordBrownedOut(summaryInputs.brownedOut);
        summary.recordAlert("Robot/LowBattery", lowBattery.isOn());
        summary.updateDriverStation(
                summaryInputs.fmsAttached,
                summaryInputs.dsAttached,
                summaryInputs.eStopped,
                summaryInputs.enabled,
                summaryInputs.autonomous);
        summary.periodic(nowSecs);
    }

    /** Identifies the FMS match: event, match type, number and replay number. */
    private static String matchKey() {
        String event = MatchState.getEventName();
        return (event.isEmpty() ? "match" : event)
                + "_"
                + MatchState.getMatchType().name()
                + MatchState.getMatchNumber()
                + "_"
                + MatchState.getReplayNumber();
    }

    record LowBatteryStep(boolean alertOn, double disabledSinceSecs) {}

    static LowBatteryStep updateLowBattery(
            LowBatteryMonitor monitor,
            SummaryInputs inputs,
            double disabledSinceSecs,
            double nowSecs) {
        // The alert is for a battery that sat disabled, not a sag under load: reset the start
        // timestamp while enabled (and on the first loop, so a non-zero log timestamp does not trip
        // immediately), then measure elapsed disabled time from the logged timestamp.
        double since =
                (inputs.enabled || Double.isNaN(disabledSinceSecs)) ? nowSecs : disabledSinceSecs;
        double secondsDisabled = Math.max(0.0, nowSecs - since);
        boolean alertOn = monitor.update(inputs.enabled, inputs.batteryVolts, secondsDisabled);
        return new LowBatteryStep(alertOn, since);
    }

    /** Whether the low-battery alert is on, for tests. */
    boolean lowBatteryAlertOn() {
        return lowBattery.isOn();
    }

    private void updateLowBattery(double nowSecs) {
        LowBatteryStep step =
                updateLowBattery(lowBattery, summaryInputs, disabledSinceSecs, nowSecs);
        disabledSinceSecs = step.disabledSinceSecs();
        Logger.recordOutput("Battery/Voltage", summaryInputs.batteryVolts);
        Logger.recordOutput("Battery/LowBatteryAlert", step.alertOn());
        lowBatteryAlert.set(step.alertOn());
    }

    @Override
    public void autonomousStart() {
        autonomousCommand = body.getAutonomousCommand();
        if (autonomousCommand != null) {
            Scheduler.getDefault().schedule(autonomousCommand);
        }
    }

    @Override
    public void teleopStart() {
        // Stop the auto when teleop starts.
        if (autonomousCommand != null) {
            Scheduler.getDefault().cancel(autonomousCommand);
        }
    }

    /** Utility mode (was Test mode before 2027). */
    @Override
    public void utilityStart() {
        Scheduler.getDefault().cancelAll();
    }

    @Override
    public void simulationStart() {
        // Start the simulator on Blue 1 so alliance-dependent code has an alliance.
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
    }
}
