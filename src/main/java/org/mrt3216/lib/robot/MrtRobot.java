// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit templates, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.robot;

import java.nio.file.Path;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;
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
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.RobotController;
import org.wpilib.util.Alert;

/**
 * Shared robot start-up for MRT3216 robots: AdvantageKit logging, build metadata (robot and Lib),
 * the wrong-robot check, command logging, loop timing, the low-battery alert and the system-load alerts. A robot's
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
    /** What the robot wants to run in this auto, also while auto stands still. */
    private Command chosenAuto;
    /** Auto was just enabled, and its command is still to be started. */
    private boolean autoWanted = false;
    /** Whether the auto's command got to its start. */
    private boolean autoInitialized = false;
    private final AutoGuard autoGuard = new AutoGuard();
    /** Every auto needs this, except the one that runs. */
    private final Subsystem autoSlot = new Subsystem() {};
    /**
     * Holds {@link #autoSlot} from the start of auto until teleop, so that the scheduler refuses an auto that
     * anything else asks for; {@link RobotBody#getAutonomousCommand()} says when it can't. It runs after the auto
     * in each loop, so also in the loop in which that ends.
     */
    private final Command autoBlocker =
            Commands.run(this::refuseEndedAuto, autoSlot)
                    .withInterruptBehavior(Command.InterruptionBehavior.CANCEL_INCOMING)
                    .ignoringDisable(true)
                    .withName("AutoBlocker");
    /** Whether only this class may start the auto: from the start of auto until teleop. */
    private boolean autoGuarded = false;
    /** Why auto stands still, until teleop; empty when it does not. */
    private Optional<String> autoHeld = Optional.empty();
    private final Alert autoHeldAlert = new Alert("Robot/AutoHeld", "", Alert.Level.HIGH);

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
        if (setup.mode() == RobotMode.REAL) {
            summary.setOutput(MatchSummaryWriter.toDirectory(Path.of(SUMMARY_DIRECTORY)), "match.summary.json");
        }

        CommandScheduler.getInstance()
                .onCommandInitialize(command -> autoInitialized |= command == chosenAuto);
        CommandScheduler.getInstance().onCommandFinish(this::noteAutoEnded);
        CommandScheduler.getInstance().onCommandInterrupt(this::noteAutoEnded);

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
        // Before any subsystem reports, so a new match's first sample is not cleared by the reset.
        readSummaryInputs();
        // Before the scheduler, so that an auto never runs a step for the wrong alliance.
        runAuto();
        // Runs the scheduler: polls buttons, runs commands and calls every subsystem's periodic().
        CommandScheduler.getInstance().run();
        LoggedTracer.record("Commands");
        body.periodic();
        LoggedTracer.record("RobotContainer");
        // The logged timestamp, not the wall clock, so a replay sees the same loop times and hold
        // times.
        double nowSecs = logTimestampSecs(Logger.getTimestamp());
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
        summaryInputs.matchNumberKnown = MatchState.getMatchNumber() > 0;
        summaryInputs.alliance = MatchState.getAlliance().map(Alliance::name).orElse("");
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
    public void autonomousInit() {
        // Started in robotPeriodic(), later in this same loop, where the inputs to decide from are logged.
        autoWanted = true;
    }

    /** Starts an auto that may run, stops one that must not go on, and says why it stands still. */
    private void runAuto() {
        AutoGuard.Loop loop =
                new AutoGuard.Loop(
                        logTimestampSecs(Logger.getTimestamp()),
                        summaryInputs.enabled && summaryInputs.autonomous,
                        summaryInputs.fmsAttached,
                        summaryInputs.matchNumberKnown ? summaryInputs.matchKey : "",
                        summaryInputs.alliance.isEmpty()
                                ? Optional.empty()
                                : Optional.of(Alliance.valueOf(summaryInputs.alliance)));
        if (!loop.autoEnabled()) {
            // Also one that may run while disabled: the alliance can change then, and nobody expects it.
            cancelAuto();
        }
        if (autoWanted) {
            autoWanted = false;
            chosenAuto = body.getAutonomousCommand();
            if (chosenAuto != null) {
                // Something else may have started it, and perhaps for the other alliance.
                chosenAuto.cancel();
            }
            autoGuarded = true;
            autoHeld = startAuto(loop);
        }
        boolean running = autonomousCommand != null;
        Optional<String> stop = autoGuard.check(loop, running);
        if (stop.isPresent()) {
            cancelAuto();
            autoHeld = stop;
        }
        if (autoGuarded) {
            if (autonomousCommand == null && chosenAuto != null && chosenAuto.isScheduled()) {
                // The scheduler could not refuse it. It may have taken the slot along when it ended.
                chosenAuto.cancel();
                autoBlocker.cancel();
            }
            refuseEndedAuto();
            CommandScheduler.getInstance().schedule(autoBlocker);
        }
        if (!summaryInputs.enabled
                && (autoHeld.isEmpty() || autoHeld.get().equals(AutoGuard.NO_ALLIANCE))) {
            // Said ahead, while there is time to fix it, and no longer once it is fixed.
            boolean missing = summaryInputs.dsAttached && loop.alliance().isEmpty();
            autoHeld = missing ? Optional.of(AutoGuard.NO_ALLIANCE) : Optional.empty();
        }
        String text = autoHeld.orElse("");
        Logger.recordOutput("Robot/AutoHeld", text);
        autoHeldAlert.setText(text);
        autoHeldAlert.set(!text.isEmpty());
        summary.recordAlert("Robot/AutoHeld", !text.isEmpty());
    }

    private void noteAutoEnded(Command command) {
        if (command == autonomousCommand) {
            autonomousCommand = null;
        }
    }

    private void refuseEndedAuto() {
        if (autonomousCommand == null && chosenAuto != null) {
            setRefused(chosenAuto, true);
        }
    }

    private void setRefused(Command auto, boolean refused) {
        try {
            // Not addRequirements(): a decorated command does not pass that on to the one it wraps, and
            // answers with the requirements of that one.
            if (refused) {
                auto.getRequirements().add(autoSlot);
            } else {
                auto.getRequirements().remove(autoSlot);
            }
        } catch (UnsupportedOperationException e) {
            // A fixed set, so a known limit: the scheduler can't refuse such an auto. runAuto() still cancels it.
        }
    }

    /** @return why no auto started, or empty if one did or the robot has none */
    private Optional<String> startAuto(AutoGuard.Loop loop) {
        Optional<String> held = autoGuard.enabled(loop, body.repeatsAutoInMatch());
        if (held.isPresent()) {
            return held;
        }
        autonomousCommand = chosenAuto;
        if (autonomousCommand == null) {
            return Optional.empty();
        }
        autoInitialized = false;
        setRefused(chosenAuto, false);
        autoBlocker.cancel(); // and scheduled again after the auto
        CommandScheduler.getInstance().schedule(chosenAuto);
        // One that ended itself at once did run. The scheduler refuses one without a word.
        if (!autoInitialized && !chosenAuto.isScheduled()) {
            autonomousCommand = null;
            return Optional.of(AutoGuard.REFUSED);
        }
        autoGuard.started(loop);
        return Optional.empty();
    }

    /** What the alert about a held auto says, or empty, for tests. */
    String autoHeldText() {
        return autoHeldAlert.get() ? autoHeldAlert.getText() : "";
    }

    private void cancelAuto() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    private void allowAuto() {
        refuseEndedAuto(); // once the next auto starts, for which the robot may choose another one
        autoGuarded = false;
        autoBlocker.cancel();
    }

    @Override
    public void teleopInit() {
        // Stop the auto when teleop starts.
        cancelAuto();
        allowAuto();
        autoGuard.teleopStarted();
        autoHeld = Optional.empty();
    }

    /** Utility mode (was Test mode before 2027). */
    @Override
    public void utilityInit() {
        CommandScheduler.getInstance().cancelAll();
        allowAuto();
        autoHeld = Optional.empty();
    }

    @Override
    public void simulationInit() {
        // Start the simulator on Blue 1 so alliance-dependent code has an alliance.
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
    }
}
