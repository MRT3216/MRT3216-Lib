// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.FieldFrame;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.vision.HeadingSource;
import org.mrt3216.lib.vision.Vision;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.util.Alert;

/**
 * Before a match: assumes where the robot stands until something better is known, and tells the drive team
 * whether auto can start from there.
 *
 * <p>The assumption is the start of the chosen auto, or without one that the robot faces away from our
 * drivers. It is made again when another auto is chosen or the alliance changes. It never replaces a heading
 * from the cameras or the driver, and is not made again once the robot has been enabled.
 *
 * <p>A heading that anyone but the cameras set is meant for the alliance of that moment, so if that turns
 * out to be another one, it no longer counts. Once the robot has been enabled, a new guess replaces it only
 * before a match: disabled, on a field, and not enabled there yet. In a match the robot is somewhere else than
 * at its start, and a Driver Station that restarts can say another alliance until the field is back. The
 * heading then stays, and the light is red.
 *
 * <p>Call {@link #periodic} every loop, from the robot's own {@code periodic()}. It reads only what is
 * logged, so a replay does the same. Logged and shown on the dashboard: {@code Dashboard/Start/Color}, {@code
 * Dashboard/Start/Message} and {@code Dashboard/Heading/Source}.
 */
public final class StartPosition {
    /** A picture may be this old: people walk through the view of the cameras. */
    static final double SEEN_SECS = 2.0;

    /** Static because an alert name can be used once per program, and tests build several of these. */
    private static final Alert NOT_READY_ALERT = new Alert("Start/NotReady", "", Alert.Level.HIGH);

    /** What a guess is made from. */
    private record Basis(Alliance alliance, Optional<Pose2d> start) {}

    private final SwerveDrive drive;
    private final Vision vision;
    private final Supplier<Command> chosenAuto;
    private StartLight light = new StartLight(StartLight.Color.RED, "");
    private boolean wasEnabled = false;
    /** Whether the robot was enabled on the field that is connected now. */
    private boolean inMatch = false;
    private Optional<Basis> guessedFrom = Optional.empty();
    /** How often the heading had been set when last looked at, and for which alliance. */
    private int headingSetCount;
    private Optional<Alliance> setFor = Optional.empty();

    /**
     * @param drive the drive, with {@link Vision#correctHeadingWhileDisabled} called on the vision
     * @param vision the cameras
     * @param chosenAuto the chosen auto, as {@code chooser::get}; null for none
     */
    public StartPosition(SwerveDrive drive, Vision vision, Supplier<Command> chosenAuto) {
        this.drive = drive;
        this.vision = vision;
        this.chosenAuto = chosenAuto;
        headingSetCount = drive.headingSetCount();
    }

    /** Call every loop, after the commands ran. */
    public void periodic() {
        Command auto = chosenAuto.get();
        Optional<Alliance> alliance = MatchState.getAlliance();
        Optional<Pose2d> start =
                alliance.flatMap(
                        ours ->
                                AutoSetup.blueStart(auto)
                                        .map(blue -> AllianceFlipUtil.apply(blue, ours == Alliance.RED)));
        if (drive.headingSetCount() != headingSetCount) {
            headingSetCount = drive.headingSetCount();
            setFor = Optional.of(alliance.orElse(Alliance.BLUE)); // as AllianceFlipUtil takes a missing one
        }
        wasEnabled |= RobotState.isEnabled();
        inMatch = RobotState.isFMSAttached() && (inMatch || RobotState.isEnabled());
        if (inMatch && setFor.isEmpty()) {
            setFor = alliance; // the code restarted: what it booted with is no better for either
        }
        boolean newMatch = RobotState.isFMSAttached() && !inMatch && isForAnother(alliance);
        if (alliance.isPresent() && (!wasEnabled || newMatch)) {
            guess(new Basis(alliance.get(), start));
        }
        Logger.recordOutput("Dashboard/Heading/Source", drive.headingSource());
        if (RobotState.isDisabled()) {
            light =
                    StartLight.of(
                            new StartLight.Known(
                                    alliance,
                                    RobotState.isFMSAttached(),
                                    AutoSetup.isAuto(auto),
                                    start,
                                    drive.headingSource(),
                                    drive.getPose(),
                                    vision.recentPose(SEEN_SECS),
                                    vision.camerasAgreeWithHeading(SEEN_SECS),
                                    vision.camerasDisagree(),
                                    vision.camerasContradictHeading() || isForAnother(alliance)));
            Logger.recordOutput("Dashboard/Start/Color", light.color());
            Logger.recordOutput("Dashboard/Start/Message", light.message());
        }
        boolean notReady =
                RobotState.isDisabled()
                        && RobotState.isDSAttached()
                        && light.color() == StartLight.Color.RED;
        NOT_READY_ALERT.setText("Auto is not ready: " + light.message());
        NOT_READY_ALERT.set(notReady);
        MatchSummary.shared().recordAlert("Start/NotReady", notReady);
    }

    /** Whether the alert is on, for tests. */
    boolean alerts() {
        return NOT_READY_ALERT.get();
    }

    /** What the drive team was last told, for tests. */
    StartLight light() {
        return light;
    }

    /** Whether our heading was set for the other alliance. The cameras' own is the same for both. */
    private boolean isForAnother(Optional<Alliance> alliance) {
        return alliance.isPresent()
                && alliance.get() != setFor.orElse(Alliance.BLUE) // zero degrees is away from the blue drivers
                && !drive.headingSource().isSeen();
    }

    private void guess(Basis basis) {
        if (isForAnother(Optional.of(basis.alliance()))) {
            drive.doubtHeading();
            guessedFrom = Optional.empty();
        }
        if (guessedFrom.equals(Optional.of(basis))) {
            return;
        }
        Pose2d assumed =
                basis.start()
                        .orElseGet(
                                () ->
                                        new Pose2d(
                                                drive.getPose().getTranslation(),
                                                FieldFrame.CURRENT.awayFromDrivers(basis.alliance())));
        if (drive.guessPose(assumed)) {
            guessedFrom = Optional.of(basis);
            headingSetCount = drive.headingSetCount();
            setFor = Optional.of(basis.alliance());
        }
    }
}
