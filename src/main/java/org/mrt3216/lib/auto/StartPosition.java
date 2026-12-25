// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import java.util.IdentityHashMap;
import java.util.Map;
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
import org.wpilib.command2.Commands;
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
 * <p>{@link #autosFromHere} gives autos that begin where the robot really stands. A robot that does not use it
 * has its autos put the pose at their start, wherever it stands.
 *
 * <p>Call {@link #periodic} every loop, from the robot's own {@code periodic()}. It reads only what is
 * logged, so a replay does the same. Logged and shown on the dashboard: {@code Dashboard/Start/Color}, {@code
 * Dashboard/Start/Message} and {@code Dashboard/Heading/Source}.
 */
public final class StartPosition {
    /** A picture may be this old: people walk through the view of the cameras. */
    static final double SEEN_SECS = 2.0;

    /** Longest an auto may take to get to its start: a meter and half a turn take less. */
    static final double TO_START_SECS = 3.0;

    /** Static because an alert name can be used once per program, and tests build several of these. */
    private static final Alert NOT_READY_ALERT = new Alert("Start/NotReady", "", Alert.Level.HIGH);

    /** What a guess is made from. */
    private record Basis(Alliance alliance, Optional<Pose2d> start) {}

    private final SwerveDrive drive;
    private final Vision vision;
    private final Supplier<Command> chosenAuto;
    private final Map<Command, Command> autosFromHere = new IdentityHashMap<>();
    /** Whether an auto of {@link #autosFromHere} ran and nobody has driven since: then nobody moved the robot. */
    private boolean autoRan = false;
    /** Whether the code started while the robot was enabled, and nobody has driven since. */
    private boolean restarted = false;
    private boolean sawDriverStation = false;
    /** Whether the autos begin where the robot stands. */
    private boolean beginsHere = false;
    /** The alliance when the auto that runs began. */
    private Optional<Alliance> beganFor = Optional.empty();
    /** Where the auto that runs starts, for our alliance. */
    private Pose2d autoStart = Pose2d.ZERO;
    /** Why the auto stands still, while it does. */
    private Optional<String> standsStill = Optional.empty();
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

    /**
     * Autos for {@code getAutonomousCommand()}: the chosen one, begun from where the robot really stands. It
     * drives straight to the start of its path and then follows it. If the robot is more than {@link
     * StartLight#MAX_FROM_START_METERS} from there, or the alliance is not known, it stands still. If the alliance
     * changes while it runs, it stops for good.
     *
     * <p>Only when nothing says where the robot is, it is taken to stand at the start of the auto: before the
     * first auto after a boot or teleop, without a heading from the cameras. After an auto that was cut off it
     * is known, because nobody has driven since. So the auto does not put the pose back to its start then. When
     * the code started while the robot was enabled, nobody just put it at its start: it stands still.
     *
     * <p>Other code must not schedule the chosen command itself any more. An auto without a starting pose
     * begins wherever the robot is, and sets the pose if it says so.
     *
     * @param toStart gains and limits for the way to the start
     * @return gives the same command each time for the same auto, and null or the chooser's "None" as they are.
     *     Call this once, at boot: the light then knows that the robot may stand turned
     */
    public Supplier<Command> autosFromHere(DriveToPose.Config toStart) {
        beginsHere = true;
        return () -> {
            Command auto = chosenAuto.get();
            return AutoSetup.isAuto(auto)
                    ? autosFromHere.computeIfAbsent(auto, a -> fromHere(a, toStart))
                    : auto;
        };
    }

    private Command fromHere(Command auto, DriveToPose.Config config) {
        boolean hasStart = AutoSetup.blueStart(auto).isPresent();
        Command run =
                hasStart
                        ? new DriveToPose(drive, () -> autoStart, config, true)
                                .withTimeout(TO_START_SECS)
                                .andThen(auto)
                        : auto;
        // Each stands still by its own command, as one can't be part of two.
        return Commands.either(
                        run.until(this::allianceChanged)
                                .andThen(Commands.run(drive::stop, drive).onlyIf(this::allianceChanged)),
                        Commands.run(drive::stop, drive),
                        () -> begin(auto))
                .finallyDo(
                        () -> {
                            AutoSetup.keepPose(false);
                            standsStill = Optional.empty();
                        })
                .withName(auto.getName());
    }

    /** Settles where the robot is. Returns whether the auto may run. */
    private boolean begin(Command auto) {
        noteRestart(); // an auto can begin before the first periodic()
        Optional<Alliance> alliance = MatchState.getAlliance();
        Optional<Pose2d> start = startOf(auto, alliance);
        beganFor = alliance;
        if (alliance.isEmpty()) {
            standsStill = Optional.of("NO ALLIANCE");
        } else if (start.isPresent()) {
            autoStart = start.get();
            if (!knowsWhereItIs(autoStart) && restarted) {
                standsStill = Optional.of(StartLight.NOT_KNOWN);
            } else if (!knowsWhereItIs(autoStart)) {
                boolean guessed = drive.headingSource() == HeadingSource.GUESS;
                drive.setPose(autoStart);
                if (guessed) {
                    drive.doubtHeading(); // it still is a guess: cameras that see tags later may correct it
                }
            } else if (StartLight.isTooFar(drive.getPose(), autoStart)) {
                standsStill = Optional.of(StartLight.tooFar(drive.getPose(), autoStart));
            }
            AutoSetup.keepPose(true);
        }
        autoRan |= standsStill.isEmpty();
        return standsStill.isEmpty();
    }

    /** Whether the alliance is no longer the one that the auto that runs began for. */
    private boolean allianceChanged() {
        if (!MatchState.getAlliance().equals(beganFor)) {
            standsStill = Optional.of("ALLIANCE CHANGED");
        }
        return standsStill.isPresent();
    }

    private void noteRestart() {
        if (!sawDriverStation && RobotState.isDSAttached()) {
            sawDriverStation = true;
            restarted = RobotState.isEnabled();
        }
    }

    /**
     * Whether the pose is where the robot stands, and not only where it once was. Cameras that see nothing now
     * may have seen it before it was carried here; then it is somewhere else than at the start.
     */
    private boolean knowsWhereItIs(Pose2d start) {
        return autoRan
                || (drive.headingSource().isSeen()
                        && (vision.recentPose(SEEN_SECS).isPresent()
                                || !StartLight.isTooFar(drive.getPose(), start)));
    }

    private static Optional<Pose2d> startOf(Command auto, Optional<Alliance> alliance) {
        return alliance.flatMap(
                ours ->
                        AutoSetup.blueStart(auto)
                                .map(blue -> AllianceFlipUtil.apply(blue, ours == Alliance.RED)));
    }

    /** Call every loop, after the commands ran. */
    public void periodic() {
        noteRestart();
        Command auto = chosenAuto.get();
        Optional<Alliance> alliance = MatchState.getAlliance();
        Optional<Pose2d> start = startOf(auto, alliance);
        if (RobotState.isEnabled() && !RobotState.isAutonomous()) {
            autoRan = false;
            restarted = false;
        }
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
        if (newMatch) {
            autoRan = false; // for the other alliance: someone has placed the robot since
        }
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
                                    autoRan
                                            ? Optional.of(drive.getPose())
                                            : vision.recentPose(SEEN_SECS),
                                    vision.camerasAgreeWithHeading(SEEN_SECS)
                                            || (autoRan && !vision.aViewDoubtsHeading(SEEN_SECS)),
                                    vision.camerasDisagree(),
                                    autoRan,
                                    restarted,
                                    beginsHere,
                                    vision.camerasContradictHeading() || isForAnother(alliance)));
            Logger.recordOutput("Dashboard/Start/Color", light.color());
            Logger.recordOutput("Dashboard/Start/Message", light.message());
        }
        boolean notReady =
                standsStill.isPresent()
                        || (RobotState.isDisabled()
                                && RobotState.isDSAttached()
                                && light.color() == StartLight.Color.RED);
        NOT_READY_ALERT.setText(
                standsStill
                        .map(why -> "Auto stands still: " + why)
                        .orElse("Auto is not ready: " + light.message()));
        Logger.recordOutput("Dashboard/Start/StandsStill", standsStill.orElse(""));
        NOT_READY_ALERT.set(notReady);
        MatchSummary.shared().recordAlert("Start/NotReady", notReady);
    }

    /** Whether the alert is on, for tests. */
    boolean alerts() {
        return NOT_READY_ALERT.get();
    }

    /** What the alert says, for tests. */
    String alertText() {
        return NOT_READY_ALERT.getText();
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
