// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import java.util.Optional;
import java.util.function.Supplier;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.FieldFrame;
import org.mrt3216.lib.vision.HeadingSource;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;

/**
 * Before a match: assumes where the robot stands until something better is known.
 *
 * <p>The assumption is the start of the chosen auto, or without one that the robot faces away from our
 * drivers. It is made again when another auto is chosen or the alliance changes. It never replaces a heading
 * from the cameras or the driver, and is not made again once the robot has been enabled: in a match the robot
 * is somewhere else than at its start, and a Driver Station that restarts can say another alliance until the
 * field is back.
 *
 * <p>A heading that anyone but the cameras set is meant for the alliance of that moment, so if that turns
 * out to be another one before the first enable, it no longer counts and a new guess replaces it. The same
 * goes for one from the cameras when they turn out to disagree.
 *
 * <p>Call {@link #periodic} every loop, from the robot's own {@code periodic()}. It reads only what is
 * logged, so a replay does the same. The drive logs {@code Drive/HeadingSource}.
 */
public final class StartPosition {
    /** What a guess is made from. */
    private record Basis(Alliance alliance, Optional<Pose2d> start) {}

    private final SwerveDrive drive;
    private final Supplier<Command> chosenAuto;
    private boolean wasEnabled = false;
    private Optional<Basis> guessedFrom = Optional.empty();
    /** How often the heading had been set when last looked at, and for which alliance. */
    private int headingSetCount;
    private Optional<Alliance> setFor = Optional.empty();

    /**
     * @param drive the drive
     * @param chosenAuto the chosen auto, as {@code chooser::get}, which gives null for none
     */
    public StartPosition(SwerveDrive drive, Supplier<Command> chosenAuto) {
        this.drive = drive;
        this.chosenAuto = chosenAuto;
        // One that is more than a guess was set for the alliance of the first loop: counted as set then.
        headingSetCount = drive.headingSource() == HeadingSource.GUESS ? drive.headingSetCount() : -1;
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
        if (!wasEnabled && alliance.isPresent()) {
            guess(new Basis(alliance.get(), start));
        }
    }

    /** Whether our heading was set for the other alliance. Not asked of the cameras' own, which is the same for both. */
    private boolean isForAnother(Optional<Alliance> alliance) {
        return alliance.isPresent()
                && setFor.isPresent()
                && alliance.get() != setFor.get();
    }

    private void guess(Basis basis) {
        if (drive.headingSource() == HeadingSource.CAMERAS) {
            guessedFrom = Optional.empty(); // guessed again if the cameras turn out to disagree
            return;
        }
        if (isForAnother(Optional.of(basis.alliance()))) {
            // On purpose, also for the driver's: a heading set for blue is half a turn off for red.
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
