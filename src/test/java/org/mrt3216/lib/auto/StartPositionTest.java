// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.Set;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.HeadingSource;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionParams;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * A robot placed somewhere before a match, on the real drive and vision: what it takes for its position and
 * heading. Scripted wheels, gyro and cameras on a paused clock.
 */
class StartPositionTest {
    private static final double TICK = 0.02;
    private static final Pose2d BLUE_START = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(30.0));
    static final Field FIELD =
            new Field(
                    "Test", "2027", "Test", null, 16.0, 8.0, "FRC",
                    List.of(
                            new FieldTag(1, new Pose3d(8.0, 3.5, 0.5, Rotation3d.ZERO)),
                            new FieldTag(2, new Pose3d(8.0, 4.5, 0.5, Rotation3d.ZERO))));
    static final Transform3d ROBOT_TO_CAMERA =
            new Transform3d(new Translation3d(0.3, 0.1, 0.4), Rotation3d.ZERO);
    private static final boolean[] EITHER = {false, true};
    private static int cameraNames = 0;

    static final class StillModule implements ModuleIO {
        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.odometryTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryDrivePositionsRad = new double[] {0.0};
            inputs.odometryTurnPositions = new Rotation2d[] {Rotation2d.ZERO};
        }
    }

    /** The gyro starts at zero wherever the robot faces. */
    private final class Gyro implements GyroIO {
        double yawDeg = 0.0;
        double rate = 0.0;

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = true;
            inputs.yawVelocityValid = true;
            inputs.yawVelocityRadPerSec = rate;
            inputs.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
            inputs.odometryYawPositions = new Rotation2d[] {Rotation2d.fromDegrees(yawDeg)};
        }
    }

    /** Sees both tags from where the robot really is, unless it is covered. */
    static final class Camera implements VisionIO {
        final Supplier<Pose2d> truth;
        boolean covered = false;
        /** Whether it sees one tag only: that says where the robot is, but not which way it faces. */
        boolean oneTag = false;
        /** How far its mount is off. */
        double wrongDeg = 0.0;
        /** How far its tag map is turned, about the corner of the field. */
        double mapDeg = 0.0;
        double ageSecs = 0.001;

        Camera(Supplier<Pose2d> truth) {
            this.truth = truth;
        }

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            if (covered) {
                return;
            }
            Rotation2d facing = truth.get().getRotation().plus(Rotation2d.fromDegrees(wrongDeg));
            Pose3d camera =
                    new Pose3d(new Pose2d(truth.get().getTranslation(), facing)).transformBy(ROBOT_TO_CAMERA);
            Rotation3d turned = new Rotation3d(0.0, 0.0, Math.toRadians(mapDeg));
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                Timer.getTimestamp() - ageSecs,
                                !oneTag,
                                new Transform3d(
                                        camera.getTranslation().rotateBy(turned), camera.getRotation().rotateBy(turned)),
                                0.3)
                    };
            inputs.tags =
                    FIELD.getTags().stream()
                            .limit(oneTag ? 1 : 2)
                            .map(
                                    tag -> {
                                        var to = new Transform3d(camera, tag.getPose());
                                        return new TagObservation(0, tag.getID(), to, to, 0.1, true);
                                    })
                            .toArray(TagObservation[]::new);
        }
    }

    private final Gyro gyro = new Gyro();
    private final List<Camera> cameras = new ArrayList<>();
    private Pose2d truth = Pose2d.ZERO;
    private Command chosen;
    private SwerveDrive drive;
    private Vision vision;
    private StartPosition startPosition;

    /** Boots a robot with this many cameras. The Driver Station says nothing yet. */
    private void boot(int cameraCount) {
        boot(cameraCount, false);
    }

    /** At the blue start, seen by two cameras. */
    private void placeTwoCameras() {
        boot(2);
        truth = BLUE_START;
        onBlue();
    }

    /** The code restarts in a match, or not. */
    private void boot(int cameraCount, boolean inMatch) {
        boot(cameraCount, inMatch, inMatch);
    }

    private void boot(int cameraCount, boolean enabled, boolean onField) {
        assertTrue(HAL.initialize());
        shutDown();
        SimHooks.pauseTiming();
        SimHooks.stepTiming(3.0);
        AllianceFlipUtil.configure(16.0, 8.0, AllianceFlipUtil.Symmetry.ROTATIONAL);
        gyro.yawDeg = 0.0;
        gyro.rate = 0.0;
        cameras.clear();
        List<CameraConfig> configs = new ArrayList<>();
        for (int i = 0; i < cameraCount; i++) {
            cameras.add(new Camera(() -> truth));
            configs.add(new CameraConfig("start-" + cameraNames++, ROBOT_TO_CAMERA)); // names are alerts too
        }
        drive =
                new SwerveDrive(
                        config(), gyro, new StillModule(), new StillModule(), new StillModule(), new StillModule());
        vision =
                new Vision(
                        drive, FIELD, Set.of(), VisionParams.defaults(), configs, cameras.toArray(new VisionIO[0]));
        vision.correctHeadingWhileDisabled();
        if (enabled) {
            vision.correctHeadingAfterRestart();
            field(onField);
            enable(true, false);
        }
        chosen = new PathPlannerAuto(Commands.idle(), BLUE_START);
        startPosition = new StartPosition(drive, () -> chosen);
        station(AllianceStationID.UNKNOWN);
        loops(3);
    }

    @BeforeEach
    void start() {
        boot(1);
    }

    @AfterEach
    void shutDown() {
        if (drive != null) {
            CommandScheduler.getInstance().unregisterSubsystem(drive);
            CommandScheduler.getInstance().unregisterSubsystem(vision);
        }
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        SimHooks.resumeTiming();
    }

    private static void station(AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
    }

    private static void onBlue() {
        station(AllianceStationID.BLUE_1);
    }

    private static void field(boolean attached) {
        DriverStationSim.setFmsAttached(attached);
        DriverStationSim.notifyNewData();
    }

    private static void teleop(boolean enabled) {
        enable(enabled, false);
    }

    private static void enable(boolean enabled, boolean auto) {
        DriverStationSim.setRobotMode(auto ? RobotMode.AUTONOMOUS : RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(TICK);
            drive.periodic();
            vision.periodic();
            startPosition.periodic();
        }
    }

    /** The driver's button: facing away from the drivers. */
    private void menu() {
        drive.setPose(new Pose2d(drive.getPose().getTranslation(), AllianceFlipUtil.awayFromDrivers()));
    }

    private void cover() {
        cameras.forEach(camera -> camera.covered = true);
    }

    private static Pose2d startOn(boolean red) {
        return red ? new Pose2d(14.0, 5.0, Rotation2d.fromDegrees(-150.0)) : BLUE_START;
    }

    private static AllianceStationID stationOn(boolean red) {
        return red ? AllianceStationID.RED_1 : AllianceStationID.BLUE_1;
    }

    private void assertAt(Pose2d pose, HeadingSource source, String story) {
        assertEquals(source, drive.headingSource(), story);
        double headingDeg = pose.getRotation().minus(drive.getRotation()).getDegrees();
        assertEquals(0.0, headingDeg, 0.2, "heading, " + story);
        double meters = pose.getTranslation().getDistance(drive.getPose().getTranslation());
        assertEquals(0.0, meters, 0.1, "position, " + story);
    }

    @Test
    void placedAtAnyAngleTheCamerasFindIt() {
        for (boolean red : EITHER) {
            for (double degrees : new double[] {0.0, 3.0, 45.0, -90.0, 135.0, 179.9, 180.0}) {
                boot(1);
                Pose2d start = startOn(red);
                truth =
                        new Pose2d(
                                start.getTranslation().plus(new Translation2d(0.3, -0.4)),
                                start.getRotation().plus(Rotation2d.fromDegrees(degrees)));
                station(stationOn(red));
                loops(1);
                assertAt(start, HeadingSource.GUESS, "" + degrees);
                loops(150);
                assertAt(truth, HeadingSource.CAMERAS, "" + degrees);
            }
        }
    }

    /** Before a match, and after a restart in one. A good camera beside it is still believed. */
    @Test
    void aCameraWithTheWrongTagMapNeverTurnsTheHeading() {
        for (int choice = 0; choice < 8; choice++) {
            boolean inMatch = choice % 2 == 1;
            boolean good = choice / 2 % 2 == 1;
            int wrong = choice / 4;
            for (double degrees : new double[] {5.0, -5.0, 10.0, -10.0}) {
                boot(2, inMatch);
                truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(50.0));
                cameras.get(wrong).mapDeg = degrees;
                cameras.get(1 - wrong).covered = !good;
                onBlue();
                loops(1);
                double before = drive.getRotation().getDegrees();
                loops(100);
                String story = choice + ", map " + degrees;
                assertEquals(good ? HeadingSource.CAMERAS : HeadingSource.GUESS, drive.headingSource(), story);
                assertEquals(good ? 50.0 : before, drive.getRotation().getDegrees(), 0.2, story);
            }
        }
    }

    /** The other one saw no tags at first. Once both do, nobody knows which is right, and the assumption counts again. */
    @Test
    void aHeadingFromAKnockedCameraEndsWhenTheOtherOneSeesTags() {
        for (int choice = 0; choice < 16; choice++) {
            boolean fromKnocked = choice % 2 == 0;
            boolean enabled = choice / 2 % 2 == 1;
            boolean red = choice / 4 % 2 == 1;
            int knocked = choice / 8;
            boot(2);
            truth = new Pose2d(startOn(red).getTranslation(), startOn(red).getRotation().plus(Rotation2d.fromDegrees(3.0)));
            cameras.get(knocked).wrongDeg = 10.0;
            Camera late = cameras.get(fromKnocked ? 1 - knocked : knocked);
            late.covered = true;
            station(stationOn(red));
            loops(75);
            Pose2d first =
                    new Pose2d(
                            truth.getTranslation(),
                            truth.getRotation().plus(Rotation2d.fromDegrees(fromKnocked ? 10.0 : 0.0)));
            assertAt(first, HeadingSource.CAMERAS, "" + choice);
            teleop(enabled);
            loops(1);
            teleop(false);
            loops(1);
            late.covered = false;
            loops(1);
            late.covered = true;
            loops(20);
            assertAt(first, HeadingSource.CAMERAS, choice + ", one view is not enough");
            late.covered = false;
            loops(100);
            assertAt(enabled ? first : startOn(red), enabled ? HeadingSource.CAMERAS : HeadingSource.GUESS, "" + choice);
        }
    }

    /** Before the first enable the cameras follow it, whichever of them sees the tags. */
    @Test
    void turnedWithoutTheGyroNoticingItIsFoundAgain() {
        for (int seeing = 0; seeing < 3; seeing++) { // both cameras, or only one of them
            for (double degrees : new double[] {90.0, -90.0, 180.0, 12.0, -12.0}) {
                placeTwoCameras();
                loops(150);
                if (seeing > 0) {
                    cameras.get(seeing - 1).covered = true;
                }
                truth = new Pose2d(2.0, 3.0, BLUE_START.getRotation().plus(Rotation2d.fromDegrees(degrees)));
                loops(150);
                assertAt(truth, HeadingSource.CAMERAS, "" + degrees);
            }
        }
    }

    /** One that is knocked, with no other camera that sees two tags, is believed. A second one prevents it. */
    @Test
    void aKnockedCameraIsBelievedOnlyWhenItIsTheOnlyOne() {
        for (int knocked = 0; knocked < 2; knocked++) {
            for (boolean alone : EITHER) {
                placeTwoCameras();
                cameras.get(knocked).wrongDeg = 10.0;
                cameras.get(1 - knocked).covered = alone;
                loops(150);
                Pose2d seen = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(40.0));
                assertAt(alone ? seen : BLUE_START, alone ? HeadingSource.CAMERAS : HeadingSource.GUESS, "" + alone);
                enable(true, true);
                drive.setPose(BLUE_START);
                loops(5);
                assertAt(BLUE_START, HeadingSource.AUTO, "an auto that sets its start puts it right");
            }
        }
    }

    /** Also when it was set before this was built. */
    @Test
    void aHeadingFromBeforeIsForTheAllianceOfThatMoment() {
        for (boolean enabled : EITHER) {
            boot(1);
            cover();
            onBlue();
            loops(3);
            menu();
            startPosition = new StartPosition(drive, () -> chosen);
            loops(1);
            assertEquals(HeadingSource.DRIVER, drive.headingSource());
            teleop(enabled);
            loops(2);
            teleop(false);
            station(AllianceStationID.RED_1);
            loops(2);
            assertEquals(enabled ? HeadingSource.DRIVER : HeadingSource.GUESS, drive.headingSource());
            assertEquals(enabled ? 0.0 : -150.0, drive.getRotation().getDegrees(), 0.2);
        }
    }

    /** An alliance that changes in the very next loop is not the one the guess was made for. */
    @Test
    void aGuessIsForTheAllianceItWasMadeFor() {
        cover();
        onBlue();
        loops(1);
        station(AllianceStationID.RED_1);
        teleop(true);
        loops(5);
        teleop(false);
        loops(5);
        assertAt(startOn(false), HeadingSource.GUESS, "still as on blue");
    }

    /** The robot has moved since its start, so it stays where it was, whatever alliance comes back first. */
    @Test
    void aFieldLinkThatDropsInAMatchDoesNotMoveTheRobot() {
        for (HeadingSource source : HeadingSource.values()) {
            for (boolean red : EITHER) {
                for (boolean dropsEnabled : EITHER) {
                    boot(1);
                    truth = startOn(red);
                    cameras.get(0).covered = source != HeadingSource.CAMERAS;
                    station(stationOn(red));
                    field(true);
                    loops(100);
                    enable(true, source != HeadingSource.DRIVER);
                    if (source == HeadingSource.AUTO) {
                        drive.setPose(startOn(red));
                    } else if (source == HeadingSource.DRIVER) {
                        menu();
                    }
                    loops(2);
                    cover();
                    Pose2d before = drive.getPose();
                    String story = source + (red ? " red" : " blue") + (dropsEnabled ? " enabled" : " disabled");
                    enable(dropsEnabled, true);
                    field(false);
                    loops(5);
                    teleop(false);
                    station(AllianceStationID.UNKNOWN);
                    loops(5);
                    for (int back = 0; back < 3; back++) {
                        station(stationOn(red == (back == 1))); // the wrong one first, and once more
                        field(back > 0);
                        loops(5);
                        assertEquals(source, drive.headingSource(), story);
                        assertEquals(before, drive.getPose(), story);
                    }
                }
            }
        }
    }

    /** The cameras may not turn it back, also not after a restart in a match. In auto it counts as the auto's. */
    @Test
    void theButtonIsTheDriversExceptInAuto() {
        for (boolean auto : EITHER) {
            boot(1, true);
            enable(true, auto);
            cover();
            onBlue();
            truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(20.0));
            loops(5);
            menu();
            assertEquals(auto ? HeadingSource.AUTO : HeadingSource.DRIVER, drive.headingSource());
            cameras.get(0).covered = false;
            loops(100);
            assertEquals(auto ? HeadingSource.CAMERAS : HeadingSource.DRIVER, drive.headingSource());
            assertEquals(auto ? 20.0 : 0.0, drive.getRotation().getDegrees(), 0.2);
        }
    }

    /** What the robot should take for its heading, once each event had time to show. */
    private static final class Rule {
        double truthDeg = 0.0;
        double headingDeg = 0.0;
        HeadingSource source = HeadingSource.GUESS;
        Boolean red = null;
        /** The heading at the start of the chosen auto on blue, NaN without one, and what was guessed from. */
        double autoDeg = BLUE_START.getRotation().getDegrees();

        String guessedFrom = "";
        /** The alliance it was set for. The field has no say in it, so that is not here. */
        Boolean setForRed = null;
        /** Where it was put by a guess or an auto; null once the cameras had a say. */
        Translation2d place = null;
        /** Restarted in a match less than half a minute ago, with no heading from the driver or cameras since. */
        boolean restarted = false;
        boolean enabled = false;
        boolean auto = false;
        boolean wasEnabled = false;
        boolean covered = false;
        boolean disagree = false;

        private boolean isRight() {
            return Math.abs(Math.IEEEremainder(truthDeg - headingDeg, 360.0)) <= 2.0;
        }

        void set(HeadingSource by, double degrees) {
            source = by;
            headingDeg = degrees;
            setForRed = red != null && red;
        }

        void settle() {
            wasEnabled |= enabled;
            guessedFrom = source == HeadingSource.CAMERAS ? "" : guessedFrom;
            if (!wasEnabled && !covered && disagree && source == HeadingSource.CAMERAS) {
                source = HeadingSource.GUESS;
            }
            if (!wasEnabled && red != null && source != HeadingSource.CAMERAS) {
                boolean other = setForRed != null && !setForRed.equals(red);
                String basis = red + " " + autoDeg;
                if (other || (source == HeadingSource.GUESS && !guessedFrom.equals(basis))) {
                    guessedFrom = basis;
                    set(HeadingSource.GUESS, (Double.isNaN(autoDeg) ? 0.0 : autoDeg) + (red ? 180.0 : 0.0));
                    place = Double.isNaN(autoDeg) ? place : startOn(red).getTranslation();
                }
            }
            if (enabled && restarted && !covered && !disagree) {
                headingDeg = truthDeg;
                source = HeadingSource.CAMERAS;
            } else if (!enabled && !covered && !disagree) {
                boolean follows = source == HeadingSource.GUESS || (source != HeadingSource.DRIVER && !wasEnabled);
                if (follows) {
                    headingDeg = isRight() ? headingDeg : truthDeg;
                    source = HeadingSource.CAMERAS;
                } else if (isRight()) {
                    restarted = false; // nothing to make up for
                }
            }
            restarted &= source == HeadingSource.GUESS || source == HeadingSource.AUTO;
            place = covered ? place : null;
        }
    }

    private void menu(Rule rule) {
        menu();
        rule.set(rule.enabled && rule.auto ? HeadingSource.AUTO : HeadingSource.DRIVER, rule.red != null && rule.red ? 180.0 : 0.0);
    }

    /** An auto sets the pose to its start. */
    private void enableOrNot(Rule rule, boolean auto) {
        rule.enabled = !rule.enabled;
        rule.auto = auto;
        enable(rule.enabled, auto);
        if (rule.enabled && auto) {
            Pose2d start = startOn(rule.red != null && rule.red);
            drive.setPose(start);
            rule.set(HeadingSource.AUTO, start.getRotation().getDegrees());
            rule.place = start.getTranslation();
        }
    }

    private void assertFollows(Rule rule, String story) {
        assertEquals(rule.source, drive.headingSource(), story);
        double off = Math.IEEEremainder(rule.headingDeg - drive.getRotation().getDegrees(), 360.0);
        assertEquals(0.0, off, 0.5, story);
        if (rule.place != null) {
            assertEquals(0.0, rule.place.getDistance(drive.getPose().getTranslation()), 0.01, story);
        }
    }

    /**
     * Every order of four events, none twice in a row, after each start of the code (disabled, enabled in a
     * match, enabled in practice) with each alliance or none: teleop, auto, either alliance, the field, the
     * button, and a look at the tags.
     */
    @Test
    void everyOrderOfEventsFollowsTheRule() {
        int fromCameras = 0;
        for (int order = 0; order < 9 * 7 * 7 * 7 * 7; order++) {
            String events = String.format("%4s", Integer.toString(order / 9, 7)).replace(' ', '0');
            if (events.matches(".*(.)\\1.*")) {
                continue;
            }
            truth = startOn(true);
            int boot = order % 3;
            boot(1, boot > 0, boot == 1);
            cover();
            Rule rule = new Rule();
            rule.place = drive.getPose().getTranslation();
            rule.truthDeg = truth.getRotation().getDegrees();
            rule.covered = true;
            rule.enabled = boot > 0;
            boolean onField = boot == 1;
            rule.restarted = boot == 1;
            rule.settle();
            int first = order / 3 % 3;
            String all = first == 0 ? events : first + 1 + events;
            for (int i = 0; i < all.length(); i++) {
                String story = "boot " + boot + ", " + all.substring(0, i + 1);
                switch (all.charAt(i)) {
                    case '0', '1' -> enableOrNot(rule, all.charAt(i) == '1');
                    case '2', '3' -> {
                        rule.red = all.charAt(i) == '2';
                        station(stationOn(rule.red));
                    }
                    case '4' -> {
                        onField = !onField;
                        field(onField);
                    }
                    case '5' -> menu(rule);
                    default -> {
                        cameras.get(0).covered = false;
                        rule.covered = false;
                        loops(60); // turned, and seen again
                        rule.settle();
                        assertFollows(rule, story + ", seen");
                        cover();
                        rule.covered = true;
                        loops(55); // until those pictures are too old to say anything
                    }
                }
                loops(2);
                rule.settle();
                assertFollows(rule, story);
                fromCameras += rule.source == HeadingSource.CAMERAS ? 1 : 0;
            }
        }
        assertTrue(fromCameras > 1000, fromCameras + " from the cameras");
    }

    /** Many orders of everything that can happen after a start of the code, also after one in a match. */
    @Test
    void anyOrderOfEventsFollowsTheRule() {
        Random random = new Random(3216);
        Set<String> seen = new HashSet<>();
        int fromCameras = 0;
        for (int round = 0; round < 400; round++) {
            boolean inMatch = round % 3 == 2;
            boolean onField = inMatch;
            truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(round % 2 == 0 ? 30.0 : 0.0));
            boot(2, inMatch);
            cover();
            Rule rule = new Rule();
            rule.place = drive.getPose().getTranslation();
            rule.truthDeg = truth.getRotation().getDegrees();
            rule.covered = true;
            rule.restarted = inMatch;
            rule.enabled = inMatch;
            rule.settle();
            if (round % 4 == 0) { // at its start
                rule.red = false;
                station(stationOn(false));
                rule.covered = false;
                cameras.forEach(camera -> camera.covered = false);
                loops(75);
                rule.settle();
                assertFollows(rule, "round " + round);
                fromCameras += rule.source == HeadingSource.CAMERAS ? 1 : 0;
            }
            StringBuilder story = new StringBuilder("round " + round);
            for (int event = 0; event < 9; event++) {
                int kind = random.nextInt(15);
                double angle = 10.0 * random.nextInt(36) + 5.0;
                story.append(", ").append(kind).append(' ').append(angle);
                switch (kind) {
                    case 0, 1 -> {
                        rule.red = random.nextInt(4) == 0 ? null : random.nextBoolean();
                        station(rule.red == null ? AllianceStationID.UNKNOWN : stationOn(rule.red));
                    }
                    case 2, 3 -> {
                        rule.covered = !rule.covered;
                        cameras.get(0).covered = rule.covered;
                        cameras.get(1).covered = rule.covered;
                    }
                    case 4 -> {
                        rule.disagree = !rule.disagree;
                        cameras.get(1).wrongDeg = rule.disagree ? 15.0 : 0.0;
                    }
                    case 5 -> {
                        menu(rule);
                    }
                    case 6, 7 -> {
                        boolean noticed = kind == 6;
                        truth = new Pose2d(truth.getTranslation(), truth.getRotation().plus(Rotation2d.fromDegrees(angle)));
                        rule.truthDeg += angle;
                        if (noticed) {
                            gyro.yawDeg += angle;
                            gyro.rate = 1.0;
                            rule.headingDeg += angle;
                            loops(1);
                            gyro.rate = 0.0;
                        }
                    }
                    case 8 -> {
                        boolean none = random.nextInt(3) == 0;
                        double startDeg = random.nextBoolean() ? rule.truthDeg : angle;
                        rule.autoDeg = none ? Double.NaN : startDeg;
                        chosen =
                                none
                                        ? null
                                        : new PathPlannerAuto(
                                                Commands.idle(),
                                                new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(startDeg)));
                    }
                    case 9 -> {
                        onField = !onField;
                        field(onField);
                    }
                    case 10 -> {
                        if (inMatch && random.nextInt(3) == 0) {
                            SimHooks.stepTiming(30.0);
                            rule.restarted = false;
                        }
                    }
                    case 14 -> { // carried, which nothing on the robot notices
                        truth = new Pose2d(random.nextBoolean() ? 5.0 : 2.0, 3.0, truth.getRotation());
                    }
                    default -> {
                        if (event > 2 || inMatch) {
                            enableOrNot(rule, kind == 11);
                        }
                    }
                }
                loops(85);
                rule.settle();
                assertFollows(rule, story.toString());
                fromCameras += rule.source == HeadingSource.CAMERAS ? 1 : 0;
                seen.add(rule.source + (rule.enabled ? " enabled" : "") + (rule.wasEnabled ? " later" : ""));
            }
        }
        assertEquals(11, seen.size(), seen.toString());
        assertTrue(fromCameras > 20, fromCameras + " from the cameras");
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SlipCurrent = 60.0;
        return m;
    }

    static SwerveConfig config() {
        return new SwerveConfig(
                null, 0, null,
                module(0.3, 0.3), module(0.3, -0.3), module(-0.3, 0.3), module(-0.3, -0.3),
                4.5, 50.0, true, 50.0, 5.0, 1.2,
                DCMotor.getKrakenX60(1), new PIDConstants(5.0), new PIDConstants(5.0));
    }
}
