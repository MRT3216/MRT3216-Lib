// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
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
 * heading, and what it tells the drive team. Scripted wheels, gyro and cameras on a paused clock.
 */
class StartPositionTest {
    private static final double TICK = 0.02;
    private static final Pose2d BLUE_START = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(30.0));
    private static final Rotation2d AWAY_ON_BLUE = Rotation2d.ZERO;
    private static final Rotation2d AWAY_ON_RED = Rotation2d.PI;
    static final Field FIELD =
            new Field(
                    "Test", "2027", "Test", null, 16.0, 8.0, "FRC",
                    List.of(
                            new FieldTag(1, new Pose3d(8.0, 3.5, 0.5, Rotation3d.ZERO)),
                            new FieldTag(2, new Pose3d(8.0, 4.5, 0.5, Rotation3d.ZERO))));
    private static final Transform3d ROBOT_TO_CAMERA =
            new Transform3d(new Translation3d(0.3, 0.1, 0.4), Rotation3d.ZERO);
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
    private final class Camera implements VisionIO {
        boolean covered = false;
        /** How far its mount is off. */
        double wrongDeg = 0.0;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = true;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            if (covered) {
                return;
            }
            Pose2d seen =
                    new Pose2d(
                            truth.getTranslation(),
                            truth.getRotation().plus(Rotation2d.fromDegrees(wrongDeg)));
            Pose3d camera = new Pose3d(seen).transformBy(ROBOT_TO_CAMERA);
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                Timer.getTimestamp() - 0.001,
                                true,
                                new Transform3d(camera.getTranslation(), camera.getRotation()),
                                0.3)
                    };
            inputs.tags =
                    FIELD.getTags().stream()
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
            cameras.add(new Camera());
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
        startPosition = new StartPosition(drive, vision, () -> chosen);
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

    /** What the light says of a robot near the start of its auto, by how far it is really turned. */
    private String nearStart() {
        boolean red = MatchState.getAlliance().equals(Optional.of(Alliance.RED));
        double turned = truth.getRotation().minus(startOn(red).getRotation()).getDegrees();
        return Math.abs(turned) < 5.0 ? "READY" : "TURN TO START";
    }

    private void assertAt(Pose2d pose, HeadingSource source, String message) {
        assertEquals(source, drive.headingSource(), message);
        double headingDeg = pose.getRotation().minus(drive.getRotation()).getDegrees();
        assertEquals(0.0, headingDeg, 0.2, "heading, " + message);
        double meters = pose.getTranslation().getDistance(drive.getPose().getTranslation());
        assertEquals(0.0, meters, 0.1, "position, " + message);
        assertEquals(message, startPosition.light().message());
    }

    @Test
    void placedAtAnyAngleTheCamerasFindIt() {
        for (boolean red : new boolean[] {false, true}) {
            for (double degrees : new double[] {0.0, 3.0, 45.0, -90.0, 135.0, 179.9, 180.0}) {
                boot(1);
                Pose2d start = startOn(red);
                truth =
                        new Pose2d(
                                start.getTranslation().plus(new Translation2d(0.3, -0.4)),
                                start.getRotation().plus(Rotation2d.fromDegrees(degrees)));
                station(stationOn(red));
                loops(1);
                assertAt(start, HeadingSource.GUESS, "NO TAG SEEN");
                loops(150);
                assertAt(truth, HeadingSource.CAMERAS, nearStart());
                assertEquals(
                        Math.abs(degrees) < 5.0 ? StartLight.Color.GREEN : StartLight.Color.RED,
                        startPosition.light().color());
            }
        }
    }

    @Test
    void withoutTagsItIsTakenToStandAtTheStartOfItsAuto() {
        cover();
        for (boolean red : new boolean[] {false, true, false}) { // the alliance changes
            station(stationOn(red));
            loops(60);
            assertAt(startOn(red), HeadingSource.GUESS, "NO TAG SEEN");
            assertEquals(StartLight.Color.YELLOW, startPosition.light().color());
        }
        chosen = new PathPlannerAuto(Commands.idle(), new Pose2d(3.0, 6.0, Rotation2d.fromDegrees(-90.0)));
        loops(2);
        assertAt(new Pose2d(3.0, 6.0, Rotation2d.fromDegrees(-90.0)), HeadingSource.GUESS, "NO TAG SEEN");
    }

    @Test
    void withoutAnAutoItIsTakenToFaceAwayFromTheDrivers() {
        cover();
        chosen = null;
        for (boolean red : new boolean[] {false, true}) {
            station(stationOn(red));
            loops(5);
            Rotation2d away = red ? AWAY_ON_RED : AWAY_ON_BLUE;
            assertAt(new Pose2d(Translation2d.ZERO, away), HeadingSource.GUESS, "NO AUTO CHOSEN");
        }
        teleop(true);
        loops(5);
        assertEquals(180.0, Math.abs(drive.getRotation().getDegrees()), 1e-6, "in teleop too");
    }

    @Test
    void theAllianceIsNeededForAGuessButNotForTheCameras() {
        cover();
        loops(50);
        assertAt(Pose2d.ZERO, HeadingSource.GUESS, "NO ALLIANCE");
        boot(1);
        truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(100.0));
        loops(300);
        assertAt(truth, HeadingSource.CAMERAS, "NO ALLIANCE");
        assertEquals(StartLight.Color.RED, startPosition.light().color());
        station(AllianceStationID.BLUE_1);
        loops(1);
        assertAt(truth, HeadingSource.CAMERAS, nearStart()); // no guess in its place
    }

    @Test
    void theDriversButtonStaysWhateverTheCamerasSee() {
        truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(50.0));
        station(AllianceStationID.BLUE_1);
        loops(5);
        menu();
        loops(150);
        assertEquals(HeadingSource.DRIVER, drive.headingSource());
        assertEquals(0.0, drive.getRotation().getDegrees(), 1e-6);
        assertEquals(new StartLight(StartLight.Color.RED, "CHECK HEADING"), startPosition.light());
        assertTrue(startPosition.alerts());
        chosen = new PathPlannerAuto(Commands.idle(), new Pose2d(3.0, 3.0, Rotation2d.fromDegrees(-90.0)));
        loops(5);
        assertEquals(0.0, drive.getRotation().getDegrees(), 1e-6, "no guess in its place");
    }

    @Test
    void aButtonPressThatIsRightIsConfirmed() {
        truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(1.0));
        station(AllianceStationID.BLUE_1);
        loops(5);
        menu();
        loops(150);
        assertEquals(HeadingSource.DRIVER_CONFIRMED, drive.headingSource());
        assertEquals(0.0, drive.getRotation().getDegrees(), 1e-6, "it stays as it was");
        assertEquals(nearStart(), startPosition.light().message());
        for (double wrong : new double[] {10.0, -90.0}) { // the camera is knocked afterwards
            cameras.get(0).wrongDeg = wrong;
            loops(150);
            assertEquals(HeadingSource.DRIVER_CONFIRMED, drive.headingSource());
            assertEquals(0.0, drive.getRotation().getDegrees(), 1e-6, "still the driver's");
            assertEquals(new StartLight(StartLight.Color.RED, "CHECK HEADING"), startPosition.light());
        }
        cameras.get(0).wrongDeg = 0.0;
        loops(150);
        assertEquals(nearStart(), startPosition.light().message());
    }

    /** From the first picture that shows it, not only once the cameras are sure of the new heading. */
    @Test
    void turnedWithoutTheGyroNoticingItIsNotReadyForAMoment() {
        for (int seeing = 0; seeing < 3; seeing++) { // both cameras, or only one of them
            for (double degrees : new double[] {90.0, -90.0, 180.0, 12.0, -12.0}) {
                boot(2);
                truth = BLUE_START;
                station(AllianceStationID.BLUE_1);
                loops(150);
                assertEquals("READY", startPosition.light().message());
                if (seeing > 0) {
                    cameras.get(seeing - 1).covered = true;
                }
                truth = new Pose2d(2.0, 3.0, BLUE_START.getRotation().plus(Rotation2d.fromDegrees(degrees)));
                for (int i = 0; i < 150; i++) {
                    loops(1);
                    String message = startPosition.light().message();
                    assertFalse(message.equals("READY"), degrees + " in loop " + i);
                    if (i < 20 && Math.abs(degrees) > 15.0) { // less, and the picture still counts
                        assertEquals(StartLight.Color.YELLOW, startPosition.light().color(), message);
                    }
                }
                assertEquals("TURN TO START", startPosition.light().message());
                truth = BLUE_START;
                loops(150);
                assertEquals("READY", startPosition.light().message());
            }
        }
    }

    /** Each picture alone is near enough to our heading, but together they are too far apart to say so. */
    @Test
    void unsteadyPicturesAreNoCheck() {
        truth = BLUE_START;
        station(AllianceStationID.BLUE_1);
        loops(150);
        for (int i = 0; i < 150; i++) {
            cameras.get(0).wrongDeg = i % 2 == 0 ? 3.0 : -3.0;
            loops(1);
        }
        assertEquals("CHECKING HEADING", startPosition.light().message());
    }

    /** One picture that is wrong, and then the tags are covered: nobody knows whether it was turned. */
    @Test
    void aSinglePictureThatSaysOtherwiseEndsReady() {
        truth = BLUE_START;
        station(AllianceStationID.BLUE_1);
        loops(150);
        cameras.get(0).wrongDeg = 30.0;
        loops(1);
        cover();
        loops(20);
        assertEquals("CHECKING HEADING", startPosition.light().message());
        cameras.get(0).covered = false;
        cameras.get(0).wrongDeg = 0.0;
        loops(150);
        assertEquals("READY", startPosition.light().message());
    }

    /** The button takes a missing alliance for blue. */
    @Test
    void aButtonPressForAnotherAllianceNoLongerCounts() {
        cover();
        menu();
        loops(5);
        assertEquals(HeadingSource.DRIVER, drive.headingSource());
        station(AllianceStationID.RED_1);
        loops(5);
        assertAt(startOn(true), HeadingSource.GUESS, "NO TAG SEEN");
        station(AllianceStationID.UNKNOWN);
        menu();
        loops(5);
        station(AllianceStationID.RED_1);
        loops(5);
        assertAt(startOn(true), HeadingSource.GUESS, "NO TAG SEEN"); // the same guess once more
        menu();
        loops(5);
        assertEquals(HeadingSource.DRIVER, drive.headingSource());
        assertEquals(180.0, Math.abs(drive.getRotation().getDegrees()), 1e-6);
        station(AllianceStationID.RED_2);
        loops(5);
        assertEquals(HeadingSource.DRIVER, drive.headingSource(), "the same alliance");
        station(AllianceStationID.BLUE_1);
        loops(5);
        assertAt(startOn(false), HeadingSource.GUESS, "NO TAG SEEN");
        boot(1);
        cover();
        menu();
        loops(5);
        station(AllianceStationID.BLUE_1);
        loops(5);
        assertEquals(HeadingSource.DRIVER, drive.headingSource(), "blue is what it was pressed for");
    }

    /**
     * Enabled in the pit on blue, then on the field as red without a restart of the code. What was set for
     * blue is half a turn off then, whoever set it.
     */
    @Test
    void onAFieldAHeadingForAnotherAllianceNoLongerCountsOnceEnabled() {
        for (HeadingSource pit : new HeadingSource[] {HeadingSource.GUESS, HeadingSource.DRIVER, HeadingSource.AUTO}) {
            boot(1);
            cover();
            station(AllianceStationID.BLUE_1);
            loops(5);
            enable(true, pit == HeadingSource.AUTO);
            loops(5);
            if (pit == HeadingSource.AUTO) {
                drive.setPose(BLUE_START);
            }
            loops(5);
            teleop(false);
            loops(5);
            if (pit == HeadingSource.DRIVER) {
                menu();
            }
            loops(5);
            double before = drive.getRotation().getDegrees();
            assertEquals(pit, drive.headingSource());
            assertEquals("NO TAG SEEN", startPosition.light().message());

            station(AllianceStationID.RED_1);
            loops(5);
            assertEquals(pit, drive.headingSource(), "a Driver Station without its field may be wrong");
            assertEquals(before, drive.getRotation().getDegrees(), 1e-6);
            assertEquals(new StartLight(StartLight.Color.RED, "CHECK HEADING"), startPosition.light());
            assertTrue(startPosition.alerts());
            station(AllianceStationID.BLUE_1);
            field(true);
            loops(5);
            assertEquals(pit, drive.headingSource(), "back in the match, nothing is lost");
            assertEquals(before, drive.getRotation().getDegrees(), 1e-6);
            assertEquals("NO TAG SEEN", startPosition.light().message());

            teleop(true);
            station(AllianceStationID.RED_1);
            loops(5);
            assertEquals(before, drive.getRotation().getDegrees(), 1e-6, "never while enabled");
            teleop(false);
            loops(5);
            assertAt(startOn(true), HeadingSource.GUESS, "NO TAG SEEN");
            truth = new Pose2d(14.0, 5.0, Rotation2d.fromDegrees(-100.0));
            cameras.get(0).covered = false;
            loops(150);
            assertAt(truth, HeadingSource.CAMERAS, nearStart());
            station(AllianceStationID.BLUE_1);
            loops(5);
            assertAt(truth, HeadingSource.CAMERAS, "NOT AT THE BLUE END"); // the same for both
        }
    }

    /** Enabled when the code started, but in practice: on a field later, that is a new match. */
    @Test
    void afterARestartInPracticeTheFieldStillPlacesIt() {
        boot(1, true, false);
        cover();
        station(AllianceStationID.RED_1);
        loops(5);
        teleop(false);
        loops(5);
        assertEquals("CHECK HEADING", startPosition.light().message(), "zero is away from blue");
        field(true);
        loops(5);
        assertAt(startOn(true), HeadingSource.GUESS, "NO TAG SEEN");
    }

    /** The code restarted in a match, and nothing set the heading: the next disable does not move the robot. */
    @Test
    void afterARestartInAMatchNothingIsAssumedOnEitherAlliance() {
        for (boolean red : new boolean[] {false, true}) {
            boot(1, true);
            cover();
            station(stationOn(red));
            loops(5);
            teleop(false);
            loops(50);
            assertAt(Pose2d.ZERO, HeadingSource.GUESS, "NO TAG SEEN"); // where the code booted
        }
    }

    /** An alliance that changes in the very next loop is not the one the guess was made for. */
    @Test
    void aGuessIsForTheAllianceItWasMadeFor() {
        cover();
        field(true);
        station(AllianceStationID.BLUE_1);
        loops(1);
        station(AllianceStationID.RED_1);
        teleop(true);
        loops(5);
        teleop(false);
        loops(5);
        assertAt(startOn(true), HeadingSource.GUESS, "NO TAG SEEN");
    }

    @Test
    void pressedForTheOtherAllianceWithoutAFieldTheButtonHelps() {
        cover();
        station(AllianceStationID.BLUE_1);
        teleop(true);
        loops(5);
        teleop(false);
        station(AllianceStationID.RED_1);
        loops(5);
        assertEquals("CHECK HEADING", startPosition.light().message());
        menu();
        loops(5);
        assertEquals("NO TAG SEEN", startPosition.light().message());
        assertEquals(180.0, Math.abs(drive.getRotation().getDegrees()), 1e-6);
    }

    /** The last picture is up to two seconds old, but the gyro has followed the turn. */
    @Test
    void turnedWithTheCamerasCoveredItIsNotReady() {
        for (double degrees : new double[] {90.0, -90.0, 6.0, 4.0}) {
            boot(1);
            truth = BLUE_START;
            station(AllianceStationID.BLUE_1);
            loops(150);
            assertEquals("READY", startPosition.light().message());
            cover();
            loops(5);
            for (int i = 0; i < 10; i++) {
                gyro.yawDeg += degrees / 10.0;
                gyro.rate = Math.toRadians(degrees * 5.0);
                loops(1);
            }
            gyro.rate = 0.0;
            boolean red = Math.abs(degrees) > 5.0;
            loops(1);
            assertEquals(red ? "TURN TO START" : "READY", startPosition.light().message(), degrees + " at once");
            loops(150);
            String later = red ? "TURN TO START" : "NO TAG SEEN";
            assertEquals(later, startPosition.light().message(), degrees + " later");
        }
    }

    @Test
    void camerasThatDisagreeDoNothing() {
        for (int wrong = 0; wrong < 2; wrong++) {
            boot(2);
            cameras.get(wrong).wrongDeg = 20.0;
            truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90.0));
            station(AllianceStationID.BLUE_1);
            loops(150);
            assertEquals(HeadingSource.GUESS, drive.headingSource());
            assertEquals(30.0, drive.getRotation().getDegrees(), 1e-6);
            assertEquals("CAMERAS DISAGREE", startPosition.light().message());
            cameras.get(wrong).covered = true;
            loops(150);
            assertAt(truth, HeadingSource.CAMERAS, nearStart());
        }
    }

    /** With the gyro, or without it noticing, as when it restarts meanwhile. */
    @Test
    void turnedByHandItIsFoundAgain() {
        for (boolean noticed : new boolean[] {true, false}) {
            boot(1);
            truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90.0));
            station(AllianceStationID.BLUE_1);
            loops(150);
            assertAt(truth, HeadingSource.CAMERAS, nearStart());
            for (int i = 0; i < 70; i++) {
                truth = new Pose2d(2.0, 3.0, truth.getRotation().plus(Rotation2d.fromDegrees(1.0)));
                gyro.yawDeg += noticed ? 1.0 : 0.0;
                gyro.rate = noticed ? Math.toRadians(50.0) : 0.0;
                loops(1);
            }
            gyro.rate = 0.0;
            loops(150);
            assertAt(truth, HeadingSource.CAMERAS, nearStart());
        }
    }

    @Test
    void onceEnabledNothingIsAssumedOrTurned() {
        truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90.0));
        cover();
        station(AllianceStationID.BLUE_1);
        loops(5);
        teleop(true);
        cameras.get(0).covered = false;
        loops(150);
        assertEquals(30.0, drive.getRotation().getDegrees(), 1e-6, "enabled");
        cover();
        teleop(false);
        chosen = null;
        station(AllianceStationID.RED_1);
        loops(60);
        assertEquals(30.0, drive.getRotation().getDegrees(), 1e-6, "no new guess after it was enabled");
        cameras.get(0).covered = false;
        loops(150);
        assertEquals(90.0, drive.getRotation().getDegrees(), 0.2, "but the cameras still count");
    }

    /** A camera that was knocked in auto agrees with itself, but the gyro has kept the right heading. */
    @Test
    void aCameraKnockedInAutoDoesNotTurnTheRobotBeforeTeleop() {
        for (boolean confirmed : new boolean[] {true, false}) {
            boot(1);
            truth = BLUE_START;
            cameras.get(0).covered = !confirmed;
            station(AllianceStationID.BLUE_1);
            loops(150);
            DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            if (!confirmed) {
                drive.setPose(BLUE_START); // as an auto does
            }
            loops(20);
            HeadingSource before = confirmed ? HeadingSource.CAMERAS : HeadingSource.AUTO;
            assertEquals(before, drive.headingSource());
            cameras.get(0).covered = false;
            cameras.get(0).wrongDeg = 10.0;
            teleop(false);
            loops(150);
            assertEquals(30.0, drive.getRotation().getDegrees(), 0.2, "the gyro's heading stays");
            assertEquals(before, drive.headingSource());
            assertEquals(new StartLight(StartLight.Color.RED, "CHECK HEADING"), startPosition.light());
        }
    }

    /** The robot code restarts between auto and teleop: a guess is no heading worth keeping. */
    @Test
    void afterARestartBetweenAutoAndTeleopTheCamerasFindTheHeading() {
        truth = new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(100.0));
        station(AllianceStationID.BLUE_1);
        teleop(false);
        loops(150);
        assertEquals(100.0, drive.getRotation().getDegrees(), 0.2);
        assertEquals(HeadingSource.CAMERAS, drive.headingSource());
    }

    @Test
    void tooFarFromTheStartOrAtTheOtherEndIsRed() {
        station(AllianceStationID.BLUE_1);
        truth = new Pose2d(2.0, 4.5, Rotation2d.fromDegrees(10.0));
        loops(200);
        assertAt(truth, HeadingSource.CAMERAS, "1.5 M FROM START");
        assertEquals(StartLight.Color.RED, startPosition.light().color());
        station(AllianceStationID.RED_1);
        loops(1);
        assertAt(truth, HeadingSource.CAMERAS, "NOT AT THE RED END");
        assertEquals(StartLight.Color.RED, startPosition.light().color());
    }

    @Test
    void aTurnUsesUpWhatWasSeen() {
        truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(100.0));
        station(AllianceStationID.BLUE_1);
        for (int i = 0; i < 200 && drive.headingSource() != HeadingSource.CAMERAS; i++) {
            loops(1);
        }
        assertTrue(vision.camerasAgreeWithHeading(0.0), "they have just measured it");
        cover();
        loops(60);
        assertEquals(100.0, drive.getRotation().getDegrees(), 0.2);
    }

    @Test
    void whatWasSeenBeforeAButtonPressDoesNotConfirmIt() {
        truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(31.0));
        station(AllianceStationID.BLUE_1);
        loops(100);
        assertEquals(HeadingSource.CAMERAS, drive.headingSource());
        menu();
        cover();
        loops(60);
        assertEquals(HeadingSource.DRIVER, drive.headingSource());
    }

    @Test
    void twoSecondsAfterTheLastPictureItIsNotReady() {
        truth = BLUE_START;
        station(AllianceStationID.BLUE_1);
        loops(100);
        cover();
        loops(98);
        assertAt(BLUE_START, HeadingSource.CAMERAS, nearStart());
        loops(4);
        assertAt(BLUE_START, HeadingSource.CAMERAS, "NO TAG SEEN");
    }

    @Test
    void withoutADriverStationNothingIsAnAlert() {
        station(AllianceStationID.UNKNOWN);
        loops(2);
        assertTrue(startPosition.alerts());
        DriverStationSim.setDsAttached(false);
        DriverStationBackend.refreshData();
        loops(2);
        assertEquals("NO ALLIANCE", startPosition.light().message());
        assertFalse(startPosition.alerts());
    }

    @Test
    void whatHasToBeFixedIsAnAlertToo() {
        chosen = null;
        station(AllianceStationID.BLUE_1);
        loops(2);
        assertFalse(startPosition.alerts(), "without the field, no auto can be on purpose");
        DriverStationSim.setFmsAttached(true);
        DriverStationSim.notifyNewData();
        loops(2);
        assertEquals("NO AUTO CHOSEN", startPosition.light().message());
        assertTrue(startPosition.alerts());
        chosen = new PathPlannerAuto(Commands.idle(), BLUE_START);
        loops(2);
        assertFalse(startPosition.alerts());
        chosen = null;
        loops(2);
        teleop(true);
        loops(2);
        assertFalse(startPosition.alerts(), "enabled");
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
        /** Zero degrees is away from the blue drivers. */
        boolean setForRed = false;
        boolean everSet = false;
        boolean field = false;
        /** Restarted in a match less than half a minute ago, with no heading from the driver or cameras since. */
        boolean restarted = false;
        boolean enabled = false;
        boolean auto = false;
        boolean wasEnabled = false;
        boolean covered = false;
        boolean disagree = false;

        /** Set for the other alliance, or the cameras say another one and may not change it. */
        boolean headingInDoubt() {
            boolean contradicted = !covered && !disagree && !isRight();
            boolean forOther =
                    red != null && !source.isSeen() && setForRed != red;
            return !enabled && red != null && (contradicted || forOther);
        }

        private boolean isRight() {
            return Math.abs(Math.IEEEremainder(truthDeg - headingDeg, 360.0)) <= 2.0;
        }

        void settle() {
            wasEnabled |= enabled;
            if (!everSet && enabled && field && red != null) {
                setForRed = red;
                everSet = true;
            }
            if (red != null && !enabled && !source.isSeen()) {
                boolean other = setForRed != red;
                String basis = red + " " + autoDeg;
                boolean anew = source == HeadingSource.GUESS && !guessedFrom.equals(basis);
                if (wasEnabled ? other && field : other || anew) {
                    source = HeadingSource.GUESS;
                    guessedFrom = basis;
                    everSet = true;
                    setForRed = red;
                    headingDeg = (Double.isNaN(autoDeg) ? 0.0 : autoDeg) + (red ? 180.0 : 0.0);
                }
            }
            if (enabled && restarted && !covered && !disagree) {
                headingDeg = truthDeg;
                source = HeadingSource.CAMERAS;
            } else if (!enabled && !covered && !disagree) {
                boolean right = isRight();
                if (!right && (source == HeadingSource.GUESS || (source == HeadingSource.CAMERAS && !wasEnabled))) {
                    headingDeg = truthDeg;
                    right = true;
                }
                boolean drivers = source == HeadingSource.DRIVER || source == HeadingSource.DRIVER_CONFIRMED;
                HeadingSource confirmed = drivers ? HeadingSource.DRIVER_CONFIRMED : HeadingSource.CAMERAS;
                source = right ? confirmed : source;
            }
            restarted &= source == HeadingSource.GUESS || source == HeadingSource.AUTO;
        }
    }

    /** Many orders of everything that can happen after a start of the code, also after one in a match. */
    @Test
    void anyOrderOfEventsFollowsTheRule() {
        Random random = new Random(3216);
        Set<String> seen = new HashSet<>();
        for (int round = 0; round < 300; round++) {
            boolean inMatch = round % 3 == 2;
            truth = new Pose2d(3.0, 4.0, Rotation2d.ZERO);
            boot(2, inMatch);
            Rule rule = new Rule();
            cover();
            rule.covered = true;
            rule.restarted = inMatch;
            rule.field = inMatch;
            rule.enabled = inMatch;
            rule.settle();
            StringBuilder story = new StringBuilder("round " + round);
            for (int event = 0; event < 9; event++) {
                int kind = random.nextInt(14);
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
                        menu();
                        rule.source = rule.enabled && rule.auto ? HeadingSource.AUTO : HeadingSource.DRIVER;
                        rule.setForRed = rule.red != null && rule.red;
                        rule.everSet = true;
                        rule.headingDeg = rule.setForRed ? 180.0 : 0.0;
                    }
                    case 6, 7 -> {
                        boolean noticed = kind == 6;
                        truth = new Pose2d(3.0, 4.0, truth.getRotation().plus(Rotation2d.fromDegrees(angle)));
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
                        rule.autoDeg = none ? Double.NaN : angle;
                        chosen =
                                none
                                        ? null
                                        : new PathPlannerAuto(
                                                Commands.idle(),
                                                new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(angle)));
                    }
                    case 9 -> {
                        rule.field = !rule.field;
                        field(rule.field);
                    }
                    case 10 -> {
                        if (inMatch && random.nextInt(3) == 0) {
                            SimHooks.stepTiming(30.0);
                            rule.restarted = false;
                        }
                    }
                    default -> {
                        if (event > 2 || inMatch) {
                            rule.enabled = !rule.enabled;
                            rule.auto = kind == 11;
                            enable(rule.enabled, rule.auto);
                            if (rule.enabled && rule.auto) {
                                rule.setForRed = rule.red != null && rule.red;
                                drive.setPose(startOn(rule.setForRed)); // as an auto does
                                rule.source = HeadingSource.AUTO;
                                rule.everSet = true;
                                rule.headingDeg = startOn(rule.setForRed).getRotation().getDegrees();
                            }
                        }
                    }
                }
                loops(75);
                rule.settle();
                assertEquals(rule.source, drive.headingSource(), story.toString());
                String said = rule.enabled ? "" : startPosition.light().message();
                if (!said.startsWith("NOT AT THE")) { // which is said first
                    assertEquals(rule.headingInDoubt(), said.equals("CHECK HEADING"), story.toString());
                }
                if (said.equals("READY")) {
                    double fromStart = rule.truthDeg - (rule.red ? 180.0 : 0.0) - rule.autoDeg;
                    assertTrue(Math.abs(Math.IEEEremainder(fromStart, 360.0)) <= 8.0, story.toString());
                }
                double off = Math.IEEEremainder(rule.headingDeg - drive.getRotation().getDegrees(), 360.0);
                assertEquals(0.0, off, 0.5, story.toString());
                seen.add(rule.source + (rule.enabled ? " enabled" : "") + (rule.wasEnabled ? " later" : ""));
            }
        }
        assertEquals(14, seen.size(), seen.toString());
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
