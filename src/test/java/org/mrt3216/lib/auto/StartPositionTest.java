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
 * heading, and what it tells the drive team. Scripted wheels, gyro and cameras on a paused clock.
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
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                Timer.getTimestamp() - 0.001,
                                !oneTag,
                                new Transform3d(camera.getTranslation(), camera.getRotation()),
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

    /** An alliance that changes in the very next loop is not the one the guess was made for. */
    @Test
    void aGuessIsForTheAllianceItWasMadeFor() {
        cover();
        station(AllianceStationID.BLUE_1);
        loops(1);
        station(AllianceStationID.RED_1);
        teleop(true);
        loops(5);
        teleop(false);
        loops(5);
        assertAt(startOn(false), HeadingSource.GUESS, "CHECK HEADING");
    }

    /** The robot has moved since its start, so it stays where it was, whatever alliance comes back first. */
    @Test
    void aFieldLinkThatDropsInAMatchDoesNotMoveTheRobot() {
        for (HeadingSource source : HeadingSource.values()) {
            for (boolean red : new boolean[] {false, true}) {
                for (boolean dropsEnabled : new boolean[] {false, true}) {
                    boot(1);
                    truth = startOn(red);
                    cameras.get(0).covered = source != HeadingSource.CAMERAS;
                    station(stationOn(red));
                    field(true);
                    loops(100);
                    enable(true, true);
                    if (source == HeadingSource.AUTO) {
                        drive.setPoseForAuto(startOn(red));
                    } else if (source.isDrivers()) {
                        menu();
                    }
                    loops(2);
                    if (source == HeadingSource.DRIVER_CONFIRMED) {
                        drive.confirmHeading();
                    }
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
                        if (back != 1) {
                            assertEquals(StartLight.Color.RED, startPosition.light().color(), story);
                        }
                    }
                }
            }
        }
    }

    /** The cameras may not turn it back, also not after a restart in a match. */
    @Test
    void theButtonIsTheDriversDuringAutoToo() {
        for (boolean pressed : new boolean[] {true, false}) {
            boot(1, true);
            enable(true, true);
            cover();
            station(AllianceStationID.BLUE_1);
            truth = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(20.0));
            loops(5);
            if (pressed) {
                menu();
            } else {
                drive.setPoseForAuto(new Pose2d(2.0, 3.0, Rotation2d.ZERO));
            }
            cameras.get(0).covered = false;
            loops(100);
            assertEquals(pressed ? HeadingSource.DRIVER : HeadingSource.CAMERAS, drive.headingSource());
            assertEquals(pressed ? 0.0 : 20.0, drive.getRotation().getDegrees(), 0.2);
        }
    }

    /**
     * Seen at its start, then turned, turned back without the gyro noticing and carried away. The views from
     * there are first refused for the position, as they say another heading, and then turn the heading.
     */
    @Test
    void aPositionFromBeforeTheHeadingWasTurnedIsNotReady() {
        for (boolean enabled : new boolean[] {true, false}) {
            boot(1);
            cover();
            station(AllianceStationID.BLUE_1);
            loops(3);
            teleop(enabled);
            truth = BLUE_START;
            cameras.get(0).covered = false;
            loops(enabled ? 60 : 12);
            cover();
            gyro.rate = 1.0;
            for (int i = 0; i < 5; i++) {
                gyro.yawDeg += 9.0;
                loops(1);
            }
            gyro.rate = 0.0;
            loops(1);
            teleop(false);
            truth = new Pose2d(5.0, 3.0, BLUE_START.getRotation());
            cameras.get(0).covered = false;
            for (int i = 0; i < 150 && Math.abs(drive.getRotation().getDegrees() - 30.0) > 0.2; i++) {
                loops(1);
                assertFalse(startPosition.light().message().equals("READY"));
            }
            assertEquals(HeadingSource.CAMERAS, drive.headingSource());
            cover();
            for (int i = 0; i < 100; i++) {
                loops(1);
                assertEquals("NO TAG SEEN", startPosition.light().message());
            }
        }
    }

    /** The position stays fresh by a camera that sees one tag; what says that the heading is right does not. */
    @Test
    void twoSecondsAfterTheLastViewOfTwoTagsItIsNotReady() {
        for (int blind = 0; blind < 2; blind++) {
            boot(2);
            truth = new Pose2d(5.0, 3.0, Rotation2d.ZERO); // near enough for one tag
            chosen = new PathPlannerAuto(Commands.idle(), truth);
            station(AllianceStationID.BLUE_1);
            loops(150);
            cameras.get(blind).covered = true;
            cameras.get(1 - blind).oneTag = true;
            loops(98);
            assertEquals("READY", startPosition.light().message());
            loops(4);
            assertEquals("CHECKING HEADING", startPosition.light().message());
        }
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
                drive.setPoseForAuto(BLUE_START);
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

    /** Until the first enable the heading follows the nearest camera, but the light goes by the other one too. */
    @Test
    void everyCameraHasToSeeTheRobotAtItsStart() {
        for (int choice = 0; choice < 2 * 43; choice++) {
            int near = choice % 2;
            // The other camera sees the tags in every loop, or in every 2nd, 5th, 10th or 25th, from each loop on.
            int every = choice < 2 ? 1 : choice < 6 ? 2 : choice < 16 ? 5 : choice < 36 ? 10 : 25;
            boot(2);
            truth = BLUE_START;
            cameras.get(near).wrongDeg = 1.9;
            cameras.get(1 - near).wrongDeg = 5.5;
            station(AllianceStationID.BLUE_1);
            for (int i = 0; i < 100; i++) {
                cameras.get(1 - near).covered = (i + choice / 2) % every != 0;
                loops(1);
                assertFalse(startPosition.light().message().equals("READY"), choice + " in loop " + i);
            }
            cameras.get(1 - near).covered = false;
            loops(1);
            assertAt(new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(31.9)), HeadingSource.CAMERAS, "TURN TO START");
            cameras.get(1 - near).covered = true;
            loops(98);
            assertEquals("TURN TO START", startPosition.light().message());
            loops(4);
            assertEquals("READY", startPosition.light().message(), "that was two seconds ago");
        }
    }

    /** Each camera is near the other one, and one of them says that our heading is right: the other says it isn't. */
    @Test
    void aSecondCameraThatSaysOtherwiseIsNotReady() {
        for (int right = 0; right < 2; right++) {
            for (double sign : new double[] {1.0, -1.0}) {
                boot(2);
                truth = BLUE_START;
                station(AllianceStationID.BLUE_1);
                loops(150);
                teleop(true); // from now on the cameras may not turn it
                loops(5);
                teleop(false);
                cameras.get(right).wrongDeg = sign * 1.9;
                cameras.get(1 - right).wrongDeg = sign * 5.5;
                for (int i = 0; i < 150; i++) {
                    loops(1);
                    assertFalse(startPosition.light().message().equals("READY"), right + " in loop " + i);
                }
                assertEquals("CHECK HEADING", startPosition.light().message());
                cameras.get(1 - right).wrongDeg = sign * 3.9;
                loops(60);
                assertEquals("READY", startPosition.light().message(), "a second later");
                cameras.get(1 - right).wrongDeg = sign * 5.5; // a single view
                loops(1);
                cameras.get(1 - right).wrongDeg = sign * 3.9;
                loops(45);
                assertEquals("CHECK HEADING", startPosition.light().message());
                loops(10);
                assertEquals("READY", startPosition.light().message(), "one bad view does not end it for good");
            }
        }
    }

    /** The heading was turned, or the position seen, in the last enabled loop: the light needs both from after that. */
    @Test
    void whatWasSeenWhileEnabledDoesNotMakeItReady() {
        boot(1, true);
        truth = BLUE_START;
        station(AllianceStationID.BLUE_1);
        for (int i = 0; i < 100 && drive.headingSource() != HeadingSource.CAMERAS; i++) {
            loops(1);
        }
        assertAt(BLUE_START, HeadingSource.CAMERAS, "");
        for (int again = 0; again < 2; again++) {
            cover();
            teleop(false);
            loops(1);
            assertEquals("NO TAG SEEN", startPosition.light().message());
            cameras.get(0).covered = false;
            loops(1);
            assertEquals("CHECKING HEADING", startPosition.light().message());
            loops(60);
            assertEquals("READY", startPosition.light().message());
            teleop(true);
            loops(1);
            assertTrue(!vision.recentPoses(0.1).isEmpty(), "while enabled it is known");
        }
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
        /** The alliance it was set for. The field has no say in it, so that is not here. */
        Boolean setForRed = null;
        /** Where it was put by a guess or an auto; null once the cameras had a say. */
        Translation2d place = null;
        /** When the cameras last found the heading right, with no enable and no other heading since. */
        double checkedSecs = Double.NaN;
        /** Whether the robot really stands at the start of its auto on blue, and when that was last seen. */
        boolean away = false;
        double atStartSecs = Double.NaN;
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
                    red != null && !source.isSeen() && setForRed != null && !setForRed.equals(red);
            return !enabled && red != null && (contradicted || forOther);
        }

        private boolean isRight() {
            return Math.abs(Math.IEEEremainder(truthDeg - headingDeg, 360.0)) <= 2.0;
        }

        void set(HeadingSource by, double degrees) {
            source = by;
            headingDeg = degrees;
            setForRed = red != null && red;
            checkedSecs = Double.NaN;
            atStartSecs = Double.NaN;
        }

        void settle() {
            wasEnabled |= enabled;
            if (wasEnabled) {
                setForRed = setForRed == null ? red : setForRed;
            } else if (red != null && !source.isSeen()) {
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
            place = covered ? place : null;
            if (enabled) {
                checkedSecs = Double.NaN;
                atStartSecs = Double.NaN;
            } else if (!covered && !disagree && isRight()) {
                checkedSecs = Timer.getTimestamp();
            }
            if (!enabled && !covered) {
                atStartSecs = away ? Double.NaN : Timer.getTimestamp();
            }
        }
    }

    private void menu(Rule rule) {
        menu();
        rule.set(HeadingSource.DRIVER, rule.red != null && rule.red ? 180.0 : 0.0);
    }

    /** An auto sets the pose to its start. */
    private void enableOrNot(Rule rule, boolean auto) {
        rule.enabled = !rule.enabled;
        rule.auto = auto;
        enable(rule.enabled, auto);
        if (rule.enabled && auto) {
            Pose2d start = startOn(rule.red != null && rule.red);
            drive.setPoseForAuto(start);
            rule.set(HeadingSource.AUTO, start.getRotation().getDegrees());
            rule.place = start.getTranslation();
        }
    }

    private void assertFollows(Rule rule, String story) {
        assertEquals(rule.source, drive.headingSource(), story);
        String said = rule.enabled ? "" : startPosition.light().message();
        if (!said.startsWith("NOT AT THE")) { // which is said first
            assertEquals(rule.headingInDoubt(), said.equals("CHECK HEADING"), story);
        }
        if (said.equals("READY")) {
            assertTrue(Timer.getTimestamp() - rule.checkedSecs <= 2.01, story);
            assertTrue(Timer.getTimestamp() - rule.atStartSecs <= 2.01, story);
            double fromStart = rule.truthDeg - (rule.red ? 180.0 : 0.0) - rule.autoDeg;
            assertTrue(Math.abs(Math.IEEEremainder(fromStart, 360.0)) <= 8.0, story);
        }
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
        int ready = 0;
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
                        cover();
                        rule.covered = true;
                        loops(55); // until those pictures are too old to say anything
                    }
                }
                loops(2);
                rule.settle();
                assertFollows(rule, story);
                ready += !rule.enabled && startPosition.light().message().equals("READY") ? 1 : 0;
            }
        }
        assertTrue(ready > 1000, ready + " ready");
    }

    /** Many orders of everything that can happen after a start of the code, also after one in a match. */
    @Test
    void anyOrderOfEventsFollowsTheRule() {
        Random random = new Random(3216);
        Set<String> seen = new HashSet<>();
        int ready = 0;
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
            if (round % 4 == 1) { // ready from the start
                rule.red = false;
                station(stationOn(false));
                rule.covered = false;
                cameras.forEach(camera -> camera.covered = false);
                loops(75);
                rule.settle();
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
                        rule.away = !rule.away;
                        truth = new Pose2d(rule.away ? 5.0 : 2.0, 3.0, truth.getRotation());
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
                ready += !rule.enabled && startPosition.light().message().equals("READY") ? 1 : 0;
                seen.add(rule.source + (rule.enabled ? " enabled" : "") + (rule.wasEnabled ? " later" : ""));
            }
        }
        assertEquals(14, seen.size(), seen.toString());
        assertTrue(ready > 20, ready + " ready");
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
