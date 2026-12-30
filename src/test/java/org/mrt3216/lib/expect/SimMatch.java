// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.expect;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import java.util.List;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.auto.AutoSetup;
import org.mrt3216.lib.drive.DriveCommands;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.ModuleIOSim;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.robot.BuildInfo;
import org.mrt3216.lib.robot.MrtRobot;
import org.mrt3216.lib.robot.RobotBody;
import org.mrt3216.lib.robot.RobotMode;
import org.mrt3216.lib.robot.RobotSetup;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.TagMap;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionParams;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.NiDsXboxController;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * One match on a simulated robot: a real {@link MrtRobot} with the lib's drive, path following,
 * joystick drive and vision, on a hand-stepped clock. The motors are {@link ModuleIOSim}; the gyro
 * turns with where the robot really is; the camera sees two tags from there.
 *
 * <p>One per JVM.
 */
final class SimMatch extends MrtRobot {
    static final double DT = 0.02;

    /** The auto, for blue: PathPlanner flips it for red. */
    static final Pose2d AUTO_START = new Pose2d(2.0, 2.0, Rotation2d.ZERO);

    static final Pose2d AUTO_END = new Pose2d(5.0, 2.0, Rotation2d.ZERO);

    // Built in createBody, which runs inside the constructor: fields with no initializer only.
    private static Parts parts;

    /** What the robot is made of, and what a test can break. */
    static final class Parts {
        SwerveDrive drive;
        final SimGyro gyro = new SimGyro();
        final BreakableModule frontLeft = new BreakableModule(module(0.3, 0.3));
        final SimCamera camera = new SimCamera();
        Command auto;
        boolean withAuto;
    }

    final Parts robot;
    private final LogCapture log;

    private SimMatch(LogCapture log) {
        super(
                new RobotSetup(
                        "Bench",
                        RobotMode.SIM,
                        false,
                        "",
                        new BuildInfo("project", "built", "sha", "committed", "branch", 0),
                        10.0,
                        3.0,
                        1.0));
        this.log = log;
        this.robot = parts;
    }

    /**
     * The robot code starts, on a disabled robot that stands at {@code placed}.
     *
     * @param withAuto whether an auto is chosen
     * @param placed where the robot really is
     */
    static SimMatch start(AllianceStationID station, boolean withAuto, Pose2d placed) {
        SimMatch match = boot(station, withAuto);
        match.place(placed);
        return match;
    }

    /** The robot code starts while the field has the robot enabled in teleop. */
    static SimMatch restartInTeleop(AllianceStationID station, Pose2d placed) {
        assertTrue(HAL.initialize()); // before the field can say anything
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        return start(station, false, placed);
    }

    private static SimMatch boot(AllianceStationID station, boolean withAuto) {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        RoboRioSim.setVInVoltage(12.5);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setFmsAttached(true);
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.setJoystickAxesMaximumIndex(0, 6);
        DriverStationSim.notifyNewData();
        LogCapture log = new LogCapture();
        Logger.addDataReceiver(log);
        parts = new Parts();
        parts.withAuto = withAuto;
        return new SimMatch(log);
    }

    @Override
    protected RobotBody createBody() {
        SwerveConfig config = config();
        Parts p = parts;
        p.drive =
                new SwerveDrive(
                        config,
                        p.gyro,
                        p.frontLeft,
                        sim(config.frontRight()),
                        sim(config.backLeft()),
                        sim(config.backRight()));
        p.gyro.drive = p.drive;
        p.camera.drive = p.drive;

        // The field's size is the same for the lib and for PathPlanner.
        AllianceFlipUtil.configure(16.541, 8.069, AllianceFlipUtil.Symmetry.ROTATIONAL);
        AutoSetup.configurePathPlanner(p.drive, 2.5);
        PathPlannerPath path =
                new PathPlannerPath(
                        PathPlannerPath.waypointsFromPoses(AUTO_START, AUTO_END),
                        new PathConstraints(2.0, 2.0, 6.0, 6.0),
                        null,
                        new GoalEndState(0.0, AUTO_END.getRotation()));
        p.auto = Commands.sequence(AutoBuilder.resetOdom(AUTO_START), AutoBuilder.followPath(path));

        // As a robot reads its stick: forward is positive away from the driver.
        GenericHID gamepad = new NiDsXboxController(0).getHID();
        p.drive.setDefaultCommand(
                DriveCommands.joystickDrive(
                        p.drive,
                        DriveCommands.TeleopConfig.defaults(),
                        () -> -gamepad.getRawAxis(1),
                        () -> -gamepad.getRawAxis(0),
                        () -> -gamepad.getRawAxis(2)));

        // With the tag map gate between vision and the drive, as a robot has it.
        Vision vision =
                new Vision(
                        TagMap.gate(p.drive, () -> false),
                        field(),
                        Set.of(),
                        VisionParams.defaults(),
                        List.of(new CameraConfig("front", Transform3d.ZERO)),
                        p.camera);
        vision.correctHeadingAfterRestart();

        return new RobotBody() {
            @Override
            public Command getAutonomousCommand() {
                return p.withAuto ? p.auto : null;
            }
        };
    }

    // The robot and the match

    void place(Pose2d pose) {
        robot.drive.setSimTruePose(pose);
        // Placed by hand, before the gyro looks: it did not see that.
        robot.gyro.forget();
    }

    /** Where the robot really is. */
    Pose2d truth() {
        return robot.drive.getSimTruePose();
    }

    /** Where the robot believes it is. */
    Pose2d estimate() {
        return robot.drive.getPose();
    }

    void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / DT); i++) {
            SimHooks.stepTiming(DT);
            log.loop(this::loopFunc);
        }
    }

    private void mode(org.wpilib.hardware.hal.RobotMode mode, boolean enabled) {
        DriverStationSim.setRobotMode(mode);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    void auto() {
        mode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS, true);
    }

    void teleop() {
        mode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED, true);
    }

    void disable() {
        mode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED, false);
    }

    /** The left stick, as the driver holds it: positive away from them. 0 lets go. */
    void stick(double away) {
        DriverStationSim.setJoystickAxis(0, 1, -away);
        DriverStationSim.notifyNewData();
    }

    /**
     * Pushes the stick away for a second, and checks that the robot really moved away from the driver.
     * It lets go again.
     */
    void assertStickAwayMovesAway(Rotation2d awayFromDriver) {
        Translation2d before = truth().getTranslation();
        stick(0.6);
        run(1.0);
        stick(0.0);
        run(0.5);
        Translation2d moved = truth().getTranslation().minus(before);
        double along = moved.rotateBy(awayFromDriver.unaryMinus()).getX();
        double across = moved.rotateBy(awayFromDriver.unaryMinus()).getY();
        assertTrue(
                along > 0.5 && Math.abs(across) < 0.2 * along,
                () -> "stick away moved the robot " + along + " m away and " + across + " m to the left");
    }

    /** Someone rams the robot: it moves over 0.2 s, and no wheel turns for it. */
    void hit(double meters, double degrees) {
        int loops = 10;
        for (int i = 0; i < loops; i++) {
            Pose2d now = truth();
            robot.drive.setSimTruePose(
                    new Pose2d(
                            now.getTranslation().plus(new Translation2d(0.0, meters / loops)),
                            now.getRotation().plus(Rotation2d.fromDegrees(degrees / loops))));
            run(DT);
        }
    }

    // Field positions

    /** A blue position, turned into the same one for this alliance. */
    static Pose2d forAlliance(Pose2d blue, AllianceStationID station) {
        return AllianceFlipUtil.apply(blue, isRed(station));
    }

    static boolean isRed(AllianceStationID station) {
        return station.name().startsWith("RED");
    }

    /** The field direction away from this alliance's drivers. */
    static Rotation2d away(AllianceStationID station) {
        return isRed(station) ? Rotation2d.PI : Rotation2d.ZERO;
    }

    /** {@code pose}, moved by this much on the field and turned by this much. */
    static Pose2d offBy(Pose2d pose, double x, double y, double degrees) {
        return new Pose2d(
                pose.getTranslation().plus(new Translation2d(x, y)),
                pose.getRotation().plus(Rotation2d.fromDegrees(degrees)));
    }

    /** Where the auto would end if the robot drove its shape from {@code placed}, seeing nothing. */
    static Pose2d sameShapeFrom(Pose2d placed) {
        return placed.plus(new Transform2d(AUTO_START, AUTO_END));
    }

    // The pieces

    /** A gyro that counts from 0 at power-on and turns with the robot. */
    static final class SimGyro implements GyroIO {
        SwerveDrive drive;
        boolean lost = false;
        private Rotation2d last = null;
        private Rotation2d yaw = Rotation2d.ZERO;

        void forget() {
            last = null;
        }

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            Rotation2d now = drive.getSimTruePose().getRotation();
            if (last != null) {
                yaw = yaw.plus(now.minus(last));
            }
            last = now;
            inputs.connected = !lost;
            inputs.yawPosition = yaw;
            inputs.yawVelocityValid = false; // the drive takes the turn rate from the wheels
            inputs.odometryYawTimestamps =
                    lost ? new double[0] : new double[] {Timer.getTimestamp()};
            inputs.odometryYawPositions = lost ? new Rotation2d[0] : new Rotation2d[] {yaw};
        }
    }

    /** A simulated module whose drive motor can drop off the bus. */
    static final class BreakableModule implements ModuleIO {
        private final ModuleIOSim sim;
        boolean driveLost = false;
        private double lastPosition = 0.0;
        private double lastVelocity = 0.0;

        BreakableModule(
                SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                        constants) {
            sim = sim(constants);
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            sim.updateInputs(inputs);
            if (driveLost) {
                // As Phoenix does: the last values stay.
                inputs.driveConnected = false;
                inputs.drivePositionRad = lastPosition;
                inputs.driveVelocityRadPerSec = lastVelocity;
                inputs.odometryDrivePositionsRad = new double[] {lastPosition};
            } else {
                lastPosition = inputs.drivePositionRad;
                lastVelocity = inputs.driveVelocityRadPerSec;
            }
        }

        @Override
        public void setDriveOpenLoop(double output) {
            sim.setDriveOpenLoop(driveLost ? 0.0 : output);
        }

        @Override
        public void setTurnOpenLoop(double output) {
            sim.setTurnOpenLoop(output);
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            sim.setDriveVelocity(driveLost ? 0.0 : velocityRadPerSec);
        }

        @Override
        public void setTurnPosition(Rotation2d rotation) {
            sim.setTurnPosition(rotation);
        }
    }

    /** A camera in the middle of the robot that sees two tags from where the robot really is. */
    static final class SimCamera implements VisionIO {
        SwerveDrive drive;
        /** Whether there is anything to see. */
        boolean tags = true;

        boolean lost = false;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = !lost;
            inputs.hasTarget = false;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            if (lost || !tags) {
                return;
            }
            Pose3d camera = new Pose3d(drive.getSimTruePose());
            inputs.hasTarget = true;
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                Timer.getTimestamp(),
                                true,
                                new Transform3d(camera.getTranslation(), camera.getRotation()),
                                0.5)
                    };
            // Each tag where the field has it, so the camera's tag map is the robot's.
            inputs.tags =
                    new TagObservation[] {sees(camera, 1, TAG_1), sees(camera, 2, TAG_2)};
        }

        private static TagObservation sees(Pose3d camera, int id, Pose3d tag) {
            Transform3d toTag = new Transform3d(camera, tag);
            return new TagObservation(0, id, toTag, toTag, 0.0, true);
        }
    }

    private static final Pose3d TAG_1 = new Pose3d(8.0, 3.5, 0.5, Rotation3d.ZERO);
    private static final Pose3d TAG_2 = new Pose3d(8.0, 4.5, 0.5, Rotation3d.ZERO);

    private static Field field() {
        return new Field(
                "Expectations",
                "2027",
                "Test",
                null,
                16.541,
                8.069,
                "FRC",
                List.of(
                        new FieldTag(1, TAG_1), new FieldTag(2, TAG_2)));
    }

    private static ModuleIOSim sim(
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                    constants) {
        return new ModuleIOSim(constants, DCMotor.getKrakenX60(1), DCMotor.getKrakenX60(1));
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = 0.05;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 20.0;
        m.DriveInertia = 0.025;
        m.SteerInertia = 0.004;
        m.SlipCurrent = 60.0;
        return m;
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
                5.0,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                DCMotor.getKrakenX60(1),
                new PIDConstants(5.0),
                new PIDConstants(5.0));
    }
}
