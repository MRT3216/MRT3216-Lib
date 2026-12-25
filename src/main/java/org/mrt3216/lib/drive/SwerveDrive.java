// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import static org.wpilib.units.Units.Volts;

import java.util.Arrays;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.CollisionDetector;
import org.mrt3216.lib.util.EnergyTracker;
import org.mrt3216.lib.util.ImuMountCheck;
import org.mrt3216.lib.util.LoggedTracer;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.util.RateHistory;
import org.mrt3216.lib.vision.HeadingSource;
import org.mrt3216.lib.vision.VisionConsumer;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * Swerve drive subsystem: four {@link Module}s, a gyro, and a pose estimator fed by high-rate
 * odometry and vision.
 *
 * <p>Every decision reads logged inputs (never hardware directly), so a match log can be replayed
 * through this code and give the same answers. Robot code builds one with the IO implementations
 * for real, sim or replay, then wires PathPlanner with {@code AutoSetup.configurePathPlanner}.
 */
public class SwerveDrive extends SubsystemBase
        implements VisionConsumer, VisionConsumer.HeadingControl {
    private final SwerveConfig config;
    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
    private final CanBusIO canBusIO;
    private final CanBusIOInputsAutoLogged canBusInputs = new CanBusIOInputsAutoLogged();
    /** One yaw-rate sample per loop, for vision's fast-turn window. */
    private final RateHistory yawRateHistory = new RateHistory(1.0);
    /** Log-only: counts hits from the gyro's acceleration. Nothing reads it for control. */
    private final CollisionDetector collisionDetector = new CollisionDetector();
    private final Module[] modules = new Module[4]; // FL, FR, BL, BR
    private final SysIdRoutine sysId;
    /** Clear floor a drive SysId test may use when the caller does not say, meters. */
    public static final double SYSID_ROOM_METERS = 5.0;

    /** A drive SysId test ends at this speed, m/s. */
    public static final double SYSID_MAX_SPEED_MPS = 3.0;

    /** How hard the robot is assumed to stop after a SysId test, m/s^2: well under the tires' grip. */
    private static final double SYSID_STOPPING_MPS2 = 3.0;

    /**
     * How long the robot may go on driving after a SysId test last saw room to drive, seconds. Three
     * loops: one until the next check, one for the age of the readings, one for the motors to react.
     */
    private static final double SYSID_REACTION_SECS = 0.06;

    /** How much faster it may get meanwhile, m/s^2: about the most the tires can give. */
    private static final double SYSID_MAX_ACCEL_MPS2 = 10.0;

    /** Where each wheel was when the running SysId test began, meters. */
    private final double[] sysIdStartMeters = new double[modules.length];

    /** Clear floor for the running SysId test, meters. Zero lets nothing drive. */
    private double sysIdRoomMeters = 0.0;

    /** Static so a test JVM can build more than one SwerveDrive (alert IDs are per JVM). */
    private static final Alert gyroDisconnectedAlert =
            new Alert(
                    "Drive/GyroDisconnected",
                    "Disconnected gyro, using kinematics as fallback.",
                    Alert.Level.HIGH);
    private static final Alert gyroRebootedAlert =
            new Alert(
                    "Drive/GyroRebooted",
                    "Gyro rebooted. The wheels kept the heading, so it may be a little off:"
                            + " reset it when you can.",
                    Alert.Level.HIGH);

    private static final Alert imuYawReversedAlert =
            new Alert(
                    "Drive/GyroYawReversed",
                    "Gyro yaw turns the opposite way to the wheels. Check the gyro mount and"
                            + " its configuration.",
                    Alert.Level.HIGH);
    private static final Alert imuMountAlert =
            new Alert(
                    "Drive/GyroMountSuspect",
                    "Gyro mount looks wrong (tilted, flipped or turned). Check Drive/ImuMount/.",
                    Alert.Level.MEDIUM);
    private static final Alert odometryHeldAlert =
            new Alert(
                    "Drive/OdometryHeld",
                    "Too few swerve modules are answering to track the robot's position."
                            + " Only vision moves it now.",
                    Alert.Level.HIGH);
    private final ImuMountCheck imuMountCheck = new ImuMountCheck();
    private double lastImuCheckTime = Double.NaN;

    private final Translation2d[] moduleTranslations;
    private final SwerveDriveKinematics kinematics;
    private int headingSetCount = 0;
    private int headingSetByDriverCount = 0;
    private HeadingSource headingSource = HeadingSource.GUESS;
    private final HeadingSetInputs headingSet = new HeadingSetInputs();
    private final GyroHeading gyroHeading = new GyroHeading();
    // Set by periodic when any odometry sample this loop took its yaw from the wheels.
    private boolean yawFromWheelsThisLoop = false;
    private final OdometryGuard odometryGuard;
    // The first sample only sets the modules' starting positions, so it always holds.
    private boolean odometryStarted = false;
    private final SwerveDrivePoseEstimator poseEstimator;
    private final VisionCorrections visionCorrections;
    /**
     * Robot-relative velocity last sent to the modules (after wheel-speed limiting), or null when
     * the drive is not under velocity control (disabled, characterization).
     */
    private ChassisVelocities commandedRobotVelocities = null;
    /** Sim only (null on a real robot): where the simulated robot really is. */
    private final SimTruePose simTruePose;
    /** Whether {@link #setSimTruePose} was called: then only that call moves the simulated robot. */
    private boolean simPlaced = false;

    /** Builds a drive that does not log CAN bus status. */
    public SwerveDrive(
            SwerveConfig config,
            GyroIO gyroIO,
            ModuleIO flModuleIO,
            ModuleIO frModuleIO,
            ModuleIO blModuleIO,
            ModuleIO brModuleIO) {
        this(config, gyroIO, new CanBusIO() {}, flModuleIO, frModuleIO, blModuleIO, brModuleIO);
    }

    /**
     * @param canBusIO CAN bus status source for the drive bus: {@link CanBusIOPhoenix} on a robot,
     *     the default no-op in sim, and the logged inputs in replay
     */
    public SwerveDrive(
            SwerveConfig config,
            GyroIO gyroIO,
            CanBusIO canBusIO,
            ModuleIO flModuleIO,
            ModuleIO frModuleIO,
            ModuleIO blModuleIO,
            ModuleIO brModuleIO) {
        this.config = config;
        this.canBusIO = canBusIO;
        this.gyroIO = gyroIO;
        modules[0] = new Module(flModuleIO, 0, config.frontLeft());
        modules[1] = new Module(frModuleIO, 1, config.frontRight());
        modules[2] = new Module(blModuleIO, 2, config.backLeft());
        modules[3] = new Module(brModuleIO, 3, config.backRight());

        moduleTranslations = config.moduleTranslations();
        kinematics = new SwerveDriveKinematics(moduleTranslations);
        odometryGuard = new OdometryGuard(moduleTranslations, config.maxLinearSpeedMetersPerSec());
        poseEstimator =
                new SwerveDrivePoseEstimator(
                        kinematics, gyroHeading.heading(), odometryGuard.positions(), Pose2d.ZERO);
        visionCorrections = new VisionCorrections(poseEstimator::addVisionMeasurement);
        simTruePose =
                RobotBase.isSimulation()
                        ? new SimTruePose(kinematics, odometryGuard.positions(), Pose2d.ZERO)
                        : null;

        // Start odometry thread (does nothing if no real hardware registered)
        PhoenixOdometryThread.getInstance().start();

        sysId =
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                null,
                                null,
                                null,
                                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
                        new SysIdRoutine.Mechanism(
                                // Checked before every voltage, the first one too: the command itself
                                // is only asked whether it is done after it has driven.
                                (voltage) ->
                                        runCharacterization(sysIdLimitReached() ? 0.0 : voltage.in(Volts)),
                                null,
                                this));
    }

    /**
     * Reports each module's supply current to the energy tracker under {@code Drive/Module<i>}. Call
     * once per loop, before {@link EnergyTracker#periodic}.
     */
    public void reportEnergy(EnergyTracker tracker) {
        for (int i = 0; i < modules.length; i++) {
            tracker.reportSupplyCurrent(
                    "Drive/Module" + i,
                    modules[i].getDriveSupplyCurrentAmps(),
                    modules[i].getTurnSupplyCurrentAmps());
        }
    }

    /** Log-only collision detection (#63): no control reads it yet. */
    private void logCollisions() {
        double now = Timer.getTimestamp();
        boolean hit = false;
        if (gyroInputs.connected && gyroInputs.collisionSignalsValid) {
            hit =
                    collisionDetector.update(
                            now,
                            gyroInputs.accelXG,
                            gyroInputs.accelYG,
                            gyroInputs.accelZG,
                            gyroInputs.gravityXG,
                            gyroInputs.gravityYG,
                            gyroInputs.gravityZG);
        } else {
            // Break the jerk chain: the first good reading after an outage must not be
            // differenced against one from before it.
            collisionDetector.reportInvalid();
        }
        Logger.recordOutput("Drive/Collision/Hit", hit);
        Logger.recordOutput("Drive/Collision/Count", collisionDetector.hitCount());
        Logger.recordOutput("Drive/Collision/BumpedRecently", collisionDetector.bumpedRecently(now));
        Logger.recordOutput("Drive/Collision/JerkGPerSec", collisionDetector.lastJerkGPerSec());
        Logger.recordOutput("Drive/Collision/LastImpactG", collisionDetector.lastImpactVectorG());
    }

    /** For tests. */
    ImuMountCheck imuMountCheck() {
        return imuMountCheck;
    }

    /** Feeds the mount check from this loop's logged gyro inputs and the wheels' measured motion. */
    private void updateImuMountCheck() {
        double now = Timer.getTimestamp();
        double dt = now - lastImuCheckTime;
        lastImuCheckTime = now;
        Optional<ChassisVelocities> measured = measuredVelocities();
        if (measured.isEmpty()
                || !gyroInputs.connected
                || !gyroInputs.yawVelocityValid
                || !gyroInputs.diagnosticsConnected
                || Double.isNaN(dt)) {
            // Old or default wheel speeds, yaw rate, pitch, roll and acceleration are no evidence.
            imuMountCheck.skipLoop();
            return;
        }
        ChassisVelocities wheels = measured.get();
        imuMountCheck.update(
                dt,
                wheels.vx,
                wheels.vy,
                wheels.omega,
                gyroInputs.yawVelocityRadPerSec,
                gyroInputs.pitchPosition.getRadians(),
                gyroInputs.rollPosition.getRadians(),
                gyroInputs.accelXMetersPerSecSq,
                gyroInputs.accelYMetersPerSecSq);
        boolean yawReversed = imuMountCheck.yawSense() == ImuMountCheck.Verdict.WRONG;
        boolean mountSuspect =
                imuMountCheck.levelAtRest() == ImuMountCheck.Verdict.WRONG
                        || imuMountCheck.accelDirection() == ImuMountCheck.Verdict.WRONG;
        imuYawReversedAlert.set(yawReversed && RobotBase.isReal());
        imuMountAlert.set(mountSuspect && RobotBase.isReal());
        Logger.recordOutput("Drive/ImuMount/YawSense", imuMountCheck.yawSense());
        Logger.recordOutput("Drive/ImuMount/LevelAtRest", imuMountCheck.levelAtRest());
        Logger.recordOutput("Drive/ImuMount/AccelDirection", imuMountCheck.accelDirection());
    }

    @Override
    public void periodic() {
        // Outside the odometry lock: a slow CAN status read must not delay odometry sampling.
        canBusIO.updateInputs(canBusInputs);
        Logger.processInputs("Drive/CanBus", canBusInputs);

        PhoenixOdometryThread.ODOMETRY_LOCK.lock(); // Stop the thread writing while we read
        try {
            gyroIO.updateInputs(gyroInputs);
            Logger.processInputs("Drive/Gyro", gyroInputs);
            for (Module module : modules) {
                module.periodic();
            }
        } finally {
            PhoenixOdometryThread.ODOMETRY_LOCK.unlock();
        }

        if (RobotState.isDisabled()) {
            commandedRobotVelocities = null;
            for (Module module : modules) {
                module.stop();
            }
            Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
            Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
        }

        // Replay every odometry sample through the estimator
        yawFromWheelsThisLoop = false;
        gyroHeading.startLoop(
                gyroInputs.connected && gyroInputs.odometryYawPositions.length > 0,
                gyroInputs.resetOccurred);
        double[] sampleTimestamps = modules[0].getOdometryTimestamps();
        int sampleCount = sampleTimestamps.length;
        for (Module module : modules) {
            sampleCount = Math.min(sampleCount, module.getOdometryPositions().length);
        }
        boolean[] modulesAnswering = new boolean[4];
        String[] odometryRejects = new String[4];
        long[] odometryRejectCounts = new long[4];
        boolean odometryHeld = false;
        for (int i = 0; i < 4; i++) {
            odometryRejects[i] = "";
        }
        for (int i = 0; i < sampleCount; i++) {
            SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
            for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
                modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
                modulesAnswering[moduleIndex] = modules[moduleIndex].isOdometryValid(i);
            }
            // A module with bad readings must not move the pose: the others stand in for it.
            odometryGuard.update(sampleTimestamps[i], modulesAnswering, modulePositions);
            for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
                if (odometryGuard.reject(moduleIndex) != OdometryGuard.Reject.NONE) {
                    odometryRejects[moduleIndex] = odometryGuard.reject(moduleIndex).name();
                }
            }
            odometryHeld |= odometryGuard.isHolding();

            Rotation2d yaw = newYawSample(i);
            yawFromWheelsThisLoop |= !gyroHeading.usesGyro(yaw);
            Rotation2d heading = gyroHeading.sample(yaw, odometryGuard.headingChangeRad());

            poseEstimator.updateWithTime(
                    sampleTimestamps[i], heading, odometryGuard.positions());
            if (simTruePose != null) {
                simTruePose.update(modulePositions);
            }
        }
        // AdvantageKit logs this time once per loop, so a replay ignores the same camera frames.
        visionCorrections.odometryUpdated(Timer.getTimestamp(), Arrays.copyOf(sampleTimestamps, sampleCount));
        if (simTruePose != null) {
            Logger.recordOutput("Drive/SimTruePose", simTruePose.getPose());
            Logger.recordOutput("Drive/SimSlipFraction", simTruePose.getSlipFraction());
        }

        for (int i = 0; i < 4; i++) {
            odometryRejectCounts[i] = odometryGuard.rejectCount(i);
        }
        Logger.recordOutput("Drive/OdometryGuard/Rejects", odometryRejects);
        Logger.recordOutput("Drive/OdometryGuard/RejectCounts", odometryRejectCounts);
        Logger.recordOutput("Drive/OdometryGuard/Held", odometryHeld);
        if (sampleCount > 0) {
            odometryHeldAlert.set(odometryHeld && odometryStarted);
            odometryStarted = true;
        }

        gyroDisconnectedAlert.set(!gyroInputs.connected && RobotBase.isReal());
        MatchSummary.shared().recordConnection("Drive/Gyro", gyroInputs.connected);
        MatchSummary.shared()
                .recordAlert("Drive/GyroDisconnected", !gyroInputs.connected && RobotBase.isReal());
        gyroRebootedAlert.set(gyroHeading.rebooted());
        MatchSummary.shared().recordAlert("Drive/GyroRebooted", gyroHeading.rebooted());

        updateImuMountCheck();

        // Written here, not by @AutoLogOutput: AdvantageKit scans that annotation only in the
        // robot's own package (AutoLogOutputManager), and this class is org.mrt3216.lib.
        Logger.recordOutput("SwerveStates/Measured", getModuleVelocities());
        Logger.recordOutput("SwerveChassisVelocities/Measured", getChassisVelocities());
        Logger.recordOutput("SwerveChassisVelocities/CommandedField", getCommandedFieldVelocities());
        Logger.recordOutput("Odometry/Robot", getPose());
        Logger.recordOutput("Drive/HeadingSource", headingSource);

        // From logged inputs and the robot clock, so replay builds the same history.
        yawRateHistory.add(Timer.getTimestamp(), yawRateRadPerSec());
        logCollisions();
        LoggedTracer.record("Drive");
    }

    /**
     * Drives at the given robot-relative velocity.
     *
     * @param velocities robot-relative velocities in meters/sec and radians/sec
     */
    public void runVelocity(ChassisVelocities velocities) {
        ChassisVelocities discrete = velocities.discretize(0.02);
        SwerveModuleVelocity[] setpoints =
                SwerveDriveKinematics.desaturateWheelVelocities(
                        kinematics.toSwerveModuleVelocities(discrete),
                        config.maxLinearSpeedMetersPerSec());

        Logger.recordOutput("SwerveStates/Setpoints", setpoints);
        Logger.recordOutput("SwerveChassisVelocities/Setpoints", discrete);

        SwerveModuleVelocity[] optimized = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            optimized[i] = modules[i].runSetpoint(setpoints[i]);
        }
        Logger.recordOutput("SwerveStates/SetpointsOptimized", optimized);
        commandedRobotVelocities = kinematics.toChassisVelocities(setpoints);
    }

    /** Runs the drive in a straight line with the given open-loop output. */
    public void runCharacterization(double output) {
        commandedRobotVelocities = null;
        for (Module module : modules) {
            module.runCharacterization(output);
        }
    }

    /** Stops the drive. */
    public void stop() {
        runVelocity(new ChassisVelocities());
    }

    /**
     * Stops and turns the modules to an X to resist being pushed. The modules return to normal the
     * next time a nonzero velocity is requested.
     */
    public void stopWithX() {
        Rotation2d[] headings = new Rotation2d[4];
        for (int i = 0; i < 4; i++) {
            headings[i] =
                    new Rotation2d(Math.atan2(moduleTranslations[i].getY(), moduleTranslations[i].getX()));
        }
        kinematics.resetHeadings(headings);
        stop();
    }

    /** {@link #sysIdQuasistatic(SysIdRoutine.Direction, double)} with {@link #SYSID_ROOM_METERS}. */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdQuasistatic(direction, SYSID_ROOM_METERS);
    }

    /**
     * Quasistatic SysId test in the given direction: a slow voltage ramp in a straight line. It ends
     * by itself while the robot can still stop within {@code roomMeters} of where it started, or at
     * {@link #SYSID_MAX_SPEED_MPS}, and never drives when a limit is already reached or a wheel's
     * reading is not a real number. Still keep a hand on the disable key: the stopping distance is
     * calculated, not measured on a robot, and a wheel that slips or stops reporting is not the
     * robot's real distance.
     *
     * @param roomMeters clear floor in the direction of the test, meters
     * @throws IllegalArgumentException if the room is not a real number above zero
     */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction, double roomMeters) {
        return withinRoom(sysId.quasistatic(direction), roomMeters);
    }

    /** {@link #sysIdDynamic(SysIdRoutine.Direction, double)} with {@link #SYSID_ROOM_METERS}. */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdDynamic(direction, SYSID_ROOM_METERS);
    }

    /**
     * Dynamic SysId test in the given direction: a 7 V step in a straight line. It ends by itself
     * the same way as {@link #sysIdQuasistatic(SysIdRoutine.Direction, double)}.
     *
     * @param roomMeters clear floor in the direction of the test, meters
     * @throws IllegalArgumentException if the room is not a real number above zero
     */
    public Command sysIdDynamic(SysIdRoutine.Direction direction, double roomMeters) {
        return withinRoom(sysId.dynamic(direction), roomMeters);
    }

    /** Points the wheels straight for a second, then runs the test until a limit is reached. */
    private Command withinRoom(Command test, double roomMeters) {
        if (!Double.isFinite(roomMeters) || roomMeters <= 0.0) {
            throw new IllegalArgumentException(
                    "A drive SysId test needs its clear floor in meters, above zero. Got " + roomMeters);
        }
        return run(() -> runCharacterization(0.0))
                .withTimeout(1.0)
                .andThen(
                        runOnce(
                                () -> {
                                    for (int i = 0; i < modules.length; i++) {
                                        sysIdStartMeters[i] = modules[i].getPositionMeters();
                                    }
                                    sysIdRoomMeters = roomMeters;
                                }))
                .andThen(test.until(this::sysIdLimitReached));
    }

    /** The wheel that went farthest or fastest decides, so one dead module cannot hide the motion. */
    private boolean sysIdLimitReached() {
        double traveled = 0.0;
        double speed = 0.0;
        for (int i = 0; i < modules.length; i++) {
            traveled = Math.max(traveled, Math.abs(modules[i].getPositionMeters() - sysIdStartMeters[i]));
            speed = Math.max(speed, Math.abs(modules[i].getVelocityMetersPerSec()));
        }
        double brakingFrom = speed + SYSID_MAX_ACCEL_MPS2 * SYSID_REACTION_SECS;
        double stopping =
                brakingFrom * SYSID_REACTION_SECS
                        + brakingFrom * brakingFrom / (2.0 * SYSID_STOPPING_MPS2);
        // Written so that a reading that is not a real number ends the test too.
        return !(speed < SYSID_MAX_SPEED_MPS && traveled + stopping < sysIdRoomMeters);
    }

    /** Module velocities (angle and wheel speed), as each last reported them. */
    public SwerveModuleVelocity[] getModuleVelocities() {
        SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            velocities[i] = modules[i].getVelocity();
        }
        return velocities;
    }

    /** Module positions (angle and wheel distance). */
    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    /**
     * Measured robot-relative chassis velocities. A module that does not answer is left out, as in the
     * pose. Zero if fewer than two answer: the pose holds then too.
     */
    public ChassisVelocities getChassisVelocities() {
        return measuredVelocities().orElseGet(ChassisVelocities::new);
    }

    private Optional<ChassisVelocities> measuredVelocities() {
        SwerveModuleVelocity[] measured = getModuleVelocities();
        for (int i = 0; i < measured.length; i++) {
            if (!modules[i].isVelocityValid()) {
                measured[i] = null;
            }
        }
        return OdometryGuard.velocities(moduleTranslations, measured)
                .map(kinematics::toChassisVelocities);
    }

    /**
     * Field-relative velocity the drive is being commanded to, after wheel-speed limiting. Aiming
     * and shoot-on-the-move code should prefer this to the measured velocity, which lags the
     * command by a loop or more (6328 and 254 both aim from the setpoint). Falls back to the
     * measured velocity when the drive is not under velocity control.
     */
    public ChassisVelocities getCommandedFieldVelocities() {
        return commandedFieldVelocities(commandedRobotVelocities, getRotation(), getFieldVelocities());
    }

    /** The commanded robot-relative velocity turned field-relative, or {@code measuredField}. */
    static ChassisVelocities commandedFieldVelocities(
            ChassisVelocities commandedRobot, Rotation2d heading, ChassisVelocities measuredField) {
        return commandedRobot == null ? measuredField : commandedRobot.toFieldRelative(heading);
    }

    /**
     * Estimated pose at a past time, from the pose estimator's history (about 1.5 s), with vision
     * corrections since then applied. Use it to line up something measured at time {@code t} (a
     * game-piece detection, a shot) with where the robot was then. Empty when {@code t} is outside
     * the history.
     */
    public Optional<Pose2d> getPoseAt(double timestampSeconds) {
        return poseEstimator.sampleAt(timestampSeconds);
    }

    /** Measured field-relative chassis velocities. */
    public ChassisVelocities getFieldVelocities() {
        return getChassisVelocities().toFieldRelative(getRotation());
    }

    /** Drive position of each module in radians, for wheel radius characterization. */
    public double[] getWheelRadiusCharacterizationPositions() {
        double[] values = new double[4];
        for (int i = 0; i < 4; i++) {
            values[i] = modules[i].getWheelRadiusCharacterizationPosition();
        }
        return values;
    }

    /** Average module velocity in rotations/sec (Phoenix units), for FF characterization. */
    public double getFFCharacterizationVelocity() {
        double output = 0.0;
        for (Module module : modules) {
            output += module.getFFCharacterizationVelocity() / 4.0;
        }
        return output;
    }

    /**
     * Whether every {@link #getGyroRotation} update this loop came from a gyro sample. False when
     * the gyro is disconnected or any odometry sample lacked a gyro yaw, because those updates are
     * integrated from the wheels instead.
     */
    public boolean isGyroYawFromGyro() {
        return gyroInputs.connected && !yawFromWheelsThisLoop;
    }

    /** Raw gyro yaw from logged inputs (not fused with vision). */
    public Rotation2d getGyroRotation() {
        return gyroHeading.heading();
    }

    /** Estimated robot pose on the field. */
    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    /** Estimated robot heading. */
    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    /** The gyro's yaw at this odometry sample, or null when it has none that says anything now. */
    private Rotation2d newYawSample(int i) {
        boolean[] isNew = gyroInputs.odometryYawIsNew;
        if (i >= gyroInputs.odometryYawPositions.length || (i < isNew.length && !isNew[i])) {
            return null;
        }
        return gyroInputs.odometryYawPositions[i];
    }

    /**
     * Resets where the robot believes it is. In sim this also moves the simulated robot there, until
     * {@link #setSimTruePose} was called once: from then on the simulated robot stays where it is.
     *
     * <p>With a Driver Station attached this counts as the driver's word on the heading, also during auto,
     * and no camera turns it. An auto calls {@link #setPoseForAuto} instead.
     */
    public void setPose(Pose2d pose) {
        setPose(pose, false);
    }

    /** As {@link #setPose}, for an auto that puts the pose at its start. PathPlanner's autos do it by themselves. */
    public void setPoseForAuto(Pose2d pose) {
        setPose(pose, true);
    }

    private void setPose(Pose2d pose, boolean forAuto) {
        headingSet.byDriver = RobotState.isDSAttached() && !forAuto;
        headingSet.byAuto = RobotState.isDSAttached() && forAuto;
        Logger.processInputs("Drive/HeadingSet", headingSet); // so that a replay decides the same
        if (headingSet.byDriver) {
            headingSetByDriverCount++;
        }
        HeadingSource source =
                headingSet.byDriver
                        ? HeadingSource.DRIVER
                        : headingSet.byAuto ? HeadingSource.AUTO : HeadingSource.GUESS;
        setPose(pose, source);
    }

    /**
     * Assumes that the robot stands here, before a match: nothing has measured it. The robot code calls
     * this, never the driver. Cameras may correct it, see {@link
     * org.mrt3216.lib.vision.Vision#correctHeadingWhileDisabled}.
     *
     * @return false, and nothing changes, when something better than a guess has set the heading
     */
    public boolean guessPose(Pose2d pose) {
        if (headingSource != HeadingSource.GUESS) {
            return false;
        }
        setPose(pose, HeadingSource.GUESS);
        return true;
    }

    /** What set the heading no longer counts: from now on it is a guess. */
    public void doubtHeading() {
        headingSource = HeadingSource.GUESS;
    }

    private void setPose(Pose2d pose, HeadingSource source) {
        headingSetCount++;
        headingSource = source;
        resetEstimate(pose);
        if (simTruePose != null && !simPlaced) {
            simTruePose.reset(getModulePositions(), pose);
        }
    }

    private void resetEstimate(Pose2d pose) {
        gyroHeading.headingReset();
        poseEstimator.resetPosition(gyroHeading.heading(), odometryGuard.positions(), pose);
        visionCorrections.reset(Timer.getTimestamp());
    }

    @Override
    public Optional<HeadingControl> headingControl() {
        return Optional.of(this);
    }

    @Override
    public boolean turnHeading(Rotation2d by) {
        Pose2d pose = getPose();
        resetEstimate(new Pose2d(pose.getTranslation(), pose.getRotation().plus(by)));
        headingSource = HeadingSource.CAMERAS;
        return true;
    }

    @Override
    public void confirmHeading() {
        // It stays the driver's: a camera that is knocked afterwards may not turn it.
        headingSource =
                headingSource.isDrivers() ? HeadingSource.DRIVER_CONFIRMED : HeadingSource.CAMERAS;
    }

    @Override
    public HeadingSource headingSource() {
        return headingSource;
    }

    @Override
    public boolean mayTurnHeading() {
        return true;
    }

    @Override
    public int headingSetCount() {
        return headingSetCount;
    }

    @Override
    public int headingSetByDriverCount() {
        return headingSetByDriverCount;
    }

    /**
     * Sim only: where the simulated robot really is. Pass {@code drive::getSimTruePose} to {@code
     * VisionIOPhotonVisionSim} so cameras render from it. On a real robot this is the estimated
     * pose.
     */
    public Pose2d getSimTruePose() {
        return simTruePose != null ? simTruePose.getPose() : getPose();
    }

    /**
     * Sim only: picks the simulated robot up and puts it here. What the robot believes ({@link
     * #getPose}) does not change. From the first call on, {@link #setPose} no longer moves the
     * simulated robot, so a robot placed at the wrong spot or angle shows in sim, as it would for
     * real. Without any call such a robot always looks right: tests of a start or a heading reset must
     * use this. Does nothing on a real robot.
     */
    public void setSimTruePose(Pose2d pose) {
        if (simTruePose != null) {
            simPlaced = true;
            simTruePose.reset(getModulePositions(), pose);
        }
    }

    /**
     * Sim only: fraction of wheel travel lost to slip (0 to 0.5), so odometry drifts from the true
     * pose and vision has something to correct. Does nothing on a real robot.
     */
    public void setSimSlipFraction(double slipFraction) {
        if (simTruePose != null) {
            simTruePose.setSlipFraction(slipFraction);
        }
    }

    @Override
    public void addVisionMeasurement(
            Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
        visionCorrections.add(visionRobotPose, timestampSeconds, stdDevs);
    }

    /** Estimated heading at a past time, from the pose estimator's history (about 1.5 s). */
    @Override
    public Optional<Rotation2d> headingAt(double timestampSeconds) {
        return poseEstimator.sampleAt(timestampSeconds).map(Pose2d::getRotation);
    }

    /** Current yaw rate: the gyro's when connected and fresh, otherwise from the wheels. */
    @Override
    public double yawRateRadPerSec() {
        return gyroInputs.connected && gyroInputs.yawVelocityValid
                ? gyroInputs.yawVelocityRadPerSec
                : getChassisVelocities().omega;
    }

    /** Largest |yaw rate| over a past span, from one sample per loop over the last second. */
    @Override
    public double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
        return yawRateHistory
                .maxAbsBetween(startSeconds, endSeconds)
                .orElse(Math.abs(yawRateRadPerSec()));
    }

    /** Maximum linear speed in meters per second. */
    public double getMaxLinearSpeedMetersPerSec() {
        return config.maxLinearSpeedMetersPerSec();
    }

    /** Maximum angular speed in radians per second. */
    public double getMaxAngularSpeedRadPerSec() {
        return config.maxAngularSpeedRadPerSec();
    }

    /** The drivetrain config this drive was built from. */
    public SwerveConfig getConfig() {
        return config;
    }
}
