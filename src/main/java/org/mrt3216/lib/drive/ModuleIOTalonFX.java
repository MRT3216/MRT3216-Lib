// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import static org.mrt3216.lib.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.Queue;
import java.util.concurrent.atomic.AtomicReference;
import org.mrt3216.lib.mechanisms.MotorResetMonitor;
import org.mrt3216.lib.mechanisms.ProLicense;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/**
 * Module IO for a TalonFX drive motor, TalonFX turn motor and CANcoder, configured from Tuner X
 * module constants. Position signals go through {@link PhoenixOdometryThread} for high-rate,
 * time-synchronized odometry.
 *
 * <p>Steer-to-drive coupling: in most swerve modules the steering gears turn the drive gears, so
 * steering alone turns the wheel by {@code CouplingGearRatio / DriveMotorGearRatio} wheel rotations
 * per module rotation. This IO removes that from the drive position and velocity it reports, and
 * adds it to the drive velocity it commands, the same way CTRE's own swerve does. The correction is
 * made here, on the hardware side, so the logged inputs are already corrected and replay is exact.
 *
 * <p>Dead steer CANcoder: the steer motor changes to its own encoder, see {@link SteerFallback}.
 *
 * <p>Current limits: the drive stator limit is the module's slip current. The supply limit is left
 * as the robot's {@code DriveMotorInitialConfigs} set it; Phoenix 6 defaults to 70 A, dropping to
 * 40 A after 1 s.
 */
public class ModuleIOTalonFX implements ModuleIO {
    private final SwerveModuleConstants<
                    TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            constants;

    // Hardware objects
    private final TalonFX driveTalon;
    final TalonFX turnTalon; // not private: a test looks at what it was last told
    private final CANcoder cancoder;

    private final CoastOut coastRequest = new CoastOut();
    private final NeutralOut neutralRequest = new NeutralOut();

    // Voltage control requests
    private final VoltageOut voltageRequest = new VoltageOut(0);
    private final PositionVoltage positionVoltageRequest = new PositionVoltage(0.0);
    private final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0);

    // Torque-current control requests
    private final TorqueCurrentFOC torqueCurrentRequest = new TorqueCurrentFOC(0);
    private final PositionTorqueCurrentFOC positionTorqueCurrentRequest =
            new PositionTorqueCurrentFOC(0.0);
    private final VelocityTorqueCurrentFOC velocityTorqueCurrentRequest =
            new VelocityTorqueCurrentFOC(0.0);

    // Timestamp inputs from the odometry thread
    private final Queue<Double> timestampQueue;
    private final Queue<Boolean> odometryValidQueue;

    // Inputs from drive motor
    private final StatusSignal<Angle> drivePosition;
    private final Queue<Double> drivePositionQueue;
    private final StatusSignal<AngularVelocity> driveVelocity;
    private final StatusSignal<Voltage> driveAppliedVolts;
    private final StatusSignal<Current> driveCurrent;
    private final StatusSignal<Current> driveSupplyCurrent;
    private final StatusSignal<Temperature> driveTemperature;
    private final StatusSignal<Integer> driveFaultField;

    // Inputs from turn motor
    private final StatusSignal<Angle> turnAbsolutePosition;
    private final StatusSignal<Angle> turnPosition;
    private final Queue<Double> turnPositionQueue;
    private final StatusSignal<AngularVelocity> turnVelocity;
    private final StatusSignal<Voltage> turnAppliedVolts;
    private final StatusSignal<Current> turnCurrent;
    private final StatusSignal<Current> turnSupplyCurrent;
    private final StatusSignal<Temperature> turnTemperature;
    private final StatusSignal<Integer> turnFaultField;
    private final StatusSignal<Angle> turnRotorPosition;
    private final StatusSignal<AngularVelocity> turnRotorVelocity;
    private final StatusSignal<Boolean> turnSensorFault;
    private final StatusSignal<MagnetHealthValue> turnMagnetHealth;

    // What to do when the steer CANcoder dies
    private final SteerFallback steerFallback = new SteerFallback();
    private final FeedbackConfigs cancoderFeedback;
    private final FeedbackConfigs motorFeedback;
    /** Angle last asked of the steer motor, rotations; NaN when it is not told an angle. */
    private double turnTarget = Double.NaN;

    /** How an encoder change ended, and when, on the clock of Phoenix's messages. */
    private record EncoderChange(boolean worked, double atSecs) {}

    /** An encoder change that just ended, from its thread to the main loop. */
    private final AtomicReference<EncoderChange> endedEncoderChange = new AtomicReference<>();

    /** An encoder change waits this long for the motor's reply, and is tried 5 times. */
    private static final double CHANGE_TIMEOUT_SECS = 0.1;

    /** Older readings of the steer motor and the CANcoder say nothing about where the wheel points now. */
    private static final double MAX_CHECK_AGE_SECS = 0.1;

    // Every request above asks for FOC (Phoenix 6 turns it on unless told not to), so both motors
    // always use Phoenix Pro.
    private final ProLicense driveLicense;
    private final ProLicense turnLicense;

    /** Update rate of the supply current, temperature, fault and license signals. */
    private static final double HEALTH_SIGNAL_HZ = 10.0;

    // Connection debouncers
    private final Debouncer driveConnectedDebounce =
            new Debouncer(0.5, Debouncer.DebounceType.FALLING);
    private final Debouncer turnConnectedDebounce =
            new Debouncer(0.5, Debouncer.DebounceType.FALLING);
    private final Debouncer turnEncoderConnectedDebounce =
            new Debouncer(0.5, Debouncer.DebounceType.FALLING);

    private final double odometryFrequencyHz;
    // Reset detection: re-sends the status rates once after a reboot, while disabled
    private final MotorResetMonitor resetWatch = new MotorResetMonitor();
    private boolean resetBaselineTaken = false;

    // Steer-to-drive coupling, in wheel rotations per module rotation
    private final double couplingRatio;
    // Module angle (continuous rotations) when coupling tracking started; NaN until then
    private double couplingStartTurnRotations = Double.NaN;
    private final TurnCount loopTurns = new TurnCount();
    private final TurnCount sampleTurns = new TurnCount();

    /**
     * @param config drivetrain config (supplies the CAN bus and odometry rate)
     * @param constants Tuner X constants for this module
     */
    public ModuleIOTalonFX(
            SwerveConfig config,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                    constants) {
        this(config, constants, PhoenixOdometryThread.getInstance());
    }

    /** For tests, which read a thread of their own by hand. */
    ModuleIOTalonFX(
            SwerveConfig config,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                    constants,
            PhoenixOdometryThread odometryThread) {
        this.constants = constants;
        this.odometryFrequencyHz = config.odometryFrequencyHz();
        this.couplingRatio = couplingRatio(constants.CouplingGearRatio, constants.DriveMotorGearRatio);
        driveTalon = new TalonFX(constants.DriveMotorId, config.canBus());
        turnTalon = new TalonFX(constants.SteerMotorId, config.canBus());
        cancoder = new CANcoder(constants.EncoderId, config.canBus());

        // Configure drive motor
        var driveConfig = constants.DriveMotorInitialConfigs;
        driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveConfig.Slot0 = constants.DriveMotorGains;
        driveConfig.Feedback.SensorToMechanismRatio = constants.DriveMotorGearRatio;
        driveConfig.TorqueCurrent.PeakForwardTorqueCurrent = constants.SlipCurrent;
        driveConfig.TorqueCurrent.PeakReverseTorqueCurrent = -constants.SlipCurrent;
        driveConfig.CurrentLimits.StatorCurrentLimit = constants.SlipCurrent;
        driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        driveConfig.MotorOutput.Inverted =
                constants.DriveMotorInverted
                        ? InvertedValue.Clockwise_Positive
                        : InvertedValue.CounterClockwise_Positive;
        tryUntilOk(
                "Drive motor CAN " + constants.DriveMotorId + ": config",
                5,
                () -> driveTalon.getConfigurator().apply(driveConfig, 0.25));
        tryUntilOk(
                "Drive motor CAN " + constants.DriveMotorId + ": position reset",
                5,
                () -> driveTalon.setPosition(0.0, 0.25));

        // Configure turn motor
        var turnConfig = constants.SteerMotorInitialConfigs;
        turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        turnConfig.Slot0 = constants.SteerMotorGains;
        turnConfig.Feedback.FeedbackRemoteSensorID = constants.EncoderId;
        turnConfig.Feedback.FeedbackSensorSource =
                switch (constants.FeedbackSource) {
                    case RemoteCANcoder -> FeedbackSensorSourceValue.RemoteCANcoder;
                    case FusedCANcoder -> FeedbackSensorSourceValue.FusedCANcoder;
                    case SyncCANcoder -> FeedbackSensorSourceValue.SyncCANcoder;
                    default -> throw new IllegalArgumentException(
                            "ModuleIOTalonFX supports RemoteCANcoder, FusedCANcoder and SyncCANcoder"
                                    + " steer feedback only. Got "
                                    + constants.FeedbackSource);
                };
        turnConfig.Feedback.RotorToSensorRatio = constants.SteerMotorGearRatio;
        cancoderFeedback = turnConfig.Feedback.clone();
        motorFeedback =
                turnConfig
                        .Feedback
                        .clone()
                        .withFeedbackSensorSource(FeedbackSensorSourceValue.RotorSensor)
                        .withRotorToSensorRatio(1.0)
                        .withSensorToMechanismRatio(constants.SteerMotorGearRatio);
        turnConfig.MotionMagic.MotionMagicCruiseVelocity = 100.0 / constants.SteerMotorGearRatio;
        turnConfig.MotionMagic.MotionMagicAcceleration =
                turnConfig.MotionMagic.MotionMagicCruiseVelocity / 0.100;
        turnConfig.MotionMagic.MotionMagicExpo_kV = 0.12 * constants.SteerMotorGearRatio;
        turnConfig.MotionMagic.MotionMagicExpo_kA = 0.1;
        turnConfig.ClosedLoopGeneral.ContinuousWrap = true;
        turnConfig.MotorOutput.Inverted =
                constants.SteerMotorInverted
                        ? InvertedValue.Clockwise_Positive
                        : InvertedValue.CounterClockwise_Positive;
        tryUntilOk(
                "Turn motor CAN " + constants.SteerMotorId + ": config",
                5,
                () -> turnTalon.getConfigurator().apply(turnConfig, 0.25));

        // Configure CANcoder
        CANcoderConfiguration cancoderConfig = constants.EncoderInitialConfigs;
        cancoderConfig.MagnetSensor.MagnetOffset = constants.EncoderOffset;
        cancoderConfig.MagnetSensor.SensorDirection =
                constants.EncoderInverted
                        ? SensorDirectionValue.Clockwise_Positive
                        : SensorDirectionValue.CounterClockwise_Positive;
        tryUntilOk(
                "CANcoder CAN " + constants.EncoderId + ": config",
                5,
                () -> cancoder.getConfigurator().apply(cancoderConfig, 0.25));

        // Register with the odometry thread
        odometryThread.configure(config.odometryFrequencyHz(), config.canFd());
        timestampQueue = odometryThread.makeTimestampQueue();

        // Drive status signals
        drivePosition = driveTalon.getPosition();
        StatusSignal<Angle> odometryDrivePosition = drivePosition.clone();
        drivePositionQueue = odometryThread.registerSignal(odometryDrivePosition);
        driveVelocity = driveTalon.getVelocity();
        driveAppliedVolts = driveTalon.getMotorVoltage();
        driveCurrent = driveTalon.getStatorCurrent();
        driveSupplyCurrent = driveTalon.getSupplyCurrent();
        driveTemperature = driveTalon.getDeviceTemp();
        driveFaultField = driveTalon.getFaultField();
        driveLicense = new ProLicense(driveTalon);

        // Turn status signals
        turnAbsolutePosition = cancoder.getAbsolutePosition();
        turnPosition = turnTalon.getPosition();
        StatusSignal<Angle> odometryTurnPosition = turnPosition.clone();
        turnPositionQueue = odometryThread.registerSignal(odometryTurnPosition);
        odometryValidQueue =
                odometryThread.makeArrivingQueue(odometryDrivePosition, odometryTurnPosition);
        turnVelocity = turnTalon.getVelocity();
        turnAppliedVolts = turnTalon.getMotorVoltage();
        turnCurrent = turnTalon.getStatorCurrent();
        turnSupplyCurrent = turnTalon.getSupplyCurrent();
        turnTemperature = turnTalon.getDeviceTemp();
        turnFaultField = turnTalon.getFaultField();
        turnRotorPosition = turnTalon.getRotorPosition();
        turnRotorVelocity = turnTalon.getRotorVelocity();
        turnSensorFault = turnTalon.getFault_RemoteSensorDataInvalid();
        turnMagnetHealth = cancoder.getMagnetHealth();
        turnLicense = new ProLicense(turnTalon);

        applyStatusRates();
    }

    /**
     * Sends the status-signal rates. A rebooted TalonFX goes back to default rates, so this runs
     * again after a reset. It blocks on CAN replies: call it only while disabled (or in the constructor).
     */
    private void applyStatusRates() {
        // Status frame rates: odometry signals fast, everything else at 50 Hz
        BaseStatusSignal.setUpdateFrequencyForAll(
                odometryFrequencyHz, drivePosition, turnPosition);
        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0,
                driveVelocity,
                driveAppliedVolts,
                driveCurrent,
                turnAbsolutePosition,
                turnVelocity,
                turnAppliedVolts,
                turnCurrent,
                turnRotorPosition,
                turnRotorVelocity,
                turnSensorFault);
        // Health signals (supply current, temperature, faults, license) change slowly: 10 Hz is plenty
        BaseStatusSignal.setUpdateFrequencyForAll(
                HEALTH_SIGNAL_HZ,
                driveLicense.signal(),
                turnLicense.signal(),
                driveSupplyCurrent,
                driveTemperature,
                driveFaultField,
                turnSupplyCurrent,
                turnTemperature,
                turnFaultField,
                turnMagnetHealth);
        driveTalon.optimizeBusUtilization();
        turnTalon.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        var driveStatus =
                BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveAppliedVolts, driveCurrent);
        var turnStatus =
                BaseStatusSignal.refreshAll(turnPosition, turnVelocity, turnAppliedVolts, turnCurrent);
        var turnEncoderStatus = BaseStatusSignal.refreshAll(turnAbsolutePosition);
        // Health signals refresh on their own so a slow frame never marks the motor disconnected
        BaseStatusSignal.refreshAll(
                driveSupplyCurrent,
                driveTemperature,
                driveFaultField,
                turnSupplyCurrent,
                turnTemperature,
                turnFaultField,
                turnMagnetHealth);
        // On their own too: a lost one must not mark the motor disconnected
        BaseStatusSignal.refreshAll(turnRotorPosition, turnRotorVelocity, turnSensorFault);

        // A reboot resets position and the status rates. Report it in the logged inputs, and put the
        // rates back once the robot is disabled.
        boolean driveReset = driveTalon.hasResetOccurred();
        boolean turnReset = turnTalon.hasResetOccurred();
        if (!resetBaselineTaken) {
            // The first call only sets the baseline; do not count boot itself as a reboot
            resetBaselineTaken = true;
            driveReset = false;
            turnReset = false;
        }
        inputs.driveResetOccurred = driveReset;
        inputs.turnResetOccurred = turnReset;
        resetWatch.update(driveReset || turnReset);
        if (resetWatch.takeReapplyRequest(RobotState.isDisabled())) {
            applyStatusRates();
        }

        inputs.turnEncoderConnected = turnEncoderConnectedDebounce.calculate(turnEncoderStatus.isOK());
        updateSteerFallback(
                // Phoenix calls the last message of a silent motor OK for a good while
                turnStatus.isOK()
                        && PhoenixOdometryThread.isArriving(turnPosition, MAX_CHECK_AGE_SECS),
                PhoenixOdometryThread.isArriving(turnRotorPosition, MAX_CHECK_AGE_SECS)
                        && PhoenixOdometryThread.isArriving(turnRotorVelocity, MAX_CHECK_AGE_SECS)
                        && PhoenixOdometryThread.isArriving(turnSensorFault, MAX_CHECK_AGE_SECS),
                turnReset,
                PhoenixOdometryThread.isArriving(turnAbsolutePosition, MAX_CHECK_AGE_SECS),
                inputs);
        // The motor reports angle 0 while it has no CANcoder: say where the wheel really points
        double turnRotations = turnPosition.getValueAsDouble() + steerFallback.motorShift();
        double turnRotationsFromRotor = steerFallback.angleFrom(inputs.turnRotorRotations);
        if (inputs.turnSteeringLost && !Double.isNaN(turnRotationsFromRotor)) {
            turnRotations = turnRotationsFromRotor;
        }

        // Start coupling tracking at the first steer angle known to be right, so the drive position does
        // not jump at boot by however far the module happened to be turned. A motor whose CANcoder comes
        // later than itself says 0 at first.
        if (Double.isNaN(couplingStartTurnRotations) && !inputs.turnSteeringLost) {
            couplingStartTurnRotations = turnRotations;
        }

        // Drive inputs
        inputs.driveConnected = driveConnectedDebounce.calculate(driveStatus.isOK());
        inputs.drivePositionRad =
                Units.rotationsToRadians(
                        uncoupledDriveRotations(
                                drivePosition.getValueAsDouble(),
                                loopTurns.follow(
                                        turnRotations,
                                        !inputs.turnSteeringLost,
                                        steerFallback.countStart())));
        inputs.driveVelocityRadPerSec =
                Units.rotationsToRadians(
                        uncoupledDriveVelocity(
                                driveVelocity.getValueAsDouble(),
                                turnVelocity.getValueAsDouble(),
                                couplingRatio));
        inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
        inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();
        inputs.driveSupplyCurrentAmps = driveSupplyCurrent.getValueAsDouble();
        inputs.driveTemperatureCelsius = driveTemperature.getValueAsDouble();
        inputs.driveFaultField = driveFaultField.getValue();
        inputs.driveProLicenseMissing = driveLicense.isMissing();

        // Turn inputs
        inputs.turnConnected = turnConnectedDebounce.calculate(turnStatus.isOK());
        inputs.turnAbsolutePosition = Rotation2d.fromRotations(turnAbsolutePosition.getValueAsDouble());
        inputs.turnPosition = Rotation2d.fromRotations(turnRotations);
        inputs.turnVelocityRadPerSec = Units.rotationsToRadians(turnVelocity.getValueAsDouble());
        inputs.turnAppliedVolts = turnAppliedVolts.getValueAsDouble();
        inputs.turnCurrentAmps = turnCurrent.getValueAsDouble();
        inputs.turnSupplyCurrentAmps = turnSupplyCurrent.getValueAsDouble();
        inputs.turnTemperatureCelsius = turnTemperature.getValueAsDouble();
        inputs.turnFaultField = turnFaultField.getValue();
        inputs.turnProLicenseMissing = turnLicense.isMissing();

        // Odometry samples since last cycle. The thread fills all queues in one locked step, so
        // drive and turn sample i were read together.
        inputs.odometryTimestamps =
                timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        double[] turnSamples = turnPositionQueue.stream()
                        .mapToDouble(rotations -> rotations + steerFallback.motorShift())
                        .toArray();
        inputs.odometryValid = new boolean[odometryValidQueue.size()];
        for (int i = 0; i < inputs.odometryValid.length; i++) {
            inputs.odometryValid[i] =
                    odometryValidQueue.remove() && steerFallback.isOdometryTrusted();
        }
        double[] driveRotations =
                drivePositionQueue.stream().mapToDouble(Double::doubleValue).toArray();
        int sampleCount = Math.min(turnSamples.length, driveRotations.length);
        inputs.odometryDrivePositionsRad = new double[sampleCount];
        inputs.odometryTurnPositions = new Rotation2d[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            inputs.odometryDrivePositionsRad[i] =
                    Units.rotationsToRadians(
                            uncoupledDriveRotations(
                                    driveRotations[i],
                                    sampleTurns.follow(
                                            turnSamples[i],
                                            i >= inputs.odometryValid.length || inputs.odometryValid[i],
                                            steerFallback.countStart())));
            inputs.odometryTurnPositions[i] = Rotation2d.fromRotations(turnSamples[i]);
        }
        timestampQueue.clear();
        drivePositionQueue.clear();
        turnPositionQueue.clear();
    }

    /** Feeds {@link SteerFallback} and starts what it asks for. */
    private void updateSteerFallback(
            boolean motorAnswering,
            boolean checksAnswering,
            boolean motorReset,
            boolean encoderAnswering,
            ModuleIOInputs inputs) {
        double now = Timer.getMonotonicTimestamp();
        EncoderChange ended = endedEncoderChange.getAndSet(null);
        if (ended != null) {
            steerFallback.finished(now, ended.worked(), ended.atSecs());
        }
        // All angles moved on to the same moment: their messages are sent separately
        double position =
                BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnPosition, turnVelocity);
        double encoderAngle =
                BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnAbsolutePosition, turnVelocity);
        double rotor =
                BaseStatusSignal.getLatencyCompensatedValueAsDouble(
                                turnRotorPosition, turnRotorVelocity)
                        / constants.SteerMotorGearRatio;
        SteerFallback.Action action =
                steerFallback.update(
                        now,
                        new SteerFallback.Reading(
                                motorAnswering,
                                checksAnswering,
                                motorReset,
                                turnSensorFault.getValue(),
                                encoderAnswering,
                                // The last word counts: a missed message says nothing good
                                turnMagnetHealth.getValue() == MagnetHealthValue.Magnet_Red,
                                encoderAngle,
                                position,
                                PhoenixOdometryThread.frameTime(turnPosition),
                                rotor,
                                turnRotorVelocity.getValueAsDouble() / constants.SteerMotorGearRatio,
                                turnAppliedVolts.getValueAsDouble(),
                                turnTarget,
                                RobotState.isDisabled(),
                                // No test sees this one: the simulation never reports a brownout
                                RobotController.isBrownedOut()));
        switch (action) {
            case NONE -> {}
            case USE_MOTOR_ENCODER -> startEncoderChange(motorFeedback);
            case USE_CANCODER -> startEncoderChange(cancoderFeedback);
        }
        inputs.turnRotorRotations = rotor;
        inputs.turnSteeringLost = steerFallback.isSteeringLost();
        inputs.turnOnMotorEncoder = steerFallback.isOnMotorEncoder();
    }

    /** Changes the steer motor's encoder on another thread: that waits for the motor's replies. */
    private void startEncoderChange(FeedbackConfigs feedback) {
        // Its angle jumps, so the motor must not steer until it reports the new one
        turnTalon.setControl(neutralRequest);
        Thread thread =
                new Thread(
                        () -> {
                            boolean worked = false;
                            try {
                                worked =
                                        tryUntilOk(
                                                        5,
                                                        () ->
                                                                turnTalon
                                                                        .getConfigurator()
                                                                        .apply(feedback, CHANGE_TIMEOUT_SECS))
                                                .isOK();
                            } finally {
                                endedEncoderChange.set(
                                        new EncoderChange(worked, Utils.getCurrentTimeSeconds()));
                            }
                        },
                        "SteerEncoderChange" + constants.SteerMotorId);
        thread.setDaemon(true);
        thread.start();
    }

    /**
     * Wheel rotations of steer-to-drive coupling per module rotation.
     *
     * @param couplingGearRatio Tuner X's {@code kCoupleRatio}: drive motor rotations per module
     *     rotation
     * @param driveGearRatio drive motor rotations per wheel rotation
     */
    static double couplingRatio(double couplingGearRatio, double driveGearRatio) {
        return couplingGearRatio / driveGearRatio;
    }

    /**
     * How far the module turned, for the coupling. After a reboot or a change of encoder the motor may
     * count the same angle from another whole turn. The wheel did not turn then, so that must not look as if
     * the drive motor had been turned with it: of that one step only what is left without whole turns
     * counts. After a silence the motor still knows every turn it was pushed, so they all count.
     */
    static final class TurnCount {
        private double last = Double.NaN;
        private double turned = 0.0;
        private int countStart = 0;

        /**
         * @param rotations the module angle now
         * @param right whether that is known to be right; if not, the next right one is compared with
         *     the last right one
         * @param countStart {@link SteerFallback#countStart}
         * @return the angle, counted on from the first right one
         */
        double follow(double rotations, boolean right, int countStart) {
            if (right) {
                double step = rotations - last;
                if (countStart != this.countStart) {
                    step = Math.IEEEremainder(step, 1.0);
                }
                turned = Double.isNaN(last) ? rotations : turned + step;
                last = rotations;
                this.countStart = countStart;
            }
            return turned;
        }
    }

    /** Drive position in wheel rotations with the coupling from steering since startup removed. */
    private double uncoupledDriveRotations(double driveRotations, double turnRotations) {
        return uncoupledDrivePosition(
                driveRotations, turnRotations, couplingStartTurnRotations, couplingRatio);
    }

    /**
     * Drive position with the coupling removed.
     *
     * @param driveRotations measured wheel rotations
     * @param turnRotations module angle now, continuous rotations
     * @param startTurnRotations module angle when tracking started, or NaN if not started yet (then
     *     the drive position is returned unchanged)
     * @param couplingRatio wheel rotations per module rotation
     */
    static double uncoupledDrivePosition(
            double driveRotations,
            double turnRotations,
            double startTurnRotations,
            double couplingRatio) {
        if (Double.isNaN(startTurnRotations)) {
            return driveRotations;
        }
        return driveRotations - (turnRotations - startTurnRotations) * couplingRatio;
    }

    /** Measured wheel speed with the coupling removed, rotations per second. */
    static double uncoupledDriveVelocity(
            double driveRotPerSec, double turnRotPerSec, double couplingRatio) {
        return driveRotPerSec - turnRotPerSec * couplingRatio;
    }

    /**
     * Wheel speed to command so the wheel itself turns at the requested speed while the module
     * steers, rotations per second.
     */
    static double coupledDriveSetpoint(
            double wheelRotPerSec, double turnRotPerSec, double couplingRatio) {
        return wheelRotPerSec + turnRotPerSec * couplingRatio;
    }

    @Override
    public void setDriveOpenLoop(double output) {
        driveTalon.setControl(
                switch (constants.DriveMotorClosedLoopOutput) {
                    case Voltage -> voltageRequest.withOutput(output);
                    case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(output);
                });
    }

    @Override
    public void coastDrive() {
        driveTalon.setControl(coastRequest);
    }

    @Override
    public void setTurnOpenLoop(double output) {
        turnTarget = Double.NaN;
        if (steerFallback.isChanging()) {
            turnTalon.setControl(neutralRequest);
            return;
        }
        turnTalon.setControl(
                switch (constants.SteerMotorClosedLoopOutput) {
                    case Voltage -> voltageRequest.withOutput(output);
                    case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(output);
                });
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {
        // Add the wheel motion the steering causes, so the wheel itself turns at the requested speed.
        double velocityRotPerSec =
                coupledDriveSetpoint(
                        Units.radiansToRotations(velocityRadPerSec),
                        turnVelocity.getValueAsDouble(),
                        couplingRatio);
        driveTalon.setControl(
                switch (constants.DriveMotorClosedLoopOutput) {
                    case Voltage -> velocityVoltageRequest.withVelocity(velocityRotPerSec);
                    case TorqueCurrentFOC -> velocityTorqueCurrentRequest.withVelocity(velocityRotPerSec);
                });
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
        turnTarget = rotation.getRotations();
        if (!steerFallback.mayAskToSteer()) {
            turnTalon.setControl(neutralRequest); // its angle is wrong: it would turn anywhere
            return;
        }
        double motorTarget = turnTarget - steerFallback.motorShift();
        turnTalon.setControl(
                switch (constants.SteerMotorClosedLoopOutput) {
                    case Voltage -> positionVoltageRequest.withPosition(motorTarget);
                    case TorqueCurrentFOC -> positionTorqueCurrentRequest.withPosition(motorTarget);
                });
    }
}
