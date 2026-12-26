// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import static org.mrt3216.lib.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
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
import org.mrt3216.lib.mechanisms.MotorResetMonitor;
import org.mrt3216.lib.mechanisms.ProLicense;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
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
    private final TalonFX turnTalon;
    private final CANcoder cancoder;

    private final CoastOut coastRequest = new CoastOut();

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
    private final StatusSignal<MagnetHealthValue> turnMagnetHealth;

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

    /**
     * An angle older than this is not known any more. Five messages: a lost one or two must not stop a
     * wheel.
     */
    private static final double MAX_ANGLE_AGE_SECS = 0.1;

    /** The motor and the CANcoder agree within this, rotations (18 degrees). Well above gear play. */
    private static final double ANGLE_TOLERANCE = 0.05;

    /** At speed the two may be this much apart in time. RemoteCANcoder lags the most. */
    private static final double ANGLE_SKEW_SECS = 0.04;

    // True at first: samples from before the first check can hold a made-up angle
    private boolean steeringWasLost = true;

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

    /** For tests, which give each module its own odometry thread. */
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
                turnCurrent);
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

        // Start coupling tracking at the first good steer reading, so the drive position does not
        // jump at boot by however far the module happened to be turned.
        if (Double.isNaN(couplingStartTurnRotations) && turnStatus.isOK()) {
            couplingStartTurnRotations = turnPosition.getValueAsDouble();
        }

        // Drive inputs
        inputs.driveConnected = driveConnectedDebounce.calculate(driveStatus.isOK());
        inputs.drivePositionRad =
                Units.rotationsToRadians(
                        uncoupledDriveRotations(
                                drivePosition.getValueAsDouble(), turnPosition.getValueAsDouble()));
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
        inputs.turnEncoderConnected = turnEncoderConnectedDebounce.calculate(turnEncoderStatus.isOK());
        inputs.turnAbsolutePosition = Rotation2d.fromRotations(turnAbsolutePosition.getValueAsDouble());
        inputs.turnPosition = Rotation2d.fromRotations(turnPosition.getValueAsDouble());
        inputs.turnVelocityRadPerSec = Units.rotationsToRadians(turnVelocity.getValueAsDouble());
        inputs.turnAppliedVolts = turnAppliedVolts.getValueAsDouble();
        inputs.turnCurrentAmps = turnCurrent.getValueAsDouble();
        inputs.turnSupplyCurrentAmps = turnSupplyCurrent.getValueAsDouble();
        inputs.turnTemperatureCelsius = turnTemperature.getValueAsDouble();
        inputs.turnFaultField = turnFaultField.getValue();
        inputs.turnProLicenseMissing = turnLicense.isMissing();
        inputs.turnSteeringLost = isSteeringLost();

        // Odometry samples since last cycle. The thread fills all queues in one locked step, so
        // drive and turn sample i were read together.
        inputs.odometryTimestamps =
                timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        double[] turnRotations = turnPositionQueue.stream().mapToDouble(Double::doubleValue).toArray();
        double[] driveRotations =
                drivePositionQueue.stream().mapToDouble(Double::doubleValue).toArray();
        int sampleCount = Math.min(turnRotations.length, driveRotations.length);
        inputs.odometryDrivePositionsRad = new double[sampleCount];
        inputs.odometryTurnPositions = new Rotation2d[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            inputs.odometryDrivePositionsRad[i] =
                    Units.rotationsToRadians(uncoupledDriveRotations(driveRotations[i], turnRotations[i]));
            inputs.odometryTurnPositions[i] = Rotation2d.fromRotations(turnRotations[i]);
        }
        inputs.odometryValid = new boolean[odometryValidQueue.size()];
        for (int i = 0; i < inputs.odometryValid.length; i++) {
            // The oldest samples can be from before the last loop's check
            inputs.odometryValid[i] =
                    odometryValidQueue.remove() && !inputs.turnSteeringLost && !steeringWasLost;
        }
        steeringWasLost = inputs.turnSteeringLost;
        timestampQueue.clear();
        drivePositionQueue.clear();
        turnPositionQueue.clear();
    }

    /**
     * Whether nothing shows where the wheel points. The turn motor steers by the CANcoder. Without it the
     * simulated motor says angle 0, stops steering and still answers; its drive wheel would push the robot
     * the wrong way for the rest of the match.
     *
     * <p>The one rule: a wheel is driven only while its turn motor and its CANcoder are both heard and say the
     * same angle. Else it rolls freely, and it drives again in the first loop in which they do.
     *
     * <p>Left out on purpose, to keep this simple:
     *
     * <ul>
     *   <li>Steering on by the motor's own encoder. The robot goes on with three driven wheels until the
     *       CANcoder is back. Once the CANcoder is dead nothing can prove the motor's own count after a reboot,
     *       and changing the encoder of an enabled motor was never tried on a robot.
     *   <li>The motor's fault for a missing CANcoder. It can come late, and SyncCANcoder raises none. A motor
     *       that could steer on without its CANcoder, or with a magnet called bad, loses its wheel all the same.
     *   <li>A wait before the wheel drives again. A CANcoder that comes and goes stops its wheel only while it
     *       is gone.
     *   <li>A motor that is right about the angle but does not turn, or a CANcoder that slips on its shaft, or
     *       that is frozen but still answers. Nothing here sees those; it was the same before.
     * </ul>
     *
     * <p>Known limit: until the CANcoder's last angle is 0.1 s old, a made-up angle within 18 degrees of it
     * (more while steering fast) still counts, and the wheel is driven that far off.
     */
    private boolean isSteeringLost() {
        // Phoenix calls the last message of a silent device OK for a good while, so ask for its age
        boolean heard =
                PhoenixOdometryThread.isArriving(turnPosition, MAX_ANGLE_AGE_SECS)
                        && PhoenixOdometryThread.isArriving(turnAbsolutePosition, MAX_ANGLE_AGE_SECS);
        // With its magnet out of range the CANcoder answers, but the simulated motor does not steer by it
        boolean magnetBad = turnMagnetHealth.getValue() == MagnetHealthValue.Magnet_Red;
        return !heard
                || magnetBad
                || !anglesAgree(
                        // Moved on to the same moment: their messages are sent separately
                        BaseStatusSignal.getLatencyCompensatedValueAsDouble(turnPosition, turnVelocity),
                        BaseStatusSignal.getLatencyCompensatedValueAsDouble(
                                turnAbsolutePosition, turnVelocity),
                        turnVelocity.getValueAsDouble());
    }

    /** Whether two module angles are the same, whole turns aside. Rotations, and rotations per second. */
    static boolean anglesAgree(double motor, double cancoder, double speed) {
        double apart = motor - cancoder;
        return Math.abs(apart - Math.rint(apart)) <= ANGLE_TOLERANCE + Math.abs(speed) * ANGLE_SKEW_SECS;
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
        turnTalon.setControl(
                switch (constants.SteerMotorClosedLoopOutput) {
                    case Voltage -> voltageRequest.withOutput(output);
                    case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(output);
                });
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {
        // Add the wheel motion the steering causes, so the wheel itself turns at the requested speed.
        // The last speed of a motor that went silent is no motion: a stopped wheel would creep on by it.
        double turnRotPerSec =
                PhoenixOdometryThread.isArriving(turnVelocity, MAX_ANGLE_AGE_SECS)
                        ? turnVelocity.getValueAsDouble()
                        : 0.0;
        double velocityRotPerSec =
                coupledDriveSetpoint(
                        Units.radiansToRotations(velocityRadPerSec),
                        turnRotPerSec,
                        couplingRatio);
        driveTalon.setControl(
                switch (constants.DriveMotorClosedLoopOutput) {
                    case Voltage -> velocityVoltageRequest.withVelocity(velocityRotPerSec);
                    case TorqueCurrentFOC -> velocityTorqueCurrentRequest.withVelocity(velocityRotPerSec);
                });
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
        turnTalon.setControl(
                switch (constants.SteerMotorClosedLoopOutput) {
                    case Voltage -> positionVoltageRequest.withPosition(rotation.getRotations());
                    case TorqueCurrentFOC -> positionTorqueCurrentRequest.withPosition(
                            rotation.getRotations());
                });
    }
}
