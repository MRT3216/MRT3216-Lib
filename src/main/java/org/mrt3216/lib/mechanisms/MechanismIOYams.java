// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.mrt3216.lib.util.PhoenixUtil.tryUntilOk;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoublePredicate;
import java.util.function.DoubleSupplier;
import java.util.stream.IntStream;
import java.util.stream.Stream;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.util.Alert;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/**
 * {@link MechanismIO} backed by any YAMS mechanism (Arm, Elevator, FlyWheel, Pivot...).
 *
 * <p>The same class runs on the real robot and in simulation: YAMS simulates the motor and the
 * mechanism physics itself ({@code simIterate}). Each mechanism's {@code ...IOTalonFX} class only
 * builds the YAMS objects and passes the mechanism here.
 *
 * <p>A TalonFX that is set up to use Phoenix Pro but has no license raises an alert from here, not from
 * the subsystem, so every robot's mechanisms have it. The logged inputs say the same.
 */
public class MechanismIOYams implements MechanismIO {
    /** YAMS turns FOC off for these, one to four on a gearbox, and on for every other motor. */
    private static final List<DCMotor> MOTORS_WITHOUT_FOC =
            IntStream.rangeClosed(1, 4)
                    .boxed()
                    .flatMap(
                            count ->
                                    Stream.of(
                                            DCMotor.getKrakenX60(count),
                                            DCMotor.getKrakenX44(count),
                                            DCMotor.getFalcon500(count)))
                    .toList();

    /** One per motor: an alert name can be used once per program, and tests build several of these. */
    private static final Map<String, Alert> LICENSE_ALERTS = new HashMap<>();

    private final SmartMechanism mechanism;
    private final SmartMotorController motor;
    private final Optional<TalonFX> talon;
    private final Optional<ProLicense> license;
    private final BooleanSupplier connected;
    private final BooleanSupplier resetOccurred;
    private final DoublePredicate writePosition;
    private final DoubleSupplier positionTime;

    /** Where a TalonFX without an external encoder says the mechanism is; empty for any other motor. */
    private final Optional<TalonPosition> talonPosition;
    private final Optional<ExternalPosition> externalPosition;

    private boolean resetBaselineTaken = false;
    private double confirmedResetRotations = Double.NaN;

    /** The time of the newest position so far; only a later one is new. Never goes back. */
    private double newestPositionTime = Double.NaN;

    /** Whether the times can be known: for a TalonFX always, else from the first one on. */
    private boolean positionTimed;

    /**
     * For a TalonFX, the motor's connection, reboots and position resets are read too. For any other
     * motor controller they are not known: it always counts as connected and never as rebooted, and
     * {@link BenchMechanism#setHome} is never confirmed. Use the full constructor to supply them.
     *
     * <p>With an external CANcoder or CANdi the position is that sensor's, so it is new only while the
     * sensor itself sends it and the motor trusts it. With any other external encoder no position
     * counts as new.
     *
     * @param mechanism the YAMS mechanism to drive; its motor controller is read for the logged inputs
     */
    public MechanismIOYams(SmartMechanism mechanism) {
        this(mechanism, talonFX(mechanism));
    }

    private MechanismIOYams(SmartMechanism mechanism, Optional<TalonFX> talon) {
        Optional<ExternalPosition> external = talon.flatMap(motor -> externalPosition(mechanism, motor));
        Optional<TalonPosition> talonPosition =
                external.isPresent() ? Optional.empty() : talon.map(TalonPosition::new);
        DoubleSupplier positionTime =
                () ->
                        external.map(ExternalPosition::time)
                                .or(() -> talonPosition.map(TalonPosition::time))
                                .orElse(Double.NaN);
        this(
                mechanism,
                () -> talon.map(TalonFX::isConnected).orElse(true),
                () -> talon.map(TalonFX::hasResetOccurred).orElse(false),
                // YAMS makes the TalonFX count in mechanism rotations, so they need no conversion.
                rotations -> talon.map(motor -> tookIt(motor.setPosition(rotations))).orElse(false),
                positionTime,
                talon.isPresent(),
                talonPosition,
                external);
    }

    /**
     * @param mechanism the YAMS mechanism to drive; its motor controller is read for the logged inputs
     * @param connected whether the motor controller answers right now
     * @param resetOccurred whether the motor controller rebooted since the last call; the first
     *     answer is ignored, because it reports the boot itself
     * @param writePosition writes a mechanism position, in rotations, to the motor controller and
     *     says whether it answered that it took it. False when that cannot be known
     * @param positionTime when the newest position arrived from the motor controller, seconds; NaN when
     *     that cannot be known. Use a clock that never starts over, like the robot controller's: after
     *     a jump back no position counts as new until the old time is passed, so the mechanism arrives
     *     nowhere and can't be homed. The motor controller's own clock starts over when it reboots
     */
    public MechanismIOYams(
            SmartMechanism mechanism,
            BooleanSupplier connected,
            BooleanSupplier resetOccurred,
            DoublePredicate writePosition,
            DoubleSupplier positionTime) {
        this(
                mechanism, connected, resetOccurred, writePosition, positionTime, false);
    }

    MechanismIOYams(
            SmartMechanism mechanism,
            BooleanSupplier connected,
            BooleanSupplier resetOccurred,
            DoublePredicate writePosition,
            DoubleSupplier positionTime,
            boolean positionTimed) {
        this(
                mechanism,
                connected,
                resetOccurred,
                writePosition,
                positionTime,
                positionTimed,
                Optional.empty(),
                Optional.empty());
    }

    private MechanismIOYams(
            SmartMechanism mechanism,
            BooleanSupplier connected,
            BooleanSupplier resetOccurred,
            DoublePredicate writePosition,
            DoubleSupplier positionTime,
            boolean positionTimed,
            Optional<TalonPosition> talonPosition,
            Optional<ExternalPosition> externalPosition) {
        this.mechanism = mechanism;
        this.motor = mechanism.getMotorController();
        this.talon = talonFX(mechanism);
        this.license = talon.map(ProLicense::new);
        this.connected = connected;
        this.resetOccurred = resetOccurred;
        this.writePosition = writePosition;
        this.positionTime = positionTime;
        this.positionTimed = positionTimed;
        this.talonPosition = talonPosition;
        this.externalPosition = externalPosition;
    }

    /** Phoenix waits for the motor's answer; no answer in time is an error too. */
    static boolean tookIt(StatusCode answer) {
        return answer.isOK();
    }

    /** When a signal's newest value arrived; NaN when the read fails. Refreshes it. */
    static double arrivalTime(BaseStatusSignal signal) {
        if (!BaseStatusSignal.refreshAll(false, signal).isOK()) {
            return Double.NaN; // whatever it still holds, nobody vouches for it
        }
        // The robot controller's own clock: the motor's could start over when the motor reboots.
        return signal.getAllTimestamps().getSystemTimestamp().getTime();
    }

    /**
     * The position the TalonFX's own closed loop uses, in mechanism rotations. YAMS reports the rotor's
     * position instead, geared down: the same number, but on a CAN 2.0 bus a TalonFX sends that one only
     * 4 times a second and this one 50 times. The value and its time come from one signal, so a time
     * can never vouch for another signal's older value.
     */
    static final class TalonPosition {
        private final StatusSignal<Angle> position;
        private final StatusSignal<AngularVelocity> velocity;

        TalonPosition(TalonFX talon) {
            // Copies: nothing else refreshes them between the time and the value.
            position = talon.getPosition(false).clone();
            velocity = talon.getVelocity(false).clone();
        }

        double time() {
            return arrivalTime(position);
        }

        /** The position whose time was read last, and the newest speed. */
        void read(MotorInputs inputs) {
            inputs.positionRotations = position.getValueAsDouble();
            inputs.velocityRotationsPerSec = velocity.refresh(false).getValueAsDouble();
        }
    }

    /** Empty when YAMS reads the motor's own position. */
    private static Optional<ExternalPosition> externalPosition(SmartMechanism mechanism, TalonFX talon) {
        var config = mechanism.getMotorController().getConfig();
        if (!config.getUseExternalFeedback() || config.getExternalEncoder().isEmpty()) {
            return Optional.empty();
        }
        return Optional.of(
                new ExternalPosition(
                        externalPosition(mechanism.getMotorController(), config.getExternalEncoder().get()),
                        new SensorFault(talon)));
    }

    /**
     * When the external encoder that YAMS reads the position from last sent it.
     *
     * <p>A CANcoder with its magnet out of range, or a CANdi with nothing plugged in, still answers and
     * sends its last position over and over. The motor knows: "the remote sensor disappears from the CAN
     * bus or indicates its data is no longer valid" (CTRE). Phoenix does not simulate an unplugged
     * CANdi, so only the CANcoder's case is tested.
     */
    private record ExternalPosition(Optional<StatusSignal<Angle>> signal, SensorFault fault) {
        double time() {
            return timeOf(signal);
        }

        /** A reading's time, but NaN unless the motor newly says that the data can be trusted. */
        double vouchFor(double time) {
            return fault.vouchFor(time);
        }
    }

    /**
     * The motor's word on whether the data of its external encoder is worth anything.
     *
     * <p>It says so twice. The fault itself is the state right now, and only its last message can be
     * read: one that came and went between two loops is never seen. The sticky fault stays on until it
     * is cleared, so it shows that one too. It is cleared here once the fault is over; until the motor
     * says that it is off, no position counts as new.
     */
    private static final class SensorFault {
        /** As often as the motor sends its position. The default, 4 times a second, is too slow. */
        private static final double RATE_HZ = 50.0;

        /** Without a message for this long the motor has lost the rate, by a reboot most likely. */
        private static final double RATE_LOST_SECS = 0.1;

        /** The rate is asked for again no more often than this. */
        private static final double RETRY_SECS = 0.5;

        /** The same for clearing the sticky fault: a few messages, enough to see that it worked. */
        private static final double CLEAR_RETRY_SECS = 0.1;

        private final TalonFX talon;
        private final StatusSignal<Boolean> invalid;
        private final StatusSignal<Boolean> stickyInvalid;
        private final Voucher voucher = new Voucher();
        private double askedSecs;
        private double clearedSecs = Double.NEGATIVE_INFINITY;

        SensorFault(TalonFX talon) {
            this.talon = talon;
            invalid = talon.getFault_RemoteSensorDataInvalid(false).clone();
            stickyInvalid = talon.getStickyFault_RemoteSensorDataInvalid(false).clone();
            tryUntilOk(
                    "TalonFX CAN " + talon.getDeviceID() + ": rate of its remote sensor faults",
                    5,
                    () -> BaseStatusSignal.setUpdateFrequencyForAll(RATE_HZ, invalid, stickyInvalid));
            // One from before, even from another match, says nothing about now.
            tryUntilOk(
                    "TalonFX CAN " + talon.getDeviceID() + ": clear its old remote sensor fault",
                    5,
                    () -> talon.clearStickyFault_RemoteSensorDataInvalid());
            askedSecs = Timer.getMonotonicTimestamp();
        }

        double vouchFor(double positionTime) {
            double wordTime = arrivalTime(invalid);
            double stickyTime = arrivalTime(stickyInvalid);
            double now = Timer.getMonotonicTimestamp();
            double latency =
                    Math.max(invalid.getTimestamp().getLatency(), stickyInvalid.getTimestamp().getLatency());
            if (latency > RATE_LOST_SECS && now - askedSecs > RETRY_SECS) {
                // Neither waits for the answer
                invalid.setUpdateFrequency(RATE_HZ, 0.0);
                stickyInvalid.setUpdateFrequency(RATE_HZ, 0.0);
                askedSecs = now;
            }
            if (Voucher.isOver(invalid.getValue(), stickyInvalid.getValue())
                    && now - clearedSecs > CLEAR_RETRY_SECS) {
                // Does not wait either. Phoenix calls that an error, but sends it: the next messages tell.
                talon.clearStickyFault_RemoteSensorDataInvalid(0.0);
                clearedSecs = now;
            }
            return voucher.vouch(positionTime, wordTime, stickyTime, isReported());
        }

        /** The motor's last word: the data is worth nothing, or was at some moment since the last clear. */
        boolean isReported() {
            return Voucher.isReported(invalid.getValue(), stickyInvalid.getValue());
        }
    }

    /**
     * Pairs each position with a word of the motor that its sensor is fine. One word vouches for one
     * position: when the word stops coming, an old "fine" is worth nothing. The word is two messages,
     * the fault and the sticky fault, and both must be new.
     */
    static final class Voucher {
        private double usedWordTime = Double.NEGATIVE_INFINITY;
        private double usedStickyTime = Double.NEGATIVE_INFINITY;

        /** Either one is enough: nobody promises that both messages show a new fault at once. */
        static boolean isReported(boolean fault, boolean stickyFault) {
            return fault || stickyFault;
        }

        /**
         * Whether the sticky fault may be cleared. Not while the fault is still on: it might not come on
         * a second time for the same fault.
         */
        static boolean isOver(boolean fault, boolean stickyFault) {
            return stickyFault && !fault;
        }

        /**
         * @param positionTime when the newest position arrived; NaN when it could not be read
         * @param wordTime the same for the motor's fault
         * @param stickyTime the same for its sticky fault
         * @param invalid the motor's word, from either: the data is worth nothing
         * @return the position's time if it may count as new, else NaN
         */
        double vouch(double positionTime, double wordTime, double stickyTime, boolean invalid) {
            // Not when either is NaN
            boolean isNew = wordTime > usedWordTime && stickyTime > usedStickyTime;
            if (invalid || !isNew) {
                return Double.NaN;
            }
            usedWordTime = wordTime;
            usedStickyTime = stickyTime;
            return positionTime;
        }
    }

    /** NaN when it is not known which signal it is: that must not look new. */
    static double timeOf(Optional<StatusSignal<Angle>> position) {
        return position.map(MechanismIOYams::arrivalTime).orElse(Double.NaN);
    }

    /** A copy of the very signal that YAMS reads the external encoder's position from. */
    static Optional<StatusSignal<Angle>> externalPosition(SmartMotorController motor, Object encoder) {
        if (encoder instanceof CANcoder cancoder) {
            return Optional.of(cancoder.getPosition(false).clone());
        }
        if (encoder instanceof CANdi candi && motor instanceof TalonFXWrapper talon) {
            // Only the input that is used: the other one must not vouch for it.
            if (talon.useCANdiPWM1()) {
                return Optional.of(candi.getPWM1Position(false).clone());
            }
            if (talon.useCANdiPWM2()) {
                return Optional.of(candi.getPWM2Position(false).clone());
            }
        }
        return Optional.empty();
    }

    /**
     * Takes in when a position arrived; true if it is later than every one before it and the motor
     * vouches for it. Without the motor's word it is used up all the same.
     */
    private boolean isNewPosition(double time) {
        double vouched =
                externalPosition.isPresent() ? externalPosition.get().vouchFor(time) : time;
        if (!Double.isFinite(time)) {
            return false;
        }
        if (Double.isNaN(newestPositionTime)) {
            newestPositionTime = vouched; // the first one could be of any age
            return false;
        }
        boolean later = time > newestPositionTime;
        useUp(time);
        return later && !Double.isNaN(vouched);
    }

    /** No position that arrived up to this time counts as new later. */
    private void useUp(double time) {
        if (Double.isFinite(time) && time > newestPositionTime) { // not before the first one
            newestPositionTime = time;
        }
    }

    private static Optional<TalonFX> talonFX(SmartMechanism mechanism) {
        return mechanism.getMotorController().getMotorController() instanceof TalonFX talon
                ? Optional.of(talon)
                : Optional.empty();
    }

    /** The alert for one motor. Two buses can have a motor with the same CAN ID. */
    static Alert licenseAlert(TalonFX motor) {
        String bus = motor.getNetwork().getName();
        String name = "CAN " + motor.getDeviceID() + (bus.isEmpty() ? "" : " on " + bus);
        return LICENSE_ALERTS.computeIfAbsent(
                name,
                key ->
                        new Alert(
                                "PhoenixPro/" + key,
                                "Motor "
                                        + key
                                        + " has no Phoenix Pro license, but is set up to use it. It is weaker"
                                        + " without FOC, or does not run in torque-current control.",
                                Alert.Level.MEDIUM));
    }

    /**
     * Whether YAMS set this TalonFX up to use Phoenix Pro: with FOC, or with a CANcoder or CANdi, which
     * YAMS always fuses with the motor's own sensor.
     */
    static boolean usesPro(SmartMotorController motor) {
        var config = motor.getConfig();
        Object encoder = config.getExternalEncoder().orElse(null);
        boolean fused =
                config.getUseExternalFeedback() && (encoder instanceof CANcoder || encoder instanceof CANdi);
        boolean foc = MOTORS_WITHOUT_FOC.stream().noneMatch(plain -> isSame(plain, motor.getDCMotor()));
        return foc || fused || config.getVendorControlRequest().filter(MechanismIOYams::asksForFoc).isPresent();
    }

    /** A robot can give YAMS its own Phoenix request, with FOC whatever the motor is. */
    private static boolean asksForFoc(Object vendorRequest) {
        return vendorRequest instanceof ControlRequest request
                && (request.getName().endsWith("TorqueCurrentFOC")
                        || Boolean.parseBoolean(request.getControlInfo().get("EnableFOC")));
    }

    /** As YAMS compares them: a DCMotor has no equals. */
    private static boolean isSame(DCMotor a, DCMotor b) {
        return a.stallTorque == b.stallTorque
                && a.stallCurrent == b.stallCurrent
                && a.freeCurrent == b.freeCurrent
                && a.freeSpeed == b.freeSpeed
                && a.nominalVoltage == b.nominalVoltage;
    }

    @Override
    public void updateInputs(MotorInputs inputs) {
        inputs.proLicenseMissing = license.map(ProLicense::isMissing).orElse(false) && usesPro(motor);
        talon.ifPresent(device -> licenseAlert(device).set(inputs.proLicenseMissing));
        boolean reset = resetOccurred.getAsBoolean() && resetBaselineTaken;
        resetBaselineTaken = true;
        if (reset) {
            confirmedResetRotations = Double.NaN; // whatever it took, it has forgotten
        }
        inputs.confirmedResetRotations = confirmedResetRotations;
        // YAMS reads the position for itself. If the time is the same before and after that, it is the
        // time of that very position. If not, another one arrived in between and everything is read
        // again: throwing it away could go on for as long as the encoder keeps step with the loop.
        double time = positionTime.getAsDouble();
        MotorInputs.update(inputs, motor, reset);
        double timeAfter = positionTime.getAsDouble();
        if (timeAfter > time) { // once: readings come 5 ms or more apart, and a read takes far less
            time = timeAfter;
            MotorInputs.update(inputs, motor, reset);
            timeAfter = positionTime.getAsDouble();
        }
        inputs.positionFresh = isNewPosition(time); // the position is at least this new
        useUp(timeAfter); // and could be this one, if they still differ
        positionTimed |= !Double.isNaN(newestPositionTime);
        inputs.positionTimed = positionTimed;
        inputs.externalEncoder = externalPosition.isPresent();
        inputs.encoderFault = externalPosition.map(external -> external.fault().isReported()).orElse(false);
        talonPosition.ifPresent(position -> position.read(inputs));
        inputs.connected = connected.getAsBoolean();
    }

    @Override
    public void setPosition(double rotations) {
        mechanism.setMechanismPositionSetpoint(Rotations.of(rotations));
    }

    @Override
    public void setVelocity(double rotationsPerSec) {
        mechanism.setMechanismVelocitySetpoint(RotationsPerSecond.of(rotationsPerSec));
    }

    @Override
    public void setVoltage(double volts) {
        mechanism.setVoltageSetpoint(Volts.of(volts));
    }

    @Override
    public void stop() {
        mechanism.setDutyCycleSetpoint(0.0);
    }

    @Override
    public void setPid(double kP, double kI, double kD) {
        motor.setFeedback(kP, kI, kD);
    }

    @Override
    public void resetPosition(double rotations) {
        confirmedResetRotations = Double.NaN;
        if (!resetBaselineTaken) {
            // Homed before the first loop: a reboot from here on must not pass as the boot itself.
            resetOccurred.getAsBoolean();
            resetBaselineTaken = true;
        }
        // YAMS also moves its simulation and a CANcoder, but does not say whether the motor took it.
        motor.setEncoderPosition(Rotations.of(rotations));
        if (writePosition.test(rotations)) {
            confirmedResetRotations = rotations;
        }
        isNewPosition(positionTime.getAsDouble()); // what is there already is not an answer to this reset
    }

    @Override
    public void periodic() {
        if (RobotBase.isSimulation()) {
            mechanism.simIterate();
        }
        mechanism.updateTelemetry();
    }
}
