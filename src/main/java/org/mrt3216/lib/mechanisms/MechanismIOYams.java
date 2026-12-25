// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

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
import org.mrt3216.lib.util.OneShotTalonFX;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.util.Alert;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;

/**
 * {@link MechanismIO} backed by any YAMS mechanism (Arm, Elevator, FlyWheel, Pivot...).
 *
 * <p>The same class runs on the real robot and in simulation: YAMS simulates the motor and the
 * mechanism physics itself ({@code simIterate}). Each mechanism's {@code ...IOTalonFX} class only
 * builds the YAMS objects and passes the mechanism here.
 *
 * <p>A TalonFX that is set up to use Phoenix Pro but has no license raises an alert from here, not from
 * the subsystem, so every robot's mechanisms have it. The logged inputs say the same.
 *
 * <p>Give YAMS an {@link OneShotTalonFX}, not a plain TalonFX, so the motor can't get stuck on an old
 * command after a restart. {@link #updateInputs} keeps it alive.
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

    /** Where a TalonFX says the mechanism is; empty for any other motor, or if its time is supplied. */
    private final Optional<TalonPosition> talonPosition;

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
     * <p>With an encoder outside the motor it refuses to go to a position and to take a home position:
     * see {@link #usesExternalEncoder}.
     *
     * @param mechanism the YAMS mechanism to drive; its motor controller is read for the logged inputs
     */
    public MechanismIOYams(SmartMechanism mechanism) {
        this(mechanism, talonFX(mechanism));
    }

    private MechanismIOYams(SmartMechanism mechanism, Optional<TalonFX> talon) {
        this(mechanism, talon, talon.map(TalonPosition::new));
    }

    private MechanismIOYams(
            SmartMechanism mechanism, Optional<TalonFX> talon, Optional<TalonPosition> talonPosition) {
        this(
                mechanism,
                () -> talon.map(TalonFX::isConnected).orElse(true),
                () -> talon.map(TalonFX::hasResetOccurred).orElse(false),
                // YAMS makes the TalonFX count in mechanism rotations, so they need no conversion.
                rotations -> talon.map(motor -> tookIt(motor.setPosition(rotations))).orElse(false),
                () -> talonPosition.map(TalonPosition::time).orElse(Double.NaN),
                talon.isPresent(),
                talonPosition);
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
        this(mechanism, connected, resetOccurred, writePosition, positionTime, false);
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
                Optional.empty());
    }

    private MechanismIOYams(
            SmartMechanism mechanism,
            BooleanSupplier connected,
            BooleanSupplier resetOccurred,
            DoublePredicate writePosition,
            DoubleSupplier positionTime,
            boolean positionTimed,
            Optional<TalonPosition> talonPosition) {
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
    }

    /** Phoenix waits for the motor's answer; no answer in time is an error too. */
    static boolean tookIt(StatusCode answer) {
        return answer.isOK();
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
            // The robot controller's own clock: the motor's could start over when the motor reboots.
            return position.refresh(false).getAllTimestamps().getSystemTimestamp().getTime();
        }

        /** The position whose time was read last, and the newest speed. */
        void read(MotorInputs inputs) {
            inputs.positionRotations = position.getValueAsDouble();
            inputs.velocityRotationsPerSec = velocity.refresh(false).getValueAsDouble();
        }
    }

    /** Takes in when a position arrived; true if it is later than every one before it. */
    private boolean isNewPosition(double time) {
        if (!Double.isFinite(time)) {
            return false;
        }
        if (Double.isNaN(newestPositionTime)) {
            newestPositionTime = time; // the first one could be of any age
            return false;
        }
        boolean later = time > newestPositionTime;
        useUp(time);
        return later;
    }

    /** No position that arrived up to this time counts as new later. */
    private void useUp(double time) {
        if (Double.isFinite(time) && time > newestPositionTime) { // not before the first one
            newestPositionTime = time;
        }
    }

    /**
     * Whether the position is that of an encoder outside the motor (CANcoder, CANdi or any other).
     *
     * <p>Then this class starts no move to a position and takes no home position. Such an encoder can
     * fail and go on sending its last position, and only the motor can tell. How long a real motor needs
     * to report it was never measured, so nobody can say which position is current: a move could end, or
     * a homing be confirmed, where the mechanism is not. There is no setting for this on purpose. To
     * allow these moves, measure that time on the bench first, then change the code
     * (docs/how-to-add-a-mechanism.md).
     */
    static boolean usesExternalEncoder(SmartMotorController motor) {
        var config = motor.getConfig();
        // YAMS asks for exactly this. Else it sets the motor to its own sensor, whatever Phoenix
        // configuration the robot gave it.
        return config.getUseExternalFeedback() && config.getExternalEncoder().isPresent();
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
        if (talon.orElse(null) instanceof OneShotTalonFX oneShot) {
            oneShot.keepAlive();
        }
        inputs.proLicenseMissing = license.map(ProLicense::isMissing).orElse(false) && usesPro(motor);
        talon.ifPresent(device -> licenseAlert(device).set(inputs.proLicenseMissing));
        boolean reset = resetOccurred.getAsBoolean() && resetBaselineTaken;
        resetBaselineTaken = true;
        if (reset) {
            confirmedResetRotations = Double.NaN; // whatever it took, it has forgotten
        }
        inputs.confirmedResetRotations = confirmedResetRotations;
        readPosition(inputs, reset);
        inputs.connected = connected.getAsBoolean();
        inputs.externalEncoder = usesExternalEncoder(motor);
        if (inputs.externalEncoder) {
            // Nobody knows how old it is, and that must stop a mechanism that waits for a new one.
            inputs.positionFresh = false;
            inputs.positionTimed = true;
        }
    }

    private void readPosition(MotorInputs inputs, boolean reset) {
        if (talonPosition.isPresent()) {
            MotorInputs.update(inputs, motor, reset);
            inputs.positionFresh = isNewPosition(talonPosition.get().time());
            inputs.positionTimed = positionTimed;
            talonPosition.get().read(inputs);
            return;
        }
        // YAMS reads the position for itself. If the time is the same before and after that, it is the
        // time of that very position. If not, another one arrived in between and everything is read
        // again: throwing it away could go on for as long as the readings keep step with the loop.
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
    }

    @Override
    public void setPosition(double rotations) {
        if (usesExternalEncoder(motor)) {
            stop(); // refused, and what it did before must not go on
            return;
        }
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
        if (usesExternalEncoder(motor)) {
            return; // refused: never confirmed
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
