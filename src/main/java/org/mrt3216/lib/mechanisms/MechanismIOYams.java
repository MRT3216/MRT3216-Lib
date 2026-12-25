// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoublePredicate;
import java.util.function.DoubleSupplier;
import org.wpilib.framework.RobotBase;
import org.wpilib.units.measure.Angle;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;

/**
 * {@link MechanismIO} backed by any YAMS mechanism (Arm, Elevator, FlyWheel, Pivot...).
 *
 * <p>The same class runs on the real robot and in simulation: YAMS simulates the motor and the
 * mechanism physics itself ({@code simIterate}). Each mechanism's {@code ...IOTalonFX} class only
 * builds the YAMS objects and passes the mechanism here.
 */
public class MechanismIOYams implements MechanismIO {
    private final SmartMechanism mechanism;
    private final SmartMotorController motor;
    private final BooleanSupplier connected;
    private final BooleanSupplier resetOccurred;
    private final DoublePredicate writePosition;
    private final DoubleSupplier positionTime;
    private final boolean continuousWrap;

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
     * @param mechanism the YAMS mechanism to drive; its motor controller is read for the logged inputs
     */
    public MechanismIOYams(SmartMechanism mechanism) {
        this(mechanism, talonFX(mechanism));
    }

    private MechanismIOYams(SmartMechanism mechanism, Optional<TalonFX> talon) {
        this(
                mechanism,
                () -> talon.map(TalonFX::isConnected).orElse(true),
                () -> talon.map(TalonFX::hasResetOccurred).orElse(false),
                // YAMS makes the TalonFX count in mechanism rotations, so they need no conversion.
                rotations -> talon.map(motor -> tookIt(motor.setPosition(rotations))).orElse(false),
                talon.map(MechanismIOYams::positionTime).orElse(() -> Double.NaN),
                talon.isPresent());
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
        this.mechanism = mechanism;
        this.motor = mechanism.getMotorController();
        this.connected = connected;
        this.resetOccurred = resetOccurred;
        this.writePosition = writePosition;
        this.positionTime = positionTime;
        this.positionTimed = positionTimed;
        this.continuousWrap = motor.getConfig().isWrappingContinuous();
    }

    /** Phoenix waits for the motor's answer; no answer in time is an error too. */
    static boolean tookIt(StatusCode answer) {
        return answer.isOK();
    }

    private static DoubleSupplier positionTime(TalonFX talon) {
        StatusSignal<Angle> position = talon.getPosition(false).clone();
        // The robot controller's own clock: the motor's could start over when the motor reboots.
        return () -> position.refresh(false).getAllTimestamps().getSystemTimestamp().getTime();
    }

    /** Takes in the time of the current position; true if it is later than every one before it. */
    private boolean sawNewPosition() {
        double time = positionTime.getAsDouble();
        if (!Double.isFinite(time)) {
            return false;
        }
        if (Double.isNaN(newestPositionTime)) {
            newestPositionTime = time; // the first one could be of any age
            return false;
        }
        if (time <= newestPositionTime) {
            return false;
        }
        newestPositionTime = time;
        return true;
    }

    private static Optional<TalonFX> talonFX(SmartMechanism mechanism) {
        return mechanism.getMotorController().getMotorController() instanceof TalonFX talon
                ? Optional.of(talon)
                : Optional.empty();
    }

    @Override
    public void updateInputs(MotorInputs inputs) {
        boolean reset = resetOccurred.getAsBoolean() && resetBaselineTaken;
        resetBaselineTaken = true;
        if (reset) {
            confirmedResetRotations = Double.NaN; // whatever it took, it has forgotten
        }
        inputs.confirmedResetRotations = confirmedResetRotations;
        // Read before the position itself, which is then at least this new.
        inputs.positionFresh = sawNewPosition();
        positionTimed |= !Double.isNaN(newestPositionTime);
        inputs.positionTimed = positionTimed;
        MotorInputs.update(inputs, motor, reset);
        inputs.connected = connected.getAsBoolean();
        inputs.continuousWrap = continuousWrap;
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
        sawNewPosition(); // what is there already is not an answer to this reset
    }

    @Override
    public void periodic() {
        if (RobotBase.isSimulation()) {
            mechanism.simIterate();
        }
        mechanism.updateTelemetry();
    }
}
