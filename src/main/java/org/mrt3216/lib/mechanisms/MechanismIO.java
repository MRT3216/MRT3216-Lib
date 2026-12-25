// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

/**
 * Hardware layer for one single-motor mechanism (arm, elevator, roller, flywheel...).
 *
 * <p>This is the AdvantageKit replay boundary. The subsystem reads the hardware only through
 * {@link #updateInputs}, logs those inputs, and makes every decision from them. In replay the
 * subsystem gets the empty implementation ({@code new MechanismIO() {}}), so no motor is created
 * and every input comes from the log.
 *
 * <p>Units are the mechanism's, after gearing: rotations of the arm joint, the elevator drum or the
 * roller. Each subsystem converts to degrees or meters itself.
 *
 * <p>Implementations: {@link MechanismIOYams} (real and YAMS-simulated hardware), {@link
 * MechanismIOSim} (plain WPILib physics, no vendor library), and the empty {@code new MechanismIO()
 * {}} for replay. See {@code docs/how-to-add-a-mechanism.md}.
 */
public interface MechanismIO {
    /** Reads the hardware into {@code inputs}. Called once per loop, before processInputs. */
    default void updateInputs(MotorInputs inputs) {}

    /** Closed-loop position control (with the configured motion profile), mechanism rotations. */
    default void setPosition(double rotations) {}

    /** Closed-loop velocity control, mechanism rotations per second. */
    default void setVelocity(double rotationsPerSec) {}

    /** Open-loop voltage. */
    default void setVoltage(double volts) {}

    /** Stops the motor (zero output; brake or coast as configured). */
    default void stop() {}

    /** Replaces the closed-loop PID gains, for live tuning. */
    default void setPid(double kP, double kI, double kD) {}

    /**
     * Tells the motor controller where the mechanism is, for example after homing. It may fail, so an
     * IO that does this also fills {@link MotorInputs#confirmedResetRotations} and {@link
     * MotorInputs#positionFresh}: {@link BenchMechanism#setHome} trusts nothing else, and a mechanism
     * whose IO leaves them out stays locked after {@code setHome}.
     */
    default void resetPosition(double rotations) {}

    /** Called at the end of the subsystem's periodic: telemetry, and the physics sim in simulation. */
    default void periodic() {}
}
