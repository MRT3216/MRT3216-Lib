// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;

/** Hardware abstraction for one swerve module (drive motor, turn motor, absolute encoder). */
public interface ModuleIO {
    @AutoLog
    class ModuleIOInputs {
        public boolean driveConnected = false;
        public double drivePositionRad = 0.0;
        public double driveVelocityRadPerSec = 0.0;
        public double driveAppliedVolts = 0.0;
        /** Stator (motor winding) current, amps. */
        public double driveCurrentAmps = 0.0;
        /** Current drawn from the battery side, amps. This is what the battery and breaker see. */
        public double driveSupplyCurrentAmps = 0.0;
        public double driveTemperatureCelsius = 0.0;
        /** Device fault bit field as the motor controller reports it; 0 means no active fault. */
        public int driveFaultField = 0;
        /** True for the loop in which the drive motor reported a reboot. */
        public boolean driveResetOccurred = false;
        /**
         * True when the drive motor uses Phoenix Pro (FOC) and says that it has no license. False when it
         * has one, has not answered yet, or the IO cannot tell.
         */
        public boolean driveProLicenseMissing = false;

        public boolean turnConnected = false;
        public boolean turnEncoderConnected = false;
        public Rotation2d turnAbsolutePosition = Rotation2d.ZERO;
        public Rotation2d turnPosition = Rotation2d.ZERO;
        public double turnVelocityRadPerSec = 0.0;
        public double turnAppliedVolts = 0.0;
        /** Stator (motor winding) current, amps. */
        public double turnCurrentAmps = 0.0;
        /** Current drawn from the battery side, amps. */
        public double turnSupplyCurrentAmps = 0.0;
        public double turnTemperatureCelsius = 0.0;
        /** Device fault bit field as the motor controller reports it; 0 means no active fault. */
        public int turnFaultField = 0;
        /** True for the loop in which the turn motor reported a reboot. */
        public boolean turnResetOccurred = false;
        /** The same as {@link #driveProLicenseMissing}, for the turn motor (FOC and fused CANcoder). */
        public boolean turnProLicenseMissing = false;

        /**
         * For each odometry sample, whether both motors' positions were arriving when it was taken,
         * with no debounce. {@link OdometryGuard} leaves the module out of the samples that are
         * false. A sample with no entry counts as good: an IO that cannot tell, or a log from before
         * this field existed.
         */
        public boolean[] odometryValid = new boolean[] {};

        /**
         * For each sample that is not valid, whether a motor was only late: no position came in time,
         * and the last true one is still recent. {@link OdometryGuard} then waits for the next one if
         * the other modules can't stand in. False where there is no entry.
         */
        public boolean[] odometryLate = new boolean[] {};

        /**
         * For each sample, whether a new position message of the drive motor came since the sample
         * before. A motor at rest sends the same position again and again, so only this tells a wheel
         * that stopped from a bus that paused. True where there is no entry.
         */
        public boolean[] odometryDriveIsNew = new boolean[] {};

        /** The same for the turn motor. */
        public boolean[] odometryTurnIsNew = new boolean[] {};

        public double[] odometryTimestamps = new double[] {};
        public double[] odometryDrivePositionsRad = new double[] {};
        public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
    }

    /** Updates the set of loggable inputs. */
    default void updateInputs(ModuleIOInputs inputs) {}

    /** Run the drive motor at the specified open loop value (volts or amps, per the constants). */
    default void setDriveOpenLoop(double output) {}

    /** Run the turn motor at the specified open loop value (volts or amps, per the constants). */
    default void setTurnOpenLoop(double output) {}

    /**
     * Let the wheel roll freely. An output of zero is not the same: the motor brakes at zero. An IO
     * without this falls back to zero output.
     */
    default void coastDrive() {
        setDriveOpenLoop(0.0);
    }

    /** Run the drive motor at the specified velocity. */
    default void setDriveVelocity(double velocityRadPerSec) {}

    /** Run the turn motor to the specified rotation. */
    default void setTurnPosition(Rotation2d rotation) {}
}
