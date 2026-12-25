// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;

/** Hardware abstraction for the drivetrain gyro. Everything the drive reads comes through here. */
public interface GyroIO {
    @AutoLog
    class GyroIOInputs {
        /** Whether the gyro is reachable, debounced so one late frame does not clear it. */
        public boolean connected = false;
        /**
         * The same link before the debounce: false on every loop in which a signal is late. Logged so
         * that a wire that fails now and then can be seen; nothing decides from it.
         */
        public boolean connectedRaw = false;
        /** True for the loop in which the gyro reported a reboot: its yaw then counts from anew. */
        public boolean resetOccurred = false;
        public Rotation2d yawPosition = Rotation2d.ZERO;
        public double yawVelocityRadPerSec = 0.0;
        /**
         * False when the yaw velocity above is stale, even if still {@link #connected}. Defaults to
         * true so logs from before this field replay as they were recorded.
         */
        public boolean yawVelocityValid = true;
        /** True when the pitch, roll and acceleration readings below are fresh and valid. */
        public boolean diagnosticsConnected = false;
        /** Pitch (nose up positive) and roll, sampled at a low rate, for the mount check. */
        public Rotation2d pitchPosition = Rotation2d.ZERO;
        public Rotation2d rollPosition = Rotation2d.ZERO;
        /** Robot-frame acceleration (X forward, Y left), m/s^2, sampled at a low rate. */
        public double accelXMetersPerSecSq = 0.0;
        public double accelYMetersPerSecSq = 0.0;
        /** Yaw samples for odometry: empty when the yaw is stale, even if still {@link #connected}. */
        public double[] odometryYawTimestamps = new double[] {};
        public Rotation2d[] odometryYawPositions = new Rotation2d[] {};
        /**
         * For each yaw sample, whether the gyro sent it after its last dropout and its last reported
         * reboot. One that it sent before can still be queued after, and says nothing about now. Empty
         * in logs from before this field, and from a gyro that cannot tell: then all of them count.
         */
        public boolean[] odometryYawIsNew = new boolean[] {};
        /** True when the collision readings below are fresh and valid. */
        public boolean collisionSignalsValid = false;
        /** Acceleration in g, robot frame (X forward, Y left, Z up), gravity included. */
        public double accelXG = 0.0;
        public double accelYG = 0.0;
        public double accelZG = 0.0;
        /** Gravity direction in g, robot frame, from the gyro's attitude. */
        public double gravityXG = 0.0;
        public double gravityYG = 0.0;
        public double gravityZG = 1.0;
    }

    /** Updates the set of loggable inputs. */
    default void updateInputs(GyroIOInputs inputs) {}
}
