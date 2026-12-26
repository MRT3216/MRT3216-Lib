// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import java.util.Queue;
import java.util.function.BooleanSupplier;
import org.mrt3216.lib.mechanisms.MotorResetMonitor;
import org.mrt3216.lib.util.PhoenixUtil;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

/** Gyro IO for a CTRE Pigeon 2, sampled at odometry rate by {@link PhoenixOdometryThread}. */
public class GyroIOPigeon2 implements GyroIO {
    private static final double STANDARD_GRAVITY = 9.80665;

    /** A yaw rate older than this is not used. Frames come every 20 ms, so one may be lost. */
    static final double MAX_YAW_RATE_AGE_SECS = 0.06;

    private final Pigeon2 pigeon;
    private final StatusSignal<Angle> yaw;
    private final StatusSignal<AngularVelocity> yawVelocity;
    private final StatusSignal<Angle> pitch;
    private final StatusSignal<Angle> roll;
    private final StatusSignal<LinearAcceleration> accelX;
    private final StatusSignal<LinearAcceleration> accelY;
    private final StatusSignal<Double> gravityX;
    private final StatusSignal<Double> gravityY;
    private final StatusSignal<LinearAcceleration> collisionAccelX;
    private final StatusSignal<LinearAcceleration> collisionAccelY;
    private final StatusSignal<LinearAcceleration> collisionAccelZ;
    private final StatusSignal<Double> collisionGravityX;
    private final StatusSignal<Double> collisionGravityY;
    private final StatusSignal<Double> collisionGravityZ;
    private final Queue<Double> yawPositionQueue;
    private final Queue<Double> yawTimestampQueue;
    private final Queue<Double> yawFrameTimeQueue;
    private final GyroStatusFilter statusFilter = new GyroStatusFilter();
    private final double odometryFrequencyHz;

    // Reset detection: re-sends the status rates once after a reboot, while disabled
    private final BooleanSupplier resetOccurred;
    private final MotorResetMonitor resetWatch = new MotorResetMonitor();
    private boolean resetBaselineTaken = false;

    /**
     * Configures the Pigeon 2, zeroes its yaw and registers its yaw signal with the odometry thread.
     *
     * @param config the drivetrain description: Pigeon CAN ID, CAN bus, optional Pigeon configs and
     *     odometry frequency
     */
    public GyroIOPigeon2(SwerveConfig config) {
        this(
                config,
                new Pigeon2(config.pigeonId(), config.canBus()),
                PhoenixOdometryThread.getInstance());
    }

    /** For tests: reads the given Pigeon, and takes its yaw samples from the given thread. */
    GyroIOPigeon2(SwerveConfig config, Pigeon2 pigeon, PhoenixOdometryThread odometryThread) {
        this(config, pigeon, odometryThread, pigeon::hasResetOccurred);
    }

    /**
     * For tests: a simulated Pigeon never reboots, so this also takes the answer to that question.
     *
     * @param resetOccurred whether the Pigeon rebooted since the last call
     */
    GyroIOPigeon2(
            SwerveConfig config,
            Pigeon2 pigeon,
            PhoenixOdometryThread odometryThread,
            BooleanSupplier resetOccurred) {
        this.pigeon = pigeon;
        this.resetOccurred = resetOccurred;
        yaw = pigeon.getYaw();
        yawVelocity = pigeon.getAngularVelocityZWorld();
        pitch = pigeon.getPitch();
        roll = pigeon.getRoll();
        accelX = pigeon.getAccelerationX();
        accelY = pigeon.getAccelerationY();
        gravityX = pigeon.getGravityVectorX();
        gravityY = pigeon.getGravityVectorY();
        collisionAccelX = pigeon.getAccelerationX();
        collisionAccelY = pigeon.getAccelerationY();
        collisionAccelZ = pigeon.getAccelerationZ();
        collisionGravityX = pigeon.getGravityVectorX();
        collisionGravityY = pigeon.getGravityVectorY();
        collisionGravityZ = pigeon.getGravityVectorZ();

        // None given: leave what the Pigeon has. Defaults would wipe the mount calibration that Tuner X
        // stored in it.
        Pigeon2Configuration pigeonConfig = config.pigeonConfigs();
        if (pigeonConfig != null) {
            PhoenixUtil.tryUntilOk(
                    "Pigeon CAN " + config.pigeonId() + ": config",
                    5,
                    () -> pigeon.getConfigurator().apply(pigeonConfig, 0.25));
        }
        PhoenixUtil.tryUntilOk(
                "Pigeon CAN " + config.pigeonId() + ": yaw reset",
                5,
                () -> pigeon.getConfigurator().setYaw(0.0, 0.25));

        odometryThread.configure(config.odometryFrequencyHz(), config.canFd());
        odometryFrequencyHz = config.odometryFrequencyHz();
        applyStatusRates();
        yawTimestampQueue = odometryThread.makeTimestampQueue();
        StatusSignal<Angle> odometryYaw = yaw.clone();
        yawPositionQueue = odometryThread.registerSignal(odometryYaw);
        yawFrameTimeQueue = odometryThread.makeFrameTimeQueue(odometryYaw);
    }

    /**
     * Sends the status-signal rates. A rebooted Pigeon goes back to default rates, so this runs again
     * after a reset. It blocks on CAN replies: call it only while disabled (or in the constructor).
     */
    private void applyStatusRates() {
        yaw.setUpdateFrequency(odometryFrequencyHz);
        yawVelocity.setUpdateFrequency(50.0);
        // 50 Hz: the collision detector needs a fresh acceleration every loop for its jerk, and
        // the same Pigeon signals feed the mount check (the last frequency set wins).
        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0, pitch, roll, accelX, accelY, gravityX, gravityY);
        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0,
                collisionAccelX,
                collisionAccelY,
                collisionAccelZ,
                collisionGravityX,
                collisionGravityY,
                collisionGravityZ);
        pigeon.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        // The first call only sets the baseline: boot itself is not a reboot.
        inputs.resetOccurred = resetOccurred.getAsBoolean() && resetBaselineTaken;
        resetBaselineTaken = true;
        resetWatch.update(inputs.resetOccurred);
        if (resetWatch.takeReapplyRequest(RobotState.isDisabled())) {
            applyStatusRates();
        }

        boolean allOk = BaseStatusSignal.refreshAll(yaw, yawVelocity).isOK();
        // Each signal is judged on its own: a late yawVelocity frame does not spoil the yaw samples.
        // Judged by age too, because the status stays OK for a while after the Pigeon goes silent.
        statusFilter.update(
                inputs,
                allOk,
                PhoenixOdometryThread.isArriving(yaw),
                PhoenixOdometryThread.isArriving(yawVelocity, MAX_YAW_RATE_AGE_SECS),
                yawTimestampQueue,
                yawPositionQueue,
                yawFrameTimeQueue,
                PhoenixOdometryThread.frameTime(yaw));
        inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        inputs.yawVelocityRadPerSec = UnitConversions.degreesToRadians(yawVelocity.getValueAsDouble());
        // Mount-check signals: their status does not decide whether the gyro is connected.
        inputs.diagnosticsConnected =
                BaseStatusSignal.refreshAll(pitch, roll, accelX, accelY, gravityX, gravityY)
                        .isOK();
        inputs.pitchPosition = Rotation2d.fromDegrees(pitch.getValueAsDouble());
        inputs.rollPosition = Rotation2d.fromDegrees(roll.getValueAsDouble());
        // The Pigeon reports acceleration in g and includes gravity; its gravity vector (in g) is
        // subtracted so a tilted, stationary robot reads no horizontal acceleration.
        inputs.accelXMetersPerSecSq =
                (accelX.getValueAsDouble() - gravityX.getValueAsDouble()) * STANDARD_GRAVITY;
        inputs.accelYMetersPerSecSq =
                (accelY.getValueAsDouble() - gravityY.getValueAsDouble()) * STANDARD_GRAVITY;
        // Collision signals: their status does not decide whether the gyro is connected.
        inputs.collisionSignalsValid =
                BaseStatusSignal.refreshAll(
                                collisionAccelX,
                                collisionAccelY,
                                collisionAccelZ,
                                collisionGravityX,
                                collisionGravityY,
                                collisionGravityZ)
                        .isOK();
        inputs.accelXG = collisionAccelX.getValueAsDouble();
        inputs.accelYG = collisionAccelY.getValueAsDouble();
        inputs.accelZG = collisionAccelZ.getValueAsDouble();
        inputs.gravityXG = collisionGravityX.getValueAsDouble();
        inputs.gravityYG = collisionGravityY.getValueAsDouble();
        inputs.gravityZG = collisionGravityZ.getValueAsDouble();
    }
}
