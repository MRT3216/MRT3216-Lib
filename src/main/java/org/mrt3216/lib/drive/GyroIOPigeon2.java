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
import org.mrt3216.lib.util.PhoenixUtil;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

/** Gyro IO for a CTRE Pigeon 2, sampled at odometry rate by {@link PhoenixOdometryThread}. */
public class GyroIOPigeon2 implements GyroIO {
    private final Pigeon2 pigeon;
    private final StatusSignal<Angle> yaw;
    private final StatusSignal<AngularVelocity> yawVelocity;
    private final StatusSignal<LinearAcceleration> collisionAccelX;
    private final StatusSignal<LinearAcceleration> collisionAccelY;
    private final StatusSignal<LinearAcceleration> collisionAccelZ;
    private final StatusSignal<Double> collisionGravityX;
    private final StatusSignal<Double> collisionGravityY;
    private final StatusSignal<Double> collisionGravityZ;
    private final Queue<Double> yawPositionQueue;
    private final Queue<Double> yawTimestampQueue;

    public GyroIOPigeon2(SwerveConfig config) {
        pigeon = new Pigeon2(config.pigeonId(), config.canBus());
        yaw = pigeon.getYaw();
        yawVelocity = pigeon.getAngularVelocityZWorld();
        collisionAccelX = pigeon.getAccelerationX();
        collisionAccelY = pigeon.getAccelerationY();
        collisionAccelZ = pigeon.getAccelerationZ();
        collisionGravityX = pigeon.getGravityVectorX();
        collisionGravityY = pigeon.getGravityVectorY();
        collisionGravityZ = pigeon.getGravityVectorZ();

        Pigeon2Configuration pigeonConfig =
                config.pigeonConfigs() != null ? config.pigeonConfigs() : new Pigeon2Configuration();
        PhoenixUtil.tryUntilOk(
                "Pigeon CAN " + config.pigeonId() + ": config",
                5,
                () -> pigeon.getConfigurator().apply(pigeonConfig, 0.25));
        PhoenixUtil.tryUntilOk(
                "Pigeon CAN " + config.pigeonId() + ": yaw reset",
                5,
                () -> pigeon.getConfigurator().setYaw(0.0, 0.25));

        PhoenixOdometryThread odometryThread = PhoenixOdometryThread.getInstance();
        odometryThread.configure(config.odometryFrequencyHz(), config.canFd());
        yaw.setUpdateFrequency(config.odometryFrequencyHz());
        yawVelocity.setUpdateFrequency(50.0);
        // 50 Hz matches the robot loop, so each loop sees a fresh reading for the jerk.
        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0,
                collisionAccelX,
                collisionAccelY,
                collisionAccelZ,
                collisionGravityX,
                collisionGravityY,
                collisionGravityZ);
        pigeon.optimizeBusUtilization();
        yawTimestampQueue = odometryThread.makeTimestampQueue();
        yawPositionQueue = odometryThread.registerSignal(yaw.clone());
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity).isOK();
        inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());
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

        inputs.odometryYawTimestamps =
                yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryYawPositions =
                yawPositionQueue.stream()
                        .map((Double value) -> Rotation2d.fromDegrees(value))
                        .toArray(Rotation2d[]::new);
        yawTimestampQueue.clear();
        yawPositionQueue.clear();
    }
}
