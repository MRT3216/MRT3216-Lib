// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import java.util.Queue;
import org.mrt3216.lib.drive.GyroIO.GyroIOInputs;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Turns the Pigeon's per-loop signal status and queued yaw samples into gyro inputs. Apart from
 * {@link GyroIOPigeon2} so it can be tested without a Pigeon.
 */
final class GyroStatusFilter {
    /** One late frame is not a disconnect: the same falling debounce the modules use. */
    private final Debouncer connectedDebounce =
            new Debouncer(0.5, Debouncer.DebounceType.FALLING);

    /**
     * Fills {@code connected}, {@code connectedRaw}, {@code yawVelocityValid} and the odometry yaw
     * samples, and empties both queues.
     *
     * @param inputs the inputs to fill
     * @param allOk whether every connection signal (yaw and yaw velocity) refreshed this loop
     * @param yawOk whether the yaw signal itself refreshed this loop
     * @param yawVelocityOk whether the yaw velocity signal itself refreshed this loop
     * @param timestamps queued sample times, seconds
     * @param yawDegrees queued yaw samples, degrees
     */
    void update(
            GyroIOInputs inputs,
            boolean allOk,
            boolean yawOk,
            boolean yawVelocityOk,
            Queue<Double> timestamps,
            Queue<Double> yawDegrees) {
        inputs.connected = connectedDebounce.calculate(allOk);
        inputs.connectedRaw = allOk;
        // Not debounced: vision rejects frames taken in a fast turn, so it must not see an old low
        // rate.
        inputs.yawVelocityValid = yawVelocityOk;
        // Not debounced: the odometry thread keeps queueing the last yaw it saw after the Pigeon goes
        // silent. Dropping those samples at once lets the drive integrate heading from the wheels
        // instead of freezing it until the debounce ends.
        if (!yawOk) {
            timestamps.clear();
            yawDegrees.clear();
        }
        inputs.odometryYawTimestamps =
                timestamps.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryYawPositions =
                yawDegrees.stream()
                        .map((Double value) -> Rotation2d.fromDegrees(value))
                        .toArray(Rotation2d[]::new);
        timestamps.clear();
        yawDegrees.clear();
    }
}
