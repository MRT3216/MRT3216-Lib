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

    /** A yaw frame up to this one is from before the last dropout or reboot, seconds. */
    private double oldUntilFrameSecs = Double.NEGATIVE_INFINITY;

    /**
     * Fills {@code connected}, {@code connectedRaw}, {@code yawVelocityValid} and the odometry yaw
     * samples, and empties the queues.
     *
     * @param inputs the inputs to fill, with this loop's {@code resetOccurred} already set
     * @param allOk whether every connection signal (yaw and yaw velocity) refreshed this loop
     * @param yawOk whether the yaw signal itself is still arriving
     * @param yawVelocityOk whether the yaw velocity signal itself is still arriving
     * @param timestamps queued sample times, seconds
     * @param yawDegrees queued yaw samples, degrees
     * @param frameTimes for each of those samples, when its yaw frame arrived, seconds
     * @param newestFrameTime when the newest yaw frame arrived, on the same clock, read after the
     *     reboot report
     */
    void update(
            GyroIOInputs inputs,
            boolean allOk,
            boolean yawOk,
            boolean yawVelocityOk,
            Queue<Double> timestamps,
            Queue<Double> yawDegrees,
            Queue<Double> frameTimes,
            double newestFrameTime) {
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
            frameTimes.clear();
        }
        // The thread can read a yaw and queue it only after this loop, or several times before the next
        // frame. So whether a sample is from before is told by its frame, not by the loop it comes in.
        if (!yawOk || inputs.resetOccurred) {
            // Never back: a read that fails must not make old samples new.
            oldUntilFrameSecs = Math.max(oldUntilFrameSecs, newestFrameTime);
        }
        inputs.odometryYawTimestamps =
                timestamps.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryYawPositions =
                yawDegrees.stream()
                        .map((Double value) -> Rotation2d.fromDegrees(value))
                        .toArray(Rotation2d[]::new);
        inputs.odometryYawIsNew = new boolean[frameTimes.size()];
        for (int i = 0; i < inputs.odometryYawIsNew.length; i++) {
            inputs.odometryYawIsNew[i] = frameTimes.remove() > oldUntilFrameSecs;
        }
        timestamps.clear();
        yawDegrees.clear();
    }
}
