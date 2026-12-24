// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.wpilib.math.geometry.Rotation2d;

/** {@link VisionIOLimelight#parseSample}: botpose arrays from NetworkTables into observations. */
class LimelightParseTest {
    private static final double EPS = 1e-9;

    /** Header: x, y, z, roll, pitch, yaw, latencyMs, tagSpan, tagCount(LL's own), avgDist, avgArea. */
    private static double[] header(double latencyMs) {
        return new double[] {1.0, 2.0, 0.5, 0.0, 0.0, 90.0, latencyMs, 0.0, 0.0, 3.5, 0.1};
    }

    /** One raw fiducial block: 7 values, tag ID first. */
    private static double[] tag(int id) {
        return new double[] {id, 0, 0, 0, 0, 0, 0};
    }

    private static double[] concat(double[]... parts) {
        int n = 0;
        for (double[] p : parts) {
            n += p.length;
        }
        double[] out = new double[n];
        int i = 0;
        for (double[] p : parts) {
            System.arraycopy(p, 0, out, i, p.length);
            i += p.length;
        }
        return out;
    }

    @Test
    void twoTagArrayGivesOnePoseTwoTagsAndTheCaptureTime() {
        List<RobotPoseObservation> poses = new ArrayList<>();
        List<Integer> tagIds = new ArrayList<>();
        long publishNanos = 2_000_000_000L; // 2 s
        VisionIOLimelight.parseSample(
                concat(header(20.0), tag(7), tag(12)),
                publishNanos,
                RobotPoseType.MEGATAG_1,
                poses,
                tagIds);

        assertEquals(1, poses.size());
        RobotPoseObservation pose = poses.get(0);
        // Publish time minus the 20 ms pipeline latency
        assertEquals(2.0 - 0.020, pose.timestamp(), EPS);
        assertEquals(2, pose.tagCount());
        assertEquals(List.of(7, 12), tagIds);
        assertEquals(0, pose.firstTagIndex());
        assertEquals(3.5, pose.averageTagDistance(), EPS);
        assertEquals(RobotPoseType.MEGATAG_1, pose.type());
        // The Limelight sent (1, 2) facing 90 degrees; its X and Y point the opposite way to WPILib's.
        assertEquals(-1.0, pose.robotPose().getX(), EPS);
        assertEquals(-2.0, pose.robotPose().getY(), EPS);
        assertEquals(0.5, pose.robotPose().getZ(), EPS);
        assertEquals(-Math.PI / 2, pose.robotPose().getRotation().getZ(), EPS);
    }

    @Test
    void zeroTagArrayStillReportsThePose() {
        List<RobotPoseObservation> poses = new ArrayList<>();
        List<Integer> tagIds = new ArrayList<>();
        VisionIOLimelight.parseSample(
                header(5.0), 1_000_000_000L, RobotPoseType.MEGATAG_2, poses, tagIds);

        assertEquals(1, poses.size());
        assertEquals(0, poses.get(0).tagCount());
        assertEquals(1.0 - 0.005, poses.get(0).timestamp(), EPS);
        assertEquals(List.of(), tagIds);
    }

    @Test
    void aShortArrayIsDropped() {
        List<RobotPoseObservation> poses = new ArrayList<>();
        List<Integer> tagIds = new ArrayList<>();
        VisionIOLimelight.parseSample(
                new double[] {1.0, 2.0, 3.0}, 0L, RobotPoseType.MEGATAG_1, poses, tagIds);
        assertEquals(0, poses.size());
        assertEquals(0, tagIds.size());
    }

    @Test
    void firstTagIndexContinuesAcrossSamples() {
        List<RobotPoseObservation> poses = new ArrayList<>();
        List<Integer> tagIds = new ArrayList<>();
        VisionIOLimelight.parseSample(
                concat(header(0.0), tag(3)), 0L, RobotPoseType.MEGATAG_1, poses, tagIds);
        VisionIOLimelight.parseSample(
                concat(header(0.0), tag(4), tag(5)), 0L, RobotPoseType.MEGATAG_1, poses, tagIds);
        assertEquals(0, poses.get(0).firstTagIndex());
        assertEquals(1, poses.get(1).firstTagIndex());
        assertEquals(List.of(3, 4, 5), tagIds);
    }

    @Test
    void headingIsSentInTheLimelightsFieldFrame() {
        // Away from the blue drivers is 180 degrees in WPILib 2027 and 0 on the Limelight.
        double[] sent = VisionIOLimelight.limelightOrientation(Rotation2d.PI, Math.PI);
        assertEquals(6, sent.length);
        assertEquals(0.0, sent[0], 1e-6);
        assertEquals(180.0, sent[1], 1e-6); // a turn rate is the same in both frames
        assertEquals(-60.0, VisionIOLimelight.limelightOrientation(Rotation2d.fromDegrees(120), 0.0)[0], 1e-6);
    }
}
