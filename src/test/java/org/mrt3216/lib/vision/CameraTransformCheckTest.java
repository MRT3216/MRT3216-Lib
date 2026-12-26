// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

class CameraTransformCheckTest {
    private static final Pose3d TAG = new Pose3d(8.0, 4.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI));
    private static final Pose3d ROBOT = new Pose3d(6.0, 3.8, 0.0, new Rotation3d(0.0, 0.0, 0.2));
    private static final Transform3d MOUNT =
            new Transform3d(
                    new Translation3d(0.25, -0.1, 0.3),
                    new Rotation3d(0.0, Math.toRadians(-15.0), Math.toRadians(10.0)));

    @Test
    void solvesTheMountFromAKnownPose() {
        Pose3d camera = ROBOT.transformBy(MOUNT);
        Transform3d cameraToTarget = new Transform3d(camera, TAG);

        Transform3d solved = CameraTransformCheck.solveRobotToCamera(ROBOT, TAG, cameraToTarget);

        assertEquals(0.0, CameraTransformCheck.translationError(solved, MOUNT), 1e-9);
        assertEquals(0.0, CameraTransformCheck.rotationError(solved, MOUNT), 1e-9);
    }

    /**
     * The same rotation can be written as q or -q, and a camera may send either. A perfect mount
     * must read 0 degrees both ways, not 360.
     */
    @Test
    void aPerfectMountReadsZeroHoweverTheCameraWritesTheRotation() {
        Transform3d cameraToTarget = new Transform3d(ROBOT.transformBy(MOUNT), TAG);
        Quaternion q = cameraToTarget.getRotation().getQuaternion();
        Quaternion negated = new Quaternion(-q.getW(), -q.getX(), -q.getY(), -q.getZ());
        Transform3d sameView =
                new Transform3d(cameraToTarget.getTranslation(), new Rotation3d(negated));

        Transform3d solved = CameraTransformCheck.solveRobotToCamera(ROBOT, TAG, sameView);

        assertEquals(0.0, CameraTransformCheck.rotationError(solved, MOUNT), 1e-6);
    }

    @Test
    void aTwoDegreeMountErrorReadsTwoDegreesEitherWay() {
        for (double errorDeg : new double[] {-2.0, 2.0}) {
            Transform3d solved =
                    new Transform3d(
                            MOUNT.getTranslation(),
                            MOUNT.getRotation().rotateBy(new Rotation3d(0.0, 0.0, Math.toRadians(errorDeg))));
            assertEquals(2.0, Math.toDegrees(CameraTransformCheck.rotationError(solved, MOUNT)), 1e-6);
        }
    }

    @Test
    void averagesNoisySamples() {
        Transform3d a =
                new Transform3d(new Translation3d(2.0, 0.1, 0.2), new Rotation3d(0.0, 0.0, 0.01));
        Transform3d b =
                new Transform3d(new Translation3d(2.2, -0.1, 0.2), new Rotation3d(0.0, 0.0, -0.01));
        Transform3d mean = CameraTransformCheck.average(List.of(a, b));
        assertEquals(2.1, mean.getX(), 1e-9);
        assertEquals(0.0, mean.getY(), 1e-9);
        assertEquals(0.0, mean.getRotation().getZ(), 1e-9);
    }

    /** Around a tag that is not square to the camera, so the order of the turns matters. */
    @Test
    void theAverageLiesBetweenTheSamplesWhateverWayTheTagFaces() {
        Rotation3d middle = new Rotation3d(0.4, -0.3, 2.5);
        Rotation3d wobble = new Rotation3d(0.0, 0.1, 0.0);
        Rotation3d back = new Rotation3d(0.0, -0.1, 0.0);
        Transform3d a = new Transform3d(Translation3d.ZERO, middle.rotateBy(wobble));
        Transform3d b = new Transform3d(Translation3d.ZERO, middle.rotateBy(back));
        Transform3d mean = CameraTransformCheck.average(List.of(a, b));
        assertEquals(
                0.0,
                CameraTransformCheck.rotationError(mean, new Transform3d(Translation3d.ZERO, middle)),
                1e-9);
    }

    @Test
    void theAverageOfNothingIsZero() {
        assertEquals(Transform3d.ZERO, CameraTransformCheck.average(List.of()));
    }
}
