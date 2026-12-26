// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.mrt3216.lib.util.FieldFrame;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseType;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;

/**
 * Turns one camera's logged observations into accepted measurements and rejections. Pure math: no
 * hardware, no logging and no clock, so it is unit tested and replays exactly.
 *
 * <p>Rules (from the 2027 vision review):
 *
 * <ul>
 *   <li>Multi-tag: robot pose = fieldToCamera * robotToCamera^-1, position std dev {@code
 *       kMultiTag * d^2 / n} over the tags the solve used. While the robot's heading is trusted, reject it if its
 *       heading is more than {@link #MAX_MULTI_TAG_HEADING_ERROR_RAD} from the robot's at the
 *       frame's time.
 *   <li>Single tag: build the robot pose from both the best and the alternate tag solve and keep
 *       the one whose yaw matches the gyro heading at the frame's time. Reject it if that is still
 *       more than {@code maxHeadingErrorRad} off, or the tag is beyond the camera's range.
 *   <li>Limelight MegaTag 2 is treated like multi-tag with {@code kMegatag2}; MegaTag 1 is logged
 *       only.
 *   <li>Position std dev never goes below {@code minStdDevMeters}. Reject it if it is still not a
 *       number above zero: the trust values are live on the dashboard while tuning.
 *   <li>Heading std dev is always infinite. The gyro owns heading.
 *   <li>Always reject: a time, pose, tag distance or single tag's ambiguity that is not a real number
 *       (one NaN in the pose estimator stays there until the next pose reset), a single tag PhotonVision
 *       could not solve (ambiguity -1), no tags, a tag outside the allowed set,
 *       off the field, off the floor, tilted, stale or future timestamps, and turning too fast.
 *   <li>Single tag also rejects a frame if the robot turned faster than {@code
 *       maxYawRateRadPerSec} at any time in the {@link #SINGLE_TAG_YAW_WINDOW_SECS} before it was
 *       captured (254's check): the gyro-picked solve relies on the heading history, which is least
 *       accurate just after a fast turn, and the image can still be blurred. Multi-tag frames
 *       carry their own heading, so they keep the instant check only.
 * </ul>
 */
public final class VisionProcessor {
    /** Why an observation was rejected. Logged as text next to each rejected pose. */
    public enum RejectReason {
        NO_TAGS,
        /** The timestamp, pose, tag distance or a single tag's ambiguity is NaN or infinite. */
        NOT_FINITE,
        /**
         * A single tag without a 3D solve: PhotonVision gives it an ambiguity of -1 ("invalid"), for
         * example with 3D mode off, and its transforms are then all zero.
         */
        NO_SOLVE,
        UNKNOWN_TAG,
        TAG_NOT_ALLOWED,
        TOO_OLD,
        FUTURE_TIMESTAMP,
        YAW_RATE,
        TOO_FAR,
        AMBIGUOUS,
        HEADING_MISMATCH,
        OUTSIDE_FIELD,
        Z_ERROR,
        ROLL_PITCH,
        MEGATAG1_LOG_ONLY,
        /** Multi-tag: mean tag distance above {@code maxMultiTagDistanceMeters}. */
        MULTITAG_TOO_FAR,
        /** Multi-tag: reprojection error above {@code maxMultiTagReprojectionError}. */
        MULTITAG_REPROJECTION,
        /** The std dev is not a number above zero: a trust value in {@link VisionParams} is wrong. */
        BAD_STD_DEV
    }

    /** Which rule produced a measurement. */
    public enum SourceType {
        MULTI_TAG,
        SINGLE_TAG,
        PRECISE_SINGLE_TAG,
        MEGATAG_2
    }

    /** What the processor needs to know about the robot. */
    public interface RobotHistory {
        /** Robot heading on the field at a past time, if the history reaches back that far. */
        Optional<Rotation2d> headingAt(double timestampSeconds);

        /** Current yaw rate, rad/s. */
        double yawRateRadPerSec();

        /**
         * Largest |yaw rate| at any time from {@code startSeconds} to {@code endSeconds}, rad/s.
         * Without a history this is the current rate.
         */
        default double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
            return Math.abs(yawRateRadPerSec());
        }
    }

    /** An accepted pose, ready for the pose estimator. */
    public record Measurement(
            int cameraIndex,
            double timestamp,
            Pose3d pose,
            double stdDevXY,
            SourceType type,
            int tagCount,
            double averageTagDistance,
            double reprojectionError) {
        /** A measurement with no reprojection error (anything but a multi-tag solve). */
        public Measurement(
                int cameraIndex,
                double timestamp,
                Pose3d pose,
                double stdDevXY,
                SourceType type,
                int tagCount,
                double averageTagDistance) {
            this(cameraIndex, timestamp, pose, stdDevXY, type, tagCount, averageTagDistance, Double.NaN);
        }

        /** Std devs {x, y, theta}; theta is infinite so vision never moves the heading. */
        public Matrix<N3, N1> stdDevs() {
            return VecBuilder.fill(stdDevXY, stdDevXY, Double.POSITIVE_INFINITY);
        }
    }

    /** A rejected pose and why. {@code pose} is null when no pose could be built. */
    public record Rejection(
            int cameraIndex,
            double timestamp,
            Pose3d pose,
            RejectReason reason,
            double reprojectionError) {
        /** A rejection with no reprojection error (anything but a multi-tag solve). */
        public Rejection(int cameraIndex, double timestamp, Pose3d pose, RejectReason reason) {
            this(cameraIndex, timestamp, pose, reason, Double.NaN);
        }

        /** Whether this was a multi-tag solve: only those have a reprojection error. */
        boolean multiTag() {
            return !Double.isNaN(reprojectionError);
        }
    }

    /** Everything one camera produced in one loop. */
    public record Result(List<Measurement> accepted, List<Rejection> rejected) {}

    /** How far before a single-tag frame a fast turn still rejects it, seconds. */
    public static final double SINGLE_TAG_YAW_WINDOW_SECS = 0.3;

    /**
     * Largest difference between a multi-tag solve's heading and the robot's, radians (30 degrees).
     * Beyond it the solve is on the wrong side of the tags. Wide, because a heading that is a few
     * degrees off after a reset by eye must not cost the robot its position.
     */
    public static final double MAX_MULTI_TAG_HEADING_ERROR_RAD = Math.toRadians(30.0);

    /** Future timestamps within this much of now are clock jitter, not errors. */
    private static final double FUTURE_TOLERANCE_SECS = 0.02;

    private final Field field;
    private final Set<Integer> allowedTags;

    /**
     * @param field tag layout and field size
     * @param allowedTags tag IDs that may be used for pose; empty allows every tag on the field
     */
    public VisionProcessor(Field field, Set<Integer> allowedTags) {
        this.field = field;
        this.allowedTags = Set.copyOf(allowedTags);
    }

    /** As the full version below, with the robot's heading trusted. */
    public Result process(
            int cameraIndex,
            CameraConfig camera,
            VisionIOInputs inputs,
            RobotHistory robot,
            double now,
            VisionParams params,
            boolean precisionMode) {
        return process(cameraIndex, camera, inputs, robot, now, params, precisionMode, true);
    }

    /**
     * Processes one camera's inputs from one loop.
     *
     * @param cameraIndex index used in logs
     * @param camera the camera's config
     * @param inputs the camera's logged inputs
     * @param robot heading history and yaw rate
     * @param now current time, seconds, same time base as the observations
     * @param params trust values and limits
     * @param precisionMode whether a command asked for precision mode
     * @param headingTrusted whether multi-tag solves have recently agreed with the robot's heading.
     *     Until they have, a solve that disagrees may be the one that is right, so it is not rejected
     */
    public Result process(
            int cameraIndex,
            CameraConfig camera,
            VisionIOInputs inputs,
            RobotHistory robot,
            double now,
            VisionParams params,
            boolean precisionMode,
            boolean headingTrusted) {
        List<Measurement> accepted = new ArrayList<>();
        List<Rejection> rejected = new ArrayList<>();
        if (!camera.usedForPose()) {
            return new Result(accepted, rejected);
        }
        double yawRate = robot.yawRateRadPerSec();

        // PhotonVision frames
        for (int frameIndex = 0; frameIndex < inputs.frames.length; frameIndex++) {
            FrameObservation frame = inputs.frames[frameIndex];
            List<TagObservation> frameTags = new ArrayList<>();
            for (TagObservation tag : inputs.tags) {
                if (tag.frameIndex() == frameIndex) {
                    frameTags.add(tag);
                }
            }
            if (frame.hasMultitag()) {
                processMultiTag(
                        cameraIndex,
                        camera,
                        frame,
                        frameTags,
                        robot,
                        now,
                        yawRate,
                        params,
                        headingTrusted,
                        accepted,
                        rejected);
            } else {
                processSingleTag(
                        cameraIndex,
                        camera,
                        frame,
                        frameTags,
                        robot,
                        now,
                        yawRate,
                        params,
                        precisionMode,
                        accepted,
                        rejected);
            }
        }

        // Camera-solved robot poses (Limelight)
        for (RobotPoseObservation observation : inputs.robotPoses) {
            processRobotPose(
                    cameraIndex, camera, observation, inputs, now, yawRate, params, accepted, rejected);
        }
        return new Result(accepted, rejected);
    }

    private void processMultiTag(
            int cameraIndex,
            CameraConfig camera,
            FrameObservation frame,
            List<TagObservation> frameTags,
            RobotHistory robot,
            double now,
            double yawRate,
            VisionParams params,
            boolean headingTrusted,
            List<Measurement> accepted,
            List<Rejection> rejected) {
        Pose3d pose = toPose(frame.fieldToCamera().plus(camera.robotToCamera().inverse()));

        // Trust comes from the tags the solve actually used, not every tag in view.
        List<TagObservation> used = frameTags.stream().filter(TagObservation::usedInMultitag).toList();
        if (used.isEmpty()) {
            used = frameTags;
        }
        RejectReason reason = checkFrame(frame.timestamp(), now, yawRate, params);
        if (reason == null && used.isEmpty()) {
            reason = RejectReason.NO_TAGS;
        }
        if (reason == null) {
            for (TagObservation tag : used) {
                reason = checkTag(tag.id());
                if (reason != null) {
                    break;
                }
            }
        }
        if (reason == null) {
            reason = checkPose(pose, params);
        }
        double averageDistance =
                used.stream()
                        .mapToDouble(tag -> tag.bestCameraToTarget().getTranslation().getNorm())
                        .average()
                        .orElse(0.0);
        if (reason == null && !Double.isFinite(averageDistance)) {
            reason = RejectReason.NOT_FINITE;
        }
        double reprojectionError = frame.multitagReprojectionError();
        // The two multi-tag limits are off by default (0 or less): choose them from real logs.
        if (reason == null
                && params.maxMultiTagDistanceMeters() > 0.0
                && averageDistance > params.maxMultiTagDistanceMeters()) {
            reason = RejectReason.MULTITAG_TOO_FAR;
        }
        if (reason == null
                && params.maxMultiTagReprojectionError() > 0.0
                && reprojectionError > params.maxMultiTagReprojectionError()) {
            reason = RejectReason.MULTITAG_REPROJECTION;
        }
        double stdDev =
                stdDevXY(params.kMultiTag(), averageDistance, used.size(), camera, params);
        if (reason == null && !isUsable(stdDev)) {
            reason = RejectReason.BAD_STD_DEV;
        }
        // Last, so HEADING_MISMATCH means the solve was good in every other way.
        if (reason == null
                && headingTrusted
                && robot.headingAt(frame.timestamp())
                        .filter(heading -> yawError(pose, heading) > MAX_MULTI_TAG_HEADING_ERROR_RAD)
                        .isPresent()) {
            reason = RejectReason.HEADING_MISMATCH;
        }
        if (reason != null) {
            rejected.add(new Rejection(cameraIndex, frame.timestamp(), pose, reason, reprojectionError));
            return;
        }
        accepted.add(
                new Measurement(
                        cameraIndex,
                        frame.timestamp(),
                        pose,
                        stdDev,
                        SourceType.MULTI_TAG,
                        used.size(),
                        averageDistance,
                        reprojectionError));
    }

    private void processSingleTag(
            int cameraIndex,
            CameraConfig camera,
            FrameObservation frame,
            List<TagObservation> frameTags,
            RobotHistory robot,
            double now,
            double yawRate,
            VisionParams params,
            boolean precisionMode,
            List<Measurement> accepted,
            List<Rejection> rejected) {
        double timestamp = frame.timestamp();
        if (frameTags.isEmpty()) {
            rejected.add(new Rejection(cameraIndex, timestamp, null, RejectReason.NO_TAGS));
            return;
        }

        // Use the clearest usable tag in the frame.
        TagObservation tag = null;
        RejectReason tagReason = null;
        for (TagObservation candidate : frameTags) {
            RejectReason reason = checkTag(candidate.id());
            // A NaN is neither above the limit nor worse than a clear tag, so it would win here.
            if (reason == null && !Double.isFinite(candidate.ambiguity())) {
                reason = RejectReason.NOT_FINITE;
            }
            // Nor is PhotonVision's -1. (Tags of a multi-tag solve also have -1, but don't come here.)
            if (reason == null && candidate.ambiguity() < 0.0) {
                reason = RejectReason.NO_SOLVE;
            }
            if (reason != null) {
                tagReason = reason;
            } else if (tag == null || candidate.ambiguity() < tag.ambiguity()) {
                tag = candidate;
            }
        }
        if (tag == null) {
            rejected.add(new Rejection(cameraIndex, timestamp, null, tagReason));
            return;
        }

        Pose3d tagPose = field.getTagPose(tag.id()).orElseThrow();
        Pose3d best = robotPoseFromTag(tagPose, tag.bestCameraToTarget(), camera.robotToCamera());
        double distance = tag.bestCameraToTarget().getTranslation().getNorm();

        RejectReason reason = checkFrame(timestamp, now, yawRate, params);
        if (reason == null
                && robot.maxAbsYawRateBetween(timestamp - SINGLE_TAG_YAW_WINDOW_SECS, timestamp)
                        > params.maxYawRateRadPerSec()) {
            reason = RejectReason.YAW_RATE;
        }
        if (reason == null && !Double.isFinite(distance)) {
            reason = RejectReason.NOT_FINITE;
        }
        if (reason == null && distance > camera.maxSingleTagDistanceMeters()) {
            reason = RejectReason.TOO_FAR;
        }
        if (reason != null) {
            rejected.add(new Rejection(cameraIndex, timestamp, best, reason));
            return;
        }

        // Pick between the two solutions with the gyro.
        Pose3d chosen = best;
        Optional<Rotation2d> heading = robot.headingAt(timestamp);
        if (heading.isPresent()) {
            double bestError = yawError(best, heading.get());
            if (!isZero(tag.altCameraToTarget())) {
                Pose3d alt = robotPoseFromTag(tagPose, tag.altCameraToTarget(), camera.robotToCamera());
                double altError = yawError(alt, heading.get());
                if (altError < bestError) {
                    chosen = alt;
                    bestError = altError;
                    distance = tag.altCameraToTarget().getTranslation().getNorm();
                }
            }
            if (bestError > params.maxHeadingErrorRad()) {
                rejected.add(new Rejection(cameraIndex, timestamp, chosen, RejectReason.HEADING_MISMATCH));
                return;
            }
        } else if (tag.ambiguity() > params.maxAmbiguityWithoutHeading()) {
            rejected.add(new Rejection(cameraIndex, timestamp, best, RejectReason.AMBIGUOUS));
            return;
        }

        // Again for the chosen solve: the alternate can be much farther away than the best one.
        if (!Double.isFinite(distance)) {
            rejected.add(new Rejection(cameraIndex, timestamp, chosen, RejectReason.NOT_FINITE));
            return;
        }
        if (distance > camera.maxSingleTagDistanceMeters()) {
            rejected.add(new Rejection(cameraIndex, timestamp, chosen, RejectReason.TOO_FAR));
            return;
        }

        reason = checkPose(chosen, params);
        if (reason != null) {
            rejected.add(new Rejection(cameraIndex, timestamp, chosen, reason));
            return;
        }

        boolean precise = precisionMode && camera.allowConstrained();
        double k = precise ? params.kPrecise() : params.kSingleTag();
        double stdDev = stdDevXY(k, distance, 1, camera, params);
        if (!isUsable(stdDev)) {
            rejected.add(new Rejection(cameraIndex, timestamp, chosen, RejectReason.BAD_STD_DEV));
            return;
        }
        accepted.add(
                new Measurement(
                        cameraIndex,
                        timestamp,
                        chosen,
                        stdDev,
                        precise ? SourceType.PRECISE_SINGLE_TAG : SourceType.SINGLE_TAG,
                        1,
                        distance));
    }

    private void processRobotPose(
            int cameraIndex,
            CameraConfig camera,
            RobotPoseObservation observation,
            VisionIOInputs inputs,
            double now,
            double yawRate,
            VisionParams params,
            List<Measurement> accepted,
            List<Rejection> rejected) {
        double timestamp = observation.timestamp();
        Pose3d pose = observation.robotPose();
        RejectReason reason = null;
        if (observation.type() == RobotPoseType.MEGATAG_1) {
            reason = RejectReason.MEGATAG1_LOG_ONLY;
        } else if (observation.tagCount() <= 0) {
            reason = RejectReason.NO_TAGS;
        } else {
            reason = checkFrame(timestamp, now, yawRate, params);
        }
        for (int i = 0; reason == null && i < observation.tagCount(); i++) {
            int index = observation.firstTagIndex() + i;
            if (index < inputs.robotPoseTagIds.length) {
                reason = checkTag(inputs.robotPoseTagIds[index]);
            }
        }
        if (reason == null) {
            reason = checkPose(pose, params);
        }
        double distance = observation.averageTagDistance();
        if (reason == null && !Double.isFinite(distance)) {
            reason = RejectReason.NOT_FINITE;
        }
        double stdDev =
                stdDevXY(params.kMegatag2(), distance, observation.tagCount(), camera, params);
        if (reason == null && !isUsable(stdDev)) {
            reason = RejectReason.BAD_STD_DEV;
        }
        if (reason != null) {
            rejected.add(new Rejection(cameraIndex, timestamp, observation.tagCount() > 0 ? pose : null, reason));
            return;
        }
        accepted.add(
                new Measurement(
                        cameraIndex,
                        timestamp,
                        pose,
                        stdDev,
                        SourceType.MEGATAG_2,
                        observation.tagCount(),
                        distance));
    }

    /**
     * Position std dev {@code k * d^2 / n}, scaled by the camera's factor, never below the floor in
     * {@code params}.
     */
    static double stdDevXY(
            double k, double distanceMeters, int tagCount, CameraConfig camera, VisionParams params) {
        double raw =
                k * distanceMeters * distanceMeters / Math.max(1, tagCount) * camera.stdDevFactor();
        return Math.max(params.minStdDevMeters(), raw);
    }

    /** Whether the pose estimator can take this std dev: with a NaN the pose becomes NaN and stays it. */
    private static boolean isUsable(double stdDev) {
        return Double.isFinite(stdDev) && stdDev > 0.0;
    }

    /** Timing and motion checks that apply to a whole frame. */
    private static RejectReason checkFrame(
            double timestamp, double now, double yawRate, VisionParams params) {
        // First: a NaN is neither above nor below any limit, so it would pass every check below.
        if (!Double.isFinite(timestamp)) {
            return RejectReason.NOT_FINITE;
        }
        if (timestamp > now + FUTURE_TOLERANCE_SECS) {
            return RejectReason.FUTURE_TIMESTAMP;
        }
        if (now - timestamp > params.maxAgeSecs()) {
            return RejectReason.TOO_OLD;
        }
        if (Math.abs(yawRate) > params.maxYawRateRadPerSec()) {
            return RejectReason.YAW_RATE;
        }
        return null;
    }

    private RejectReason checkTag(int id) {
        if (field.getTagPose(id).isEmpty()) {
            return RejectReason.UNKNOWN_TAG;
        }
        if (!allowedTags.isEmpty() && !allowedTags.contains(id)) {
            return RejectReason.TAG_NOT_ALLOWED;
        }
        return null;
    }

    /** Checks that a robot pose is physically possible. */
    private RejectReason checkPose(Pose3d pose, VisionParams params) {
        if (!isFinite(pose)) {
            return RejectReason.NOT_FINITE;
        }
        if (!FieldFrame.CURRENT.contains(
                pose.getX(),
                pose.getY(),
                field.getFieldLength(),
                field.getFieldWidth(),
                params.fieldMarginMeters())) {
            return RejectReason.OUTSIDE_FIELD;
        }
        if (Math.abs(pose.getZ()) > params.maxZMeters()) {
            return RejectReason.Z_ERROR;
        }
        if (Math.abs(pose.getRotation().getX()) > params.maxRollPitchRad()
                || Math.abs(pose.getRotation().getY()) > params.maxRollPitchRad()) {
            return RejectReason.ROLL_PITCH;
        }
        return null;
    }

    private static boolean isFinite(Pose3d pose) {
        return Double.isFinite(pose.getX())
                && Double.isFinite(pose.getY())
                && Double.isFinite(pose.getZ())
                // One bad number anywhere in a rotation makes the whole quaternion bad.
                && Double.isFinite(pose.getRotation().getQuaternion().norm());
    }

    /** Robot pose from a tag's field pose, the camera-to-tag solve and the camera mount. */
    static Pose3d robotPoseFromTag(
            Pose3d tagPose, Transform3d cameraToTarget, Transform3d robotToCamera) {
        return tagPose.transformBy(cameraToTarget.inverse()).transformBy(robotToCamera.inverse());
    }

    private static Pose3d toPose(Transform3d fieldToRobot) {
        return new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());
    }

    private static double yawError(Pose3d pose, Rotation2d heading) {
        return Math.abs(MathUtil.angleModulus(pose.getRotation().getZ() - heading.getRadians()));
    }

    private static boolean isZero(Transform3d transform) {
        return transform == null || transform.getTranslation().getNorm() < 1e-9;
    }
}
