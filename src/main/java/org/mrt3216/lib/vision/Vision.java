// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit vision template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.Set;
import java.util.TreeMap;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.LoggedTracer;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.RobotPoseObservation;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionProcessor.Measurement;
import org.mrt3216.lib.vision.VisionProcessor.RejectReason;
import org.mrt3216.lib.vision.VisionProcessor.Rejection;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * AprilTag vision for any number of cameras (PhotonVision, Limelight, or a mix).
 *
 * <p>Each loop it reads every camera's IO, logs the raw inputs, runs {@link VisionProcessor}, and
 * sends the accepted measurements to the pose estimator, oldest first. Cameras marked {@link
 * CameraConfig#logOnly()} are processed and logged the same way but never fused, which is how a new
 * camera is compared against the trusted ones.
 *
 * <p>Logged per camera under {@code Vision/Camera<i>}: Connected, LatencySec, FrameAgeSec,
 * TagPoses, Accepted, Rejected, RejectReasons (parallel to Rejected), StdDevXY (parallel to
 * Accepted) and RobotToCamera. {@code Vision/Summary} has the totals and a count per reject reason.
 *
 * <p>It also compares the robot's heading with the heading multi-tag solves give ({@link
 * HeadingCheck}), logged under {@code Vision/HeadingCheck}, and raises an alert when they disagree
 * by more than {@link #HEADING_MISMATCH_LIMIT_DEG}: vision does not correct heading, so a robot that
 * booted facing the wrong way is otherwise only noticed when field-relative driving goes wrong. The
 * one exception is {@link #correctHeadingAfterRestart}.
 *
 * <p>It compares each PhotonVision camera's own tag map with the robot's as far as multi-tag frames
 * show it ({@link TagMapCheck}, logged under {@code Vision/Camera<i>/TagMapCheck}) and raises an
 * alert when they differ. The alert changes nothing about fusion.
 *
 * <p>A PhotonVision camera that still reports connected but has sent no frame for {@link
 * #FRAME_TIMEOUT_SECS} raises a "stalled" alert (a frozen pipeline or a USB camera that dropped
 * off the coprocessor looks connected to the robot). PhotonVision sends a frame every capture,
 * tags or not, so silence means a problem. The alert starts after the camera's first frame, and
 * Limelight IO (which sends no frames) never raises it.
 *
 * <p>A camera that cannot be read at all (usually a different PhotonVision version on the
 * coprocessor) raises an "off" alert with the reason. Only that camera is lost.
 */
public class Vision extends SubsystemBase {
    /** Heading disagreement with multi-tag vision that raises the alert, degrees. */
    public static final double HEADING_MISMATCH_LIMIT_DEG = 5.0;

    /**
     * After multi-tag solves agreed with the robot's heading, how long a solve that contradicts it is
     * refused, seconds. If they contradict it for longer, the heading is as likely to be the wrong
     * one, so their positions count again (with the heading alert on).
     */
    static final double HEADING_TRUST_SECS = 10.0;

    /** A connected camera with no new frame for this long raises the stalled alert, seconds. */
    public static final double FRAME_TIMEOUT_SECS = 1.5;

    /** Frame timestamps up to this far in the future are clock jitter, seconds. */
    private static final double FUTURE_FRAME_TOLERANCE_SECS = 0.02;

    private final VisionConsumer consumer;
    private final Field field;
    private final List<CameraConfig> cameras;
    private final VisionIO[] io;
    private final VisionIOInputsAutoLogged[] inputs;
    private final Alert[] disconnectedAlerts;
    private final Alert[] stalledAlerts;
    private final Alert[] errorAlerts;
    private final Alert[] tagMapAlerts;
    private final TagMapCheck[] tagMapChecks;
    /** Capture time of each camera's newest frame so far, NaN before the first. */
    private final double[] lastFrameTimestamps;
    private final VisionProcessor processor;
    private final HeadingCheck headingCheck = HeadingCheck.defaults();
    private final RestartHeading restartHeading = new RestartHeading();
    private final DisabledHeading disabledHeading;
    private boolean correctsAfterRestart = false;
    private boolean correctsWhileDisabled = false;
    private boolean wasEnabled = false;
    /** Set only when the robot asked for the correction. */
    private Optional<VisionConsumer.HeadingControl> headingControl = Optional.empty();
    private int headingSetCount = 0;
    /** When the correction was asked for, at boot. */
    private int headingSetByDriverCount = 0;
    private final RestartInputs restartInputs = new RestartInputs();
    /** Static because an alert name can be used once per program, and tests build several of these. */
    private static final Alert HEADING_MISMATCH_ALERT =
            new Alert("Vision/HeadingMismatch", "", Alert.Level.HIGH);

    private final LoggedTunableNumber kMultiTag;
    private final LoggedTunableNumber kSingleTag;
    private final LoggedTunableNumber kPrecise;
    private final LoggedTunableNumber kMegatag2;
    private final LoggedTunableNumber maxHeadingErrorDeg;
    private final LoggedTunableNumber fieldMargin;
    private final LoggedTunableNumber maxZ;
    private final LoggedTunableNumber maxRollPitchDeg;
    private final LoggedTunableNumber maxAge;
    private final LoggedTunableNumber maxYawRate;
    private final LoggedTunableNumber maxAmbiguityWithoutHeading;
    private final LoggedTunableNumber minStdDev;
    private final LoggedTunableNumber maxMultiTagDistance;
    private final LoggedTunableNumber maxMultiTagReprojectionError;

    private boolean precisionMode = false;
    /** The last measurement of each camera that went to the drive, by its index. */
    private final Map<Integer, Measurement> newestFused = new TreeMap<>();
    /** When the robot was last seen enabled, seconds. */
    private double enabledSecs = Double.NEGATIVE_INFINITY;
    /** Capture time of the newest multi-tag solve that agreed with the robot's heading, seconds. */
    private double lastHeadingAgreement = Double.NEGATIVE_INFINITY;

    /**
     * @param consumer where accepted poses go, and where heading comes from: usually the drive
     * @param field AprilTag layout and field size
     * @param allowedTags tag IDs that may be used for pose this game; empty allows all
     * @param params starting trust values and limits (each becomes a tunable number)
     * @param cameras one config per IO, in the same order
     * @param io one IO per camera
     */
    public Vision(
            VisionConsumer consumer,
            Field field,
            Set<Integer> allowedTags,
            VisionParams params,
            List<CameraConfig> cameras,
            VisionIO... io) {
        if (cameras.size() != io.length) {
            throw new IllegalArgumentException("Vision needs one CameraConfig per VisionIO");
        }
        this.consumer = consumer;
        this.field = field;
        this.cameras = List.copyOf(cameras);
        this.io = io;
        disabledHeading = new DisabledHeading(io.length);
        this.processor = new VisionProcessor(field, allowedTags);

        kMultiTag = new LoggedTunableNumber("Vision/kMultiTag", params.kMultiTag());
        kSingleTag = new LoggedTunableNumber("Vision/kSingleTag", params.kSingleTag());
        kPrecise = new LoggedTunableNumber("Vision/kPrecise", params.kPrecise());
        kMegatag2 = new LoggedTunableNumber("Vision/kMegatag2", params.kMegatag2());
        maxHeadingErrorDeg =
                new LoggedTunableNumber(
                        "Vision/MaxHeadingErrorDeg", Math.toDegrees(params.maxHeadingErrorRad()));
        fieldMargin = new LoggedTunableNumber("Vision/FieldMarginMeters", params.fieldMarginMeters());
        maxZ = new LoggedTunableNumber("Vision/MaxZMeters", params.maxZMeters());
        maxRollPitchDeg =
                new LoggedTunableNumber(
                        "Vision/MaxRollPitchDeg", Math.toDegrees(params.maxRollPitchRad()));
        maxAge = new LoggedTunableNumber("Vision/MaxAgeSecs", params.maxAgeSecs());
        maxYawRate = new LoggedTunableNumber("Vision/MaxYawRateRadPerSec", params.maxYawRateRadPerSec());
        maxAmbiguityWithoutHeading =
                new LoggedTunableNumber(
                        "Vision/MaxAmbiguityWithoutHeading", params.maxAmbiguityWithoutHeading());
        minStdDev = new LoggedTunableNumber("Vision/MinStdDevMeters", params.minStdDevMeters());
        maxMultiTagDistance =
                new LoggedTunableNumber(
                        "Vision/MaxMultiTagDistanceMeters", params.maxMultiTagDistanceMeters());
        maxMultiTagReprojectionError =
                new LoggedTunableNumber(
                        "Vision/MaxMultiTagReprojectionError", params.maxMultiTagReprojectionError());

        inputs = new VisionIOInputsAutoLogged[io.length];
        disconnectedAlerts = new Alert[io.length];
        stalledAlerts = new Alert[io.length];
        errorAlerts = new Alert[io.length];
        tagMapAlerts = new Alert[io.length];
        tagMapChecks = new TagMapCheck[io.length];
        lastFrameTimestamps = new double[io.length];
        Arrays.fill(lastFrameTimestamps, Double.NaN);
        for (int i = 0; i < io.length; i++) {
            inputs[i] = new VisionIOInputsAutoLogged();
            tagMapChecks[i] = new TagMapCheck(field);
            tagMapAlerts[i] =
                    new Alert("Vision/" + cameras.get(i).name() + "/TagMap", "", Alert.Level.HIGH);
            disconnectedAlerts[i] =
                    new Alert(
                            "Vision/" + cameras.get(i).name() + "/Disconnected",
                            "Vision camera " + cameras.get(i).name() + " is disconnected.",
                            Alert.Level.MEDIUM);
            stalledAlerts[i] =
                    new Alert(
                            "Vision/" + cameras.get(i).name() + "/Stalled",
                            "Vision camera "
                                    + cameras.get(i).name()
                                    + " is connected but has sent no frames for "
                                    + FRAME_TIMEOUT_SECS
                                    + " s.",
                            Alert.Level.MEDIUM);
            errorAlerts[i] =
                    new Alert("Vision/" + cameras.get(i).name() + "/Error", "", Alert.Level.HIGH);
        }
    }

    /** The current tunable values. */
    private VisionParams currentParams() {
        return new VisionParams(
                kMultiTag.get(),
                kSingleTag.get(),
                kPrecise.get(),
                kMegatag2.get(),
                Math.toRadians(maxHeadingErrorDeg.get()),
                fieldMargin.get(),
                maxZ.get(),
                Math.toRadians(maxRollPitchDeg.get()),
                maxAge.get(),
                maxYawRate.get(),
                maxAmbiguityWithoutHeading.get(),
                minStdDev.get(),
                maxMultiTagDistance.get(),
                maxMultiTagReprojectionError.get());
    }

    /**
     * Whether a camera sees a target right now. False when it is unplugged, stalled or off because
     * of an error. An aiming command should check this first and stop turning when it is false.
     */
    public boolean hasTarget(int cameraIndex) {
        return inputs[cameraIndex].hasTarget;
    }

    /**
     * Horizontal angle to the best target seen by a camera, for simple aiming. Zero when there is no
     * target, so check {@link #hasTarget} first.
     */
    public Rotation2d getTargetX(int cameraIndex) {
        return inputs[cameraIndex].latestTargetObservation.tx();
    }

    /**
     * Where each camera last saw the robot, if that was used for its position, the picture is at most this
     * old, and no camera turned the heading since. While disabled, the picture has to be from after the
     * last enable: the robot may have been carried away since then.
     */
    public List<Pose2d> recentPoses(double maxAgeSecs) {
        return newestFused.values().stream()
                .filter(seen -> Timer.getTimestamp() - seen.timestamp() <= maxAgeSecs)
                .filter(seen -> restartInputs.enabled || seen.timestamp() > enabledSecs)
                .map(seen -> seen.pose().toPose2d())
                .toList();
    }

    /**
     * Whether steady views said within this time that our heading is right, while the robot was disabled, and
     * no view since then that it is wrong.
     */
    public boolean camerasAgreeWithHeading(double maxAgeSecs) {
        return disabledHeading.isHeadingRight(maxAgeSecs);
    }

    /** Whether a view said within this time that our heading is wrong, and no steady ones since that it is right. */
    public boolean aViewDoubtsHeading(double maxAgeSecs) {
        return disabledHeading.isHeadingDoubted(maxAgeSecs);
    }

    /** Whether steady views of two cameras say different headings, while the robot is disabled. */
    public boolean camerasDisagree() {
        return disabledHeading.state() == DisabledHeading.State.CAMERAS_DISAGREE;
    }

    /**
     * Whether steady views say another heading than ours, while the robot is disabled, and may not change it:
     * the driver set it, or the robot was enabled since.
     */
    public boolean camerasContradictHeading() {
        return disabledHeading.state() == DisabledHeading.State.CONTRADICTED;
    }

    /** The dashboard text for a camera that cannot be read, or empty when it can. */
    String cameraErrorText(int cameraIndex) {
        String error = inputs[cameraIndex].error;
        return error == null || error.isEmpty()
                ? ""
                : "Vision camera " + cameras.get(cameraIndex).name() + " is off: " + error;
    }

    /** The dashboard text for a camera whose tag map differs from the robot's, or empty. */
    String tagMapText(int cameraIndex) {
        TagMapCheck check = tagMapChecks[cameraIndex];
        return check.isMismatched()
                ? "Vision camera "
                        + cameras.get(cameraIndex).name()
                        + " has a different tag map than the robot code (tags "
                        + check.wrongTags()
                        + "). Upload the right field layout in PhotonVision's settings."
                : "";
    }

    /** For tests. */
    Alert errorAlert(int cameraIndex) {
        return errorAlerts[cameraIndex];
    }

    /** For tests. */
    Alert disconnectedAlert(int cameraIndex) {
        return disconnectedAlerts[cameraIndex];
    }

    /** Whether a camera saw a tag in the latest loop. */
    public boolean cameraSeesTag(int cameraIndex, int tagId) {
        for (TagObservation tag : inputs[cameraIndex].tags) {
            if (tag.id() == tagId) {
                return true;
            }
        }
        return false;
    }

    /** A tag's field pose. */
    public Optional<Pose3d> getTagPose(int tagId) {
        return field.getTagPose(tagId);
    }

    /**
     * Lets vision correct the robot's heading once if the robot code restarted during a match, even
     * while enabled. Off unless this is called, at boot. It needs about a second of steady views of
     * two or more tags, within half a minute of the restart, and does nothing once the
     * driver or the cameras have set the heading. With {@link #correctHeadingWhileDisabled} it works only
     * while enabled. Logged under {@code Vision/RestartHeading}.
     * Call it after the robot code has set its own starting pose, if it does.
     *
     * <p>A command that holds a heading or follows a path at that moment turns the robot by the
     * correction: it was driving at a wrong heading until then.
     *
     * @throws IllegalStateException if the drive, or a wrapper around it, has no {@link
     *     VisionConsumer#headingControl}. It would be so at every boot, in simulation too, and without
     *     this nobody would notice before a match.
     */
    public void correctHeadingAfterRestart() {
        needHeadingControl();
        headingSetByDriverCount = headingControl.orElseThrow().headingSetByDriverCount();
        correctsAfterRestart = true;
    }

    /**
     * Lets vision set the robot's heading while the robot is disabled and stands still, so that it may be
     * placed at any angle. Off unless this is called, at boot. It needs about a second of steady views of two
     * or more tags, and repeats when the robot was turned by hand and the gyro missed it. It never overrules
     * a heading that the driver set, also not one that it confirmed before. Once the robot was enabled it
     * overrules only a guess. Logged under {@code Vision/DisabledHeading}, and as {@code Drive/HeadingSource}.
     *
     * @throws IllegalStateException as {@link #correctHeadingAfterRestart}
     */
    public void correctHeadingWhileDisabled() {
        needHeadingControl();
        correctsWhileDisabled = true;
    }

    private void needHeadingControl() {
        headingControl = consumer.headingControl();
        if (headingControl.isEmpty()) {
            throw new IllegalStateException(
                    "Vision cannot correct the heading: the drive, or a wrapper around it, does not pass on"
                            + " headingControl().");
        }
    }

    /**
     * Precision mode trusts single-tag solves more on cameras with {@link
     * CameraConfig#allowConstrained()}. It changes trust, not which cameras are used.
     */
    public void setPrecisionMode(boolean enabled) {
        precisionMode = enabled;
    }

    /** Runs precision mode while the returned command runs (e.g. alongside an auto-align). */
    public Command precisionModeCommand() {
        return Commands.startEnd(() -> setPrecisionMode(true), () -> setPrecisionMode(false))
                .withName("VisionPrecisionMode");
    }

    @Override
    public void periodic() {
        Rotation2d heading = consumer.getRotation();
        double yawRate = consumer.yawRateRadPerSec();
        for (int i = 0; i < io.length; i++) {
            io[i].setRobotOrientation(heading, yawRate);
            io[i].updateInputs(inputs[i]);
            Logger.processInputs("Vision/Camera" + i, inputs[i]);
        }

        double now = Timer.getTimestamp();
        VisionParams params = currentParams();
        updateRestart(now);
        boolean headingTrusted = now - lastHeadingAgreement <= HEADING_TRUST_SECS;
        List<Measurement> toFuse = new ArrayList<>();
        List<Pose3d> allTagPoses = new ArrayList<>();
        List<Pose3d> allAccepted = new ArrayList<>();
        List<Pose3d> allRejected = new ArrayList<>();
        Map<RejectReason, Integer> rejectCounts = new EnumMap<>(RejectReason.class);
        for (RejectReason reason : RejectReason.values()) {
            rejectCounts.put(reason, 0);
        }

        for (int i = 0; i < io.length; i++) {
            CameraConfig camera = cameras.get(i);
            VisionIOInputsAutoLogged cameraInputs = inputs[i];
            String errorText = cameraErrorText(i);
            boolean hasError = !errorText.isEmpty();
            // One fault, one alert: a camera that is off because of an error is not unplugged.
            boolean disconnected = !cameraInputs.connected && !hasError;
            disconnectedAlerts[i].set(disconnected);
            MatchSummary.shared().recordAlert("Vision/Camera" + i + "/Disconnected", disconnected);
            if (hasError) {
                errorAlerts[i].setText(errorText);
            }
            errorAlerts[i].set(hasError);
            MatchSummary.shared().recordAlert("Vision/Camera" + i + "/Error", hasError);
            // Forget the last frame while disconnected, so a reconnect doesn't read as a stall.
            lastFrameTimestamps[i] =
                    cameraInputs.connected
                            ? newestFrameTimestamp(cameraInputs, lastFrameTimestamps[i], now)
                            : Double.NaN;
            double frameAge = now - lastFrameTimestamps[i];
            boolean stalled = isStalled(cameraInputs.connected, frameAge);
            stalledAlerts[i].set(stalled);
            MatchSummary.shared().recordAlert("Vision/Camera" + i + "/Stalled", stalled);

            updateTagMapCheck(i);

            var result =
                    processor.process(
                            i, camera, cameraInputs, consumer, now, params, precisionMode, headingTrusted);
            if (!camera.logOnly()) {
                toFuse.addAll(result.accepted());
                addHeadingSamples(i, result);
            }

            List<Pose3d> tagPoses = tagPoses(cameraInputs);
            List<Pose3d> accepted = result.accepted().stream().map(Measurement::pose).toList();
            double[] stdDevs =
                    result.accepted().stream().mapToDouble(Measurement::stdDevXY).toArray();
            List<Rejection> rejections =
                    result.rejected().stream().filter(r -> r.pose() != null).toList();
            MatchSummary.shared()
                    .recordVision(camera.name(), result.accepted().size(), result.rejected().size());
            for (Rejection rejection : result.rejected()) {
                rejectCounts.merge(rejection.reason(), 1, Integer::sum);
            }

            String prefix = "Vision/Camera" + i;
            Logger.recordOutput(prefix + "/Name", camera.name());
            Logger.recordOutput(prefix + "/LogOnly", camera.logOnly());
            Logger.recordOutput(prefix + "/LatencySec", latency(cameraInputs, now));
            Logger.recordOutput(prefix + "/FrameAgeSec", frameAge);
            Logger.recordOutput(prefix + "/TagPoses", tagPoses.toArray(new Pose3d[0]));
            Logger.recordOutput(prefix + "/Accepted", accepted.toArray(new Pose3d[0]));
            Logger.recordOutput(prefix + "/StdDevXY", stdDevs);
            Logger.recordOutput(
                    prefix + "/Rejected", rejections.stream().map(Rejection::pose).toArray(Pose3d[]::new));
            Logger.recordOutput(
                    prefix + "/RejectReasons",
                    rejections.stream().map(r -> r.reason().name()).toArray(String[]::new));
            // Reprojection error of every multi-tag frame, so the limit can be chosen from data.
            Logger.recordOutput(
                    prefix + "/MultiTagReprojectionErrorAccepted",
                    result.accepted().stream()
                            .filter(m -> !Double.isNaN(m.reprojectionError()))
                            .mapToDouble(Measurement::reprojectionError)
                            .toArray());
            Logger.recordOutput(
                    prefix + "/MultiTagReprojectionErrorRejected",
                    result.rejected().stream()
                            .filter(r -> !Double.isNaN(r.reprojectionError()))
                            .mapToDouble(Rejection::reprojectionError)
                            .toArray());
            Logger.recordOutput(
                    prefix + "/RobotToCamera",
                    new Pose3d(camera.robotToCamera().getTranslation(), camera.robotToCamera().getRotation()));

            allTagPoses.addAll(tagPoses);
            allAccepted.addAll(accepted);
            rejections.forEach(r -> allRejected.add(r.pose()));
        }

        // Oldest first, so the estimator replays its history the fewest times.
        toFuse.sort(Comparator.comparingDouble(Measurement::timestamp));
        for (Measurement measurement : toFuse) {
            consumer.addVisionMeasurement(
                    measurement.pose().toPose2d(), measurement.timestamp(), measurement.stdDevs());
            newestFused.put(measurement.cameraIndex(), measurement);
        }

        updateRestartHeading();
        updateDisabledHeading();
        updateHeadingCheck(now);

        Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/Accepted", allAccepted.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/Rejected", allRejected.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/FusedCount", toFuse.size());
        Logger.recordOutput("Vision/Summary/PrecisionMode", precisionMode);
        rejectCounts.forEach(
                (reason, count) -> Logger.recordOutput("Vision/Summary/RejectCounts/" + reason.name(), count));
        LoggedTracer.record("Vision");
    }

    private void updateTagMapCheck(int i) {
        TagMapCheck check = tagMapChecks[i];
        check.update(inputs[i]);
        String text = tagMapText(i);
        boolean mismatched = !text.isEmpty();
        if (mismatched) {
            tagMapAlerts[i].setText(text);
        }
        tagMapAlerts[i].set(mismatched);
        MatchSummary.shared().recordAlert("Vision/Camera" + i + "/TagMap", mismatched);
        String prefix = "Vision/Camera" + i + "/TagMapCheck/";
        Logger.recordOutput(prefix + "Mismatched", mismatched);
        Logger.recordOutput(prefix + "MedianErrorMeters", check.medianErrorMeters());
        Logger.recordOutput(prefix + "Samples", check.sampleCount());
    }

    /**
     * Feeds multi-tag solves (whose yaw does not depend on the gyro) to the heading check, with those
     * refused only for their heading: when the robot's heading is wrong, those are the evidence.
     */
    private void addHeadingSamples(int i, VisionProcessor.Result result) {
        for (Measurement measurement : result.accepted()) {
            if (measurement.type() == VisionProcessor.SourceType.MULTI_TAG) {
                addHeadingSample(i, measurement.timestamp(), measurement.pose());
            }
        }
        for (Rejection rejection : result.rejected()) {
            if (rejection.multiTag() && rejection.reason() == RejectReason.HEADING_MISMATCH) {
                addHeadingSample(i, rejection.timestamp(), rejection.pose());
            }
        }
    }

    private void addHeadingSample(int i, double timestamp, Pose3d pose) {
        consumer.headingAt(timestamp)
                .ifPresent(
                        heading -> {
                            double visionYaw = pose.getRotation().getZ();
                            headingCheck.addSample(timestamp, visionYaw, heading.getRadians());
                            restartHeading.addSample(timestamp, visionYaw, heading.getRadians());
                            disabledHeading.addSample(i, timestamp, visionYaw, heading.getRadians());
                        });
    }

    /** Before this loop's frames: whether they may still be used to correct the heading. */
    private void updateRestart(double now) {
        restartInputs.dsAttached = RobotState.isDSAttached();
        restartInputs.fmsAttached = RobotState.isFMSAttached();
        restartInputs.enabled = RobotState.isEnabled();
        Logger.processInputs("Vision/RestartHeading/Inputs", restartInputs);
        wasEnabled |= restartInputs.enabled;
        enabledSecs = restartInputs.enabled ? now : enabledSecs;
        restartHeading.update(
                now, restartInputs.dsAttached, restartInputs.fmsAttached, restartInputs.enabled,
                correctsWhileDisabled);
        disabledHeading.update(
                now, correctsWhileDisabled && !restartInputs.enabled, consumer.yawRateRadPerSec());
        // The first contact is noted also when the robot has not asked: it is then not taken for a later one.
        headingControl.ifPresent(this::checkHeadingControl);
    }

    private void checkHeadingControl(VisionConsumer.HeadingControl control) {
        if (control.headingSetByDriverCount() != headingSetByDriverCount) {
            restartHeading.driverSetHeading();
        }
        if (control.headingSetCount() != headingSetCount || !control.mayTurnHeading()) {
            headingSetCount = control.headingSetCount();
            restartHeading.startOver();
            disabledHeading.headingSet();
        }
    }

    private void updateRestartHeading() {
        // From the cameras already: they were as right before the first contact as they are now.
        boolean mayCorrect =
                correctsAfterRestart && !headingControl.get().headingSource().isSeen();
        OptionalDouble correction = mayCorrect ? restartHeading.correction() : OptionalDouble.empty();
        if (correction.isPresent()
                && headingControl.get().turnHeading(new Rotation2d(correction.getAsDouble()))) {
            headingTurned();
            Logger.recordOutput(
                    "Vision/RestartHeading/CorrectionDeg", Math.toDegrees(correction.getAsDouble()));
        }
        Logger.recordOutput("Vision/RestartHeading/State", restartHeading.state().name());
    }

    private void updateDisabledHeading() {
        if (headingControl.isEmpty()) {
            return;
        }
        VisionConsumer.HeadingControl control = headingControl.get();
        if (disabledHeading.decide(control.headingSource(), wasEnabled) == DisabledHeading.State.AGREED) {
            OptionalDouble correction = disabledHeading.correction();
            if (correction.isEmpty()) {
                control.confirmHeading();
                disabledHeading.headingConfirmed();
                restartHeading.camerasSetHeading();
            } else if (control.turnHeading(new Rotation2d(correction.getAsDouble()))) {
                // Not confirmed yet: another camera may say otherwise in its next picture. New steady views take
                // half a second, so one that sees two tags less often than that can still come too late.
                headingTurned();
                Logger.recordOutput(
                        "Vision/DisabledHeading/CorrectionDeg", Math.toDegrees(correction.getAsDouble()));
            }
        }
        Logger.recordOutput("Vision/DisabledHeading/State", disabledHeading.state().name());
    }

    /** What was seen so far says how far off the heading was. */
    private void headingTurned() {
        headingCheck.clear();
        restartHeading.camerasSetHeading();
        restartHeading.startOver();
        disabledHeading.headingSet();
        newestFused.clear();
    }

    /** True while recent multi-tag solves agree that the robot's heading is wrong. */
    boolean isHeadingMismatched() {
        return headingCheck.isMismatched(Math.toRadians(HEADING_MISMATCH_LIMIT_DEG));
    }

    private void updateHeadingCheck(double now) {
        headingCheck.update(now);
        double medianDeg = Math.toDegrees(headingCheck.medianErrorRad());
        boolean mismatched = isHeadingMismatched();
        // The time of the frame, not of this loop: without new frames the trust must not go on.
        lastHeadingAgreement =
                Math.max(
                        lastHeadingAgreement,
                        headingCheck.newestAgreementSecs(Math.toRadians(HEADING_MISMATCH_LIMIT_DEG)));
        Logger.recordOutput("Vision/HeadingCheck/MedianErrorDeg", medianDeg);
        Logger.recordOutput("Vision/HeadingCheck/Samples", headingCheck.sampleCount());
        Logger.recordOutput("Vision/HeadingCheck/Mismatched", mismatched);
        if (mismatched) {
            HEADING_MISMATCH_ALERT.setText(
                    String.format(
                            "Robot heading is %.0f deg off from multi-tag vision. Reset the heading or"
                                    + " check the gyro.",
                            medianDeg));
        }
        HEADING_MISMATCH_ALERT.set(mismatched);
    }

    private List<Pose3d> tagPoses(VisionIOInputsAutoLogged cameraInputs) {
        List<Pose3d> poses = new ArrayList<>();
        for (TagObservation tag : cameraInputs.tags) {
            field.getTagPose(tag.id()).ifPresent(poses::add);
        }
        for (int id : cameraInputs.robotPoseTagIds) {
            field.getTagPose(id).ifPresent(poses::add);
        }
        return poses;
    }

    /**
     * The newer of {@code previous} and the newest PhotonVision frame this loop (NaN stays NaN
     * until a frame arrives). A frame stamped in the future (beyond clock jitter) is ignored, so one
     * bad timestamp cannot hide a stall.
     */
    static double newestFrameTimestamp(
            VisionIO.VisionIOInputs cameraInputs, double previous, double now) {
        double newest = previous;
        for (FrameObservation frame : cameraInputs.frames) {
            if (frame.timestamp() > now + FUTURE_FRAME_TOLERANCE_SECS) {
                continue;
            }
            newest = Double.isNaN(newest) ? frame.timestamp() : Math.max(newest, frame.timestamp());
        }
        return newest;
    }

    /**
     * Stalled: connected, has sent a frame before ({@code frameAgeSec} is not NaN), and none for
     * longer than {@link #FRAME_TIMEOUT_SECS}.
     */
    static boolean isStalled(boolean connected, double frameAgeSec) {
        return connected && frameAgeSec > FRAME_TIMEOUT_SECS;
    }

    /** Now minus the newest frame's capture time, or NaN with no frames this loop. */
    private static double latency(VisionIOInputsAutoLogged cameraInputs, double now) {
        double newest = Double.NEGATIVE_INFINITY;
        for (FrameObservation frame : cameraInputs.frames) {
            newest = Math.max(newest, frame.timestamp());
        }
        for (RobotPoseObservation pose : cameraInputs.robotPoses) {
            newest = Math.max(newest, pose.timestamp());
        }
        return Double.isInfinite(newest) ? Double.NaN : now - newest;
    }

    /**
     * Checks a camera's CAD mount. Put the robot at a measured pose, square to a tag 1.5 to 2 m
     * away, and run this in Utility mode. For 2 s it averages the camera's view of the tag, solves
     * the mount, and logs it under {@code Vision/TransformCheck/<camera>} next to the CAD value,
     * with the difference in centimeters and degrees. Accept CAD when it is under 1 cm and 1 degree.
     *
     * @param cameraIndex the camera to check
     * @param tagId the tag in front of it
     * @param measuredRobotPose where the robot really is (measured with tape)
     */
    public Command transformCheckCommand(
            int cameraIndex, int tagId, Supplier<Pose2d> measuredRobotPose) {
        List<Transform3d> samples = new ArrayList<>();
        CameraConfig camera = cameras.get(cameraIndex);
        String prefix = "Vision/TransformCheck/" + camera.name();
        return Commands.sequence(
                        Commands.runOnce(samples::clear),
                        Commands.run(
                                        () -> {
                                            for (TagObservation tag : inputs[cameraIndex].tags) {
                                                if (tag.id() == tagId) {
                                                    samples.add(tag.bestCameraToTarget());
                                                }
                                            }
                                        })
                                .withTimeout(2.0),
                        Commands.runOnce(
                                () -> {
                                    Optional<Pose3d> tagPose = field.getTagPose(tagId);
                                    Logger.recordOutput(prefix + "/Samples", samples.size());
                                    if (samples.isEmpty() || tagPose.isEmpty()) {
                                        return;
                                    }
                                    Transform3d solved =
                                            CameraTransformCheck.solveRobotToCamera(
                                                    new Pose3d(measuredRobotPose.get()),
                                                    tagPose.get(),
                                                    CameraTransformCheck.average(samples));
                                    Transform3d cad = camera.robotToCamera();
                                    Logger.recordOutput(
                                            prefix + "/Solved", new Pose3d(solved.getTranslation(), solved.getRotation()));
                                    Logger.recordOutput(prefix + "/Cad", new Pose3d(cad.getTranslation(), cad.getRotation()));
                                    Logger.recordOutput(
                                            prefix + "/TranslationErrorCm",
                                            100.0 * CameraTransformCheck.translationError(solved, cad));
                                    Logger.recordOutput(
                                            prefix + "/RotationErrorDeg",
                                            Math.toDegrees(CameraTransformCheck.rotationError(solved, cad)));
                                    Logger.recordOutput(prefix + "/SolvedMinusCad", cad.inverse().plus(solved));
                                }))
                .ignoringDisable(true)
                .withName("VisionTransformCheck_" + camera.name());
    }
}
