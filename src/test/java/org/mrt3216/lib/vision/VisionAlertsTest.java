// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * What the dashboard and the match summary say when a camera goes quiet, is unplugged or cannot be
 * read, and when the robot's heading is wrong. On a paused clock.
 */
class VisionAlertsTest {
    private static final double TICK = 0.02;
    private static final String HEADING_ALERT = "Vision/HeadingMismatch";
    private static final Field FIELD =
            new Field(
                    "Test",
                    "2027",
                    "Test",
                    null,
                    16.0,
                    8.0,
                    "FRC",
                    List.of(new FieldTag(1, new Pose3d(8.0, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.PI)))));

    /** Sends an empty frame every loop, as PhotonVision does with nothing in view. */
    private static final class CameraIO implements VisionIO {
        boolean connected = true;
        boolean sending = true;
        String error = "";
        /** The robot yaw a multi-tag solve shows, degrees; NaN for a frame with no tags. */
        double solvedYawDeg = Double.NaN;

        @Override
        public void updateInputs(VisionIOInputs inputs) {
            inputs.connected = connected;
            inputs.error = error;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            if (!sending) {
                return;
            }
            double captured = Timer.getTimestamp() - 0.03;
            boolean solved = !Double.isNaN(solvedYawDeg);
            Transform3d camera =
                    new Transform3d(
                            new Translation3d(4.0, 4.0, 0.0),
                            new Rotation3d(0.0, 0.0, Math.toRadians(solvedYawDeg)));
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(captured, solved, solved ? camera : Transform3d.ZERO, 0.3)
                    };
            if (solved) {
                Transform3d ahead = new Transform3d(new Translation3d(4.0, 0.0, 0.0), Rotation3d.ZERO);
                inputs.tags = new TagObservation[] {new TagObservation(0, 1, ahead, ahead, 0.1, true)};
            }
        }
    }

    /** A drive that only knows its heading: now, and at the time of a frame. */
    private static final class HeadingOnly implements VisionConsumer {
        Rotation2d now = Rotation2d.ZERO;
        Rotation2d then = Rotation2d.ZERO;

        @Override
        public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

        @Override
        public Rotation2d getRotation() {
            return now;
        }

        @Override
        public Optional<Rotation2d> headingAt(double timestampSeconds) {
            return Optional.of(then);
        }
    }

    private static int visionNumber = 0;

    /** Alert names can be used once per program, so every test names its own cameras. */
    private final String prefix = "alerts-" + visionNumber++ + "-";

    private final List<CameraIO> cameras = new ArrayList<>();
    private final List<Vision> built = new ArrayList<>();
    private final HeadingOnly drive = new HeadingOnly();

    @BeforeEach
    void pauseTheClock() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        SimHooks.stepTiming(1.0);
    }

    @AfterEach
    void cleanUp() {
        // Leave no alert on for later tests: cameras that read well turn every one off.
        cameras.forEach(
                camera -> {
                    camera.connected = true;
                    camera.sending = true;
                    camera.error = "";
                    camera.solvedYawDeg = Double.NaN;
                });
        SimHooks.stepTiming(5.0);
        built.forEach(Vision::periodic);
        SimHooks.resumeTiming();
        built.forEach(CommandScheduler.getInstance()::unregisterSubsystem);
    }

    private Vision vision(int cameraCount) {
        List<CameraConfig> configs = new ArrayList<>();
        for (int i = 0; i < cameraCount; i++) {
            cameras.add(new CameraIO());
            configs.add(new CameraConfig(prefix + i, Transform3d.ZERO));
        }
        return vision(configs);
    }

    private Vision vision(List<CameraConfig> configs) {
        Vision vision =
                new Vision(
                        drive,
                        FIELD,
                        Set.of(),
                        VisionParams.defaults(),
                        configs,
                        cameras.toArray(new VisionIO[0]));
        built.add(vision);
        return vision;
    }

    private static void run(Vision vision, double seconds) {
        for (int i = 0; i < Math.round(seconds / TICK); i++) {
            SimHooks.stepTiming(TICK);
            vision.periodic();
            LogCapture.countAlerts();
        }
    }

    private static Optional<AlertSim.AlertInfo> active(String id) {
        return Arrays.stream(AlertSim.getActive()).filter(alert -> alert.id.equals(id)).findFirst();
    }

    private String alertId(int camera, String kind) {
        return "Vision/" + prefix + camera + "/" + kind;
    }

    private boolean isOn(int camera, String kind) {
        return active(alertId(camera, kind)).isPresent();
    }

    /** How often the match summary has seen this alert turn on. */
    private static int timesRaised(String summaryId) {
        Matcher matcher =
                Pattern.compile("\"" + summaryId + "\":(\\d+)").matcher(MatchSummary.shared().toJson());
        return matcher.find() ? Integer.parseInt(matcher.group(1)) : 0;
    }

    @Test
    void aConnectedCameraThatSendsNoFramesIsCalledStalled() {
        Vision vision = vision(2);
        run(vision, 0.2);
        int raised = timesRaised(alertId(1, "Stalled"));
        cameras.get(1).sending = false;

        run(vision, 1.3);
        assertFalse(isOn(1, "Stalled"), "less than 1.5 s old");
        run(vision, 0.4);
        AlertSim.AlertInfo alert = active(alertId(1, "Stalled")).orElseThrow();
        assertTrue(alert.text.contains(prefix + "1"), alert.text);
        assertEquals(Alert.Level.MEDIUM, alert.level);
        assertFalse(isOn(0, "Stalled"), "the other camera still sends frames");
        assertFalse(isOn(1, "Disconnected"), "one fault, one alert");
        assertEquals(raised + 1, timesRaised(alertId(1, "Stalled")));

        cameras.get(1).sending = true;
        run(vision, 0.02);
        assertFalse(isOn(1, "Stalled"), "clears with the next frame");
    }

    /** A Limelight sends robot poses and no frames, so silence there means nothing. */
    @Test
    void aCameraThatNeverSentAFrameIsNotStalled() {
        Vision vision = vision(1);
        cameras.get(0).sending = false;
        run(vision, 5.0);
        assertFalse(isOn(0, "Stalled"));
    }

    @Test
    void anUnpluggedCameraIsDisconnectedAndPluggingItInIsNotAStall() {
        Vision vision = vision(2);
        run(vision, 0.2);
        int raised = timesRaised(alertId(1, "Disconnected"));
        cameras.get(1).connected = false;
        cameras.get(1).sending = false;
        run(vision, 3.0);
        AlertSim.AlertInfo alert = active(alertId(1, "Disconnected")).orElseThrow();
        assertTrue(alert.text.contains(prefix + "1"), alert.text);
        assertEquals(Alert.Level.MEDIUM, alert.level);
        assertFalse(isOn(1, "Stalled"), "one fault, one alert");
        assertFalse(isOn(0, "Disconnected"));
        assertEquals(raised + 1, timesRaised(alertId(1, "Disconnected")));

        cameras.get(1).connected = true; // back, with its first frame still on the way
        run(vision, 0.1);
        assertFalse(isOn(1, "Disconnected"));
        assertFalse(isOn(1, "Stalled"), "the age counted from before it was unplugged");
    }

    @Test
    void aCameraThatCannotBeReadCountsInTheMatchSummaryAsThatOnly() {
        Vision vision = vision(1);
        run(vision, 0.02);
        int errors = timesRaised(alertId(0, "Error"));
        int disconnects = timesRaised(alertId(0, "Disconnected"));
        cameras.get(0).connected = false;
        cameras.get(0).sending = false;
        cameras.get(0).error = "wrong version";
        run(vision, 0.1);
        assertTrue(isOn(0, "Error"));
        assertEquals(errors + 1, timesRaised(alertId(0, "Error")));
        assertEquals(disconnects, timesRaised(alertId(0, "Disconnected")));
    }

    @Test
    void aWrongHeadingShowsHowFarOffItIsAndClears() {
        Vision vision = vision(1);
        cameras.get(0).solvedYawDeg = 20.0; // vision minus robot
        run(vision, 0.2);
        AlertSim.AlertInfo alert = active(HEADING_ALERT).orElseThrow();
        assertTrue(alert.text.contains("is 20 deg off"), alert.text);
        assertEquals(Alert.Level.HIGH, alert.level);
        run(vision, 1.8);

        // The driver resets the heading: a second later only solves that agree are left.
        drive.then = Rotation2d.fromDegrees(20.0);
        run(vision, 1.2);
        assertTrue(active(HEADING_ALERT).isEmpty());
    }

    /** 5 degrees: enough to miss by, small enough that a reset by eye can cause it. */
    @Test
    void theHeadingAlertStartsAboveFiveDegrees() {
        Vision vision = vision(1);
        cameras.get(0).solvedYawDeg = 4.0;
        run(vision, 1.0);
        assertTrue(active(HEADING_ALERT).isEmpty());
        cameras.get(0).solvedYawDeg = 6.0;
        run(vision, 1.2);
        assertTrue(active(HEADING_ALERT).isPresent());
    }

    /** While turning, the frame is older than the heading now, and must not be compared with it. */
    @Test
    void aTurningRobotIsComparedAtTheTimeOfTheFrame() {
        Vision vision = vision(1);
        cameras.get(0).solvedYawDeg = 20.0;
        drive.then = Rotation2d.fromDegrees(20.0);
        drive.now = Rotation2d.fromDegrees(35.0);
        run(vision, 0.5);
        assertTrue(active(HEADING_ALERT).isEmpty());
    }

    @Test
    void aLogOnlyCameraSaysNothingAboutTheHeading() {
        cameras.add(new CameraIO());
        Vision vision =
                vision(List.of(new CameraConfig(prefix + 0, Transform3d.ZERO).withLogOnly(true)));
        cameras.get(0).solvedYawDeg = 20.0;
        run(vision, 1.0);
        assertTrue(active(HEADING_ALERT).isEmpty());
    }
}
