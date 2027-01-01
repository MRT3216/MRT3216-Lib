// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.UnaryOperator;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.CoordinateSystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.AlertSim;

/** {@link TagMapCheck}: a coprocessor with another tag map shows itself in its multi-tag frames. */
class TagMapCheckTest {
    private static final double LENGTH = 16.0;
    private static final double WIDTH = 8.0;
    private static final Rotation3d FACING_BACK = new Rotation3d(0.0, 0.0, Math.PI);
    private static final List<FieldTag> TAGS =
            List.of(
                    new FieldTag(1, new Pose3d(8.0, 3.5, 0.5, FACING_BACK)),
                    new FieldTag(2, new Pose3d(8.0, 4.5, 0.5, FACING_BACK)));

    private final Random random = new Random(3216);
    /** PhotonVision's "Always Do Single-Target Estimation": tags solved from the image. */
    private boolean singleTarget = true;
    private final TagMapCheck check = new TagMapCheck(field(TAGS));

    private static Field field(List<FieldTag> tags) {
        return new Field("Test", "2027", "Test", null, LENGTH, WIDTH, "FRC", tags);
    }

    /**
     * One frame from a camera that really stands at {@code camera}, on a coprocessor whose map is the
     * robot's with every tag moved by {@code theirMap}. A solve on that map moves the camera the same
     * way. The tag solves get the noise of a real single-tag solve: mostly along the line of sight.
     */
    private VisionIOInputs frame(Pose3d camera, UnaryOperator<Pose3d> theirMap, int... ids) {
        Pose3d solved = theirMap.apply(camera);
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames =
                new FrameObservation[] {
                    new FrameObservation(
                            1.0,
                            true,
                            new Transform3d(solved.getTranslation(), solved.getRotation()),
                            0.3)
                };
        inputs.tags = new TagObservation[ids.length];
        for (int i = 0; i < ids.length; i++) {
            Transform3d exact = new Transform3d(camera, TAGS.get(i).getPose());
            Transform3d seen =
                    new Transform3d(
                            exact.getTranslation().times(1.0 + 0.04 * random.nextGaussian()),
                            exact.getRotation());
            Transform3d mirrored =
                    new Transform3d(seen.getTranslation().times(1.01), new Rotation3d(0.0, 0.0, 2.6));
            // By default the coprocessor places a used tag from its own map: no noise, one answer.
            Transform3d placed = new Transform3d(solved, theirMap.apply(TAGS.get(i).getPose()));
            inputs.tags[i] =
                    singleTarget
                            ? new TagObservation(0, ids[i], seen, mirrored, 0.1, true)
                            : new TagObservation(0, ids[i], placed, placed, 0.0, true);
        }
        return inputs;
    }

    /** Drives the camera from 4.5 m to 1.5 m away, two tags a frame. */
    private void drive(UnaryOperator<Pose3d> theirMap, int... ids) {
        for (int i = 0; i < 60; i++) {
            Pose3d camera = new Pose3d(3.5 + 0.05 * i, 3.7 + 0.01 * i, 0.4, Rotation3d.ZERO);
            check.update(frame(camera, theirMap, ids));
        }
    }

    private static UnaryOperator<Pose3d> shifted(double x, double y) {
        return pose ->
                new Pose3d(pose.getTranslation().plus(new Translation3d(x, y, 0.0)), pose.getRotation());
    }

    @Test
    void theSameMapIsAccepted() {
        drive(UnaryOperator.identity(), 1, 2);
        assertEquals(TagMapCheck.WINDOW, check.sampleCount());
        assertFalse(check.isMismatched());
        assertTrue(check.medianErrorMeters() < 0.3, "off by " + check.medianErrorMeters());
    }

    @Test
    void aMapWithTheOriginAtTheFieldCenterIsCaught() {
        // The same field, X toward the blue wall: what WPILib's 2027 beta changes.
        drive(
                pose ->
                        new Pose3d(
                                LENGTH / 2 - pose.getX(),
                                WIDTH / 2 - pose.getY(),
                                pose.getZ(),
                                pose.getRotation().rotateBy(FACING_BACK)),
                1,
                2);
        assertTrue(check.isMismatched());
        assertEquals(Set.of(1, 2), check.wrongTags());
    }

    @Test
    void aPracticeMapAMeterOffIsCaught() {
        drive(shifted(1.0, 0.0), 1, 2);
        assertTrue(check.isMismatched());
        assertEquals(1.0, check.medianErrorMeters(), 0.2);
    }

    /**
     * A used tag's place as PhotonVision works it out from its own map by default, with its rotation
     * steps in their order (AprilTagPipeline, TrackedTarget and MathUtils at 14cc2298, the version in
     * vendordeps/photonlib.json). The turns by 180 degrees cancel, but leave a quaternion with its
     * signs swapped.
     */
    private static Transform3d placedByPhotonVision(Pose3d camera, Pose3d tag) {
        Transform3d cameraToTag =
                CoordinateSystem.convert(
                        new Transform3d(camera, tag), CoordinateSystem.NWU(), CoordinateSystem.EDN());
        Rotation3d intoTheTag = new Rotation3d(0.0, Math.PI, 0.0).rotateBy(cameraToTag.getRotation());
        Rotation3d outOfTheTag =
                new Rotation3d(VecBuilder.fill(0.0, 1.0, 0.0), Math.PI).rotateBy(intoTheTag);
        return CoordinateSystem.convert(
                new Transform3d(cameraToTag.getTranslation(), outOfTheTag),
                CoordinateSystem.EDN(),
                CoordinateSystem.NWU());
    }

    /** The robot's tag 1 turned by {@code axisTurn} on the coprocessor's map, seen by its default. */
    private static TagMapCheck.Sample turnedTag(Rotation3d camera, Rotation3d axisTurn) {
        Pose3d at = new Pose3d(5.0, 3.7, 0.4, camera);
        Pose3d ours = TAGS.get(0).getPose();
        Pose3d theirs = new Pose3d(ours.getTranslation(), ours.getRotation().rotateBy(axisTurn));
        Transform3d placed = placedByPhotonVision(at, theirs);
        return TagMapCheck.sample(
                        field(TAGS),
                        new FrameObservation(
                                1.0, true, new Transform3d(at.getTranslation(), at.getRotation()), 0.3),
                        new TagObservation(0, 1, placed, placed, 0.0, true))
                .orElseThrow();
    }

    /** From every side: which of the two equal quaternions comes out depends on the camera's angle. */
    @Test
    void theSameMapIsAcceptedAsPhotonVisionWritesIt() {
        for (int yaw = -180; yaw < 180; yaw += 15) {
            for (int pitch = -60; pitch <= 60; pitch += 15) {
                Rotation3d camera =
                        new Rotation3d(0.1, Math.toRadians(pitch), Math.toRadians(yaw));
                TagMapCheck.Sample sample = turnedTag(camera, Rotation3d.ZERO);
                String where = "camera yaw " + yaw + ", pitch " + pitch;
                assertEquals(0.0, sample.errorMeters(), 1e-9, where);
                assertFalse(sample.wrong(), where);
            }
        }
    }

    /** The limit is one degree, either way round and about any axis, up to a tag turned right over. */
    @Test
    void aTurnedTagIsCaughtAsPhotonVisionWritesIt() {
        for (double degrees : new double[] {0.8, -0.8, 1.2, -1.2, 5.0, -5.0, 90.0, -90.0, 180.0, 359.2}) {
            double turn = Math.toRadians(degrees);
            boolean wrong = Math.abs(degrees) > 1.0 && degrees < 359.0;
            for (Rotation3d axisTurn :
                    List.of(
                            new Rotation3d(turn, 0.0, 0.0),
                            new Rotation3d(0.0, turn, 0.0),
                            new Rotation3d(0.0, 0.0, turn))) {
                for (int yaw = -180; yaw < 180; yaw += 45) {
                    Rotation3d camera = new Rotation3d(0.0, 0.3, Math.toRadians(yaw));
                    assertEquals(
                            wrong,
                            turnedTag(camera, axisTurn).wrong(),
                            axisTurn + ", camera yaw " + yaw);
                }
            }
        }
    }

    @Test
    void aFewCentimetersAreCaughtWithTheDefaultSetting() {
        singleTarget = false;
        drive(UnaryOperator.identity(), 1, 2);
        assertFalse(check.isMismatched());
        assertEquals(0.0, check.medianErrorMeters(), 1e-9);
        drive(shifted(0.03, 0.03), 1, 2);
        assertTrue(check.isMismatched());
    }

    /** Same place, turned: a tag on the wrong face of a hub. */
    @Test
    void aTurnedTagIsCaughtWithTheDefaultSetting() {
        Transform3d turn = new Transform3d(Translation3d.ZERO, new Rotation3d(0.0, 0.0, Math.toRadians(3)));
        Pose3d camera = new Pose3d(5.0, 4.0, 0.4, Rotation3d.ZERO);
        Pose3d theirs = TAGS.get(0).getPose().transformBy(turn);
        Transform3d placed = new Transform3d(camera, theirs);
        var frame =
                new FrameObservation(
                        1.0, true, new Transform3d(camera.getTranslation(), camera.getRotation()), 0.3);
        var tag = new TagObservation(0, 1, placed, placed, 0.0, true);
        assertTrue(TagMapCheck.sample(field(TAGS), frame, tag).orElseThrow().wrong());
    }

    /** With tags solved from the image, noise at a few meters hides a few centimeters. */
    @Test
    void aFewCentimetersAreNotSeenInSingleTargetMode() {
        drive(shifted(0.03, 0.03), 1, 2);
        assertEquals(TagMapCheck.WINDOW, check.sampleCount(), "the tags were judged");
        assertFalse(check.isMismatched());
    }

    @Test
    void aTagOnlyTheCameraKnowsCountsAsWrong() {
        drive(UnaryOperator.identity(), 21, 22);
        assertTrue(check.isMismatched());
        assertEquals(Set.of(21, 22), check.wrongTags());
        assertTrue(Double.isNaN(check.medianErrorMeters()));
    }

    @Test
    void oneBadFrameIsNotEnough() {
        drive(UnaryOperator.identity(), 1, 2);
        check.update(frame(new Pose3d(5.0, 4.0, 0.4, Rotation3d.ZERO), shifted(3.0, 0.0), 1, 2));
        assertFalse(check.isMismatched());
    }

    @Test
    void theVerdictStaysWithNoTagsInViewAndClearsOnceTheMapIsFixed() {
        drive(shifted(1.0, 0.0), 1, 2);
        check.update(new VisionIOInputs());
        assertTrue(check.isMismatched());
        drive(UnaryOperator.identity(), 1, 2);
        assertFalse(check.isMismatched());
        assertTrue(check.wrongTags().isEmpty());
    }

    @Test
    void visionNamesTheCameraWithTheWrongMapAndLeavesTheOtherAlone() {
        Pose3d camera = new Pose3d(5.0, 4.0, 0.4, Rotation3d.ZERO);
        VisionConsumer noDrive =
                new VisionConsumer() {
                    @Override
                    public void addVisionMeasurement(
                            Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

                    @Override
                    public Rotation2d getRotation() {
                        return Rotation2d.ZERO;
                    }
                };
        AtomicReference<UnaryOperator<Pose3d>> firstMap = new AtomicReference<>(shifted(1.0, 0.0));
        Vision vision =
                new Vision(
                        noDrive,
                        field(TAGS),
                        Set.of(),
                        VisionParams.defaults(),
                        List.of(
                                new CameraConfig("tag-map-wrong", Transform3d.ZERO),
                                new CameraConfig("tag-map-right", Transform3d.ZERO)),
                        scripted(camera, pose -> firstMap.get().apply(pose)),
                        scripted(camera, UnaryOperator.identity()));
        assertEquals("", vision.tagMapText(0));
        for (int i = 0; i < 20; i++) {
            vision.periodic();
        }
        assertTrue(vision.tagMapText(0).contains("tag-map-wrong"), vision.tagMapText(0));
        assertTrue(vision.tagMapText(0).contains("[1, 2]"), vision.tagMapText(0));
        assertEquals("", vision.tagMapText(1));

        // What people see: the alert, with that text, and the count in the match summary.
        String text = vision.tagMapText(0);
        assertTrue(isAlertOn(text));
        assertTrue(Arrays.stream(AlertSim.getActive()).noneMatch(alert -> alert.text.isEmpty()));
        LogCapture.countAlerts();
        String summary = MatchSummary.shared().toJson();
        assertTrue(summary.contains("\"Vision/tag-map-wrong/TagMap\":"), summary);
        assertFalse(summary.contains("\"Vision/tag-map-right/TagMap\":"), summary);

        // The right map is uploaded: the alert goes away.
        firstMap.set(UnaryOperator.identity());
        for (int i = 0; i < 40; i++) {
            vision.periodic();
        }
        assertEquals("", vision.tagMapText(0));
        assertFalse(isAlertOn(text));
    }

    /** One tag straight ahead, {@code meters} away and {@code offBy} meters from where the map has it. */
    private static Optional<TagMapCheck.Sample> tagSeen(
            double meters, double offBy, boolean fromImage, boolean multitag, boolean used) {
        Pose3d camera = new Pose3d(8.0 - meters - offBy, 3.5, 0.5, Rotation3d.ZERO);
        Transform3d seen = new Transform3d(new Translation3d(meters, 0.0, 0.0), FACING_BACK);
        Transform3d other =
                new Transform3d(new Translation3d(meters + 0.1, 0.0, 0.0), new Rotation3d(0.0, 0.0, 2.6));
        var frame =
                new FrameObservation(
                        1.0, multitag, new Transform3d(camera.getTranslation(), camera.getRotation()), 0.3);
        return TagMapCheck.sample(
                field(TAGS), frame, new TagObservation(0, 1, seen, fromImage ? other : seen, 0.1, used));
    }

    @Test
    void onlyATagTheMultiTagSolveUsedIsJudged() {
        assertTrue(tagSeen(2.0, 0.0, false, true, true).isPresent());
        assertTrue(tagSeen(2.0, 0.0, false, true, false).isEmpty());
        assertTrue(tagSeen(2.0, 0.0, false, false, true).isEmpty());
        assertTrue(tagSeen(0.0, 0.0, false, true, true).isEmpty(), "no distance: an empty reading");
    }

    /** One frame near enough to compare must not speak for another of the same loop that is not. */
    @Test
    void eachFrameOfALoopIsCheckedOnItsOwn() {
        var near = new FrameObservation(1.0, true, Transform3d.ZERO, 0.3);
        var far = new FrameObservation(1.02, true, Transform3d.ZERO, 0.3);
        var close = new Transform3d(2.0, 0.0, 0.0, Rotation3d.ZERO);
        var away = new Transform3d(6.0, 0.0, 0.0, Rotation3d.ZERO);
        VisionIOInputs inputs = new VisionIOInputs();
        inputs.frames = new FrameObservation[] {near, far};
        inputs.tags =
                new TagObservation[] {
                    new TagObservation(0, TAGS.get(0).getID(), close, close.plus(close), 0.1, true),
                    new TagObservation(1, TAGS.get(0).getID(), away, away.plus(close), 0.1, true)
                };
        check.update(inputs);
        assertFalse(check.isUnchecked(near.timestamp()));
        assertTrue(check.isUnchecked(far.timestamp()));
        check.update(new VisionIOInputs());
        assertFalse(check.isUnchecked(far.timestamp()), "only the last loop counts");
    }

    /** Far tags solved from the image are too noisy to judge; placed from the map they are exact. */
    @Test
    void aFarTagIsJudgedOnlyWhenItWasPlacedFromTheMap() {
        assertTrue(tagSeen(4.9, 0.0, true, true, true).isPresent());
        assertTrue(tagSeen(5.1, 0.0, true, true, true).isEmpty());
        assertFalse(tagSeen(7.0, 0.0, false, true, true).orElseThrow().wrong());
    }

    /** 0.3 m plus a tenth of the distance. */
    @Test
    void theLimitForATagSolvedFromTheImageGrowsWithDistance() {
        assertFalse(tagSeen(1.0, 0.35, true, true, true).orElseThrow().wrong());
        assertTrue(tagSeen(1.0, 0.45, true, true, true).orElseThrow().wrong());
        assertFalse(tagSeen(4.0, 0.65, true, true, true).orElseThrow().wrong());
        assertTrue(tagSeen(4.0, 0.75, true, true, true).orElseThrow().wrong());
    }

    private static boolean isAlertOn(String text) {
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.text.equals(text));
    }

    private VisionIO scripted(Pose3d camera, UnaryOperator<Pose3d> theirMap) {
        return new VisionIO() {
            @Override
            public void updateInputs(VisionIOInputs inputs) {
                VisionIOInputs next = frame(camera, theirMap, 1, 2);
                inputs.connected = true;
                inputs.frames = next.frames;
                inputs.tags = next.tags;
            }
        };
    }

    @Test
    void singleTagFramesAndBadNumbersSayNothing() {
        VisionIOInputs inputs = new VisionIOInputs();
        Transform3d seen = new Transform3d(new Translation3d(2.0, 0.0, 0.0), FACING_BACK);
        Transform3d broken =
                new Transform3d(new Translation3d(Double.NaN, 0.0, 0.0), Rotation3d.ZERO);
        inputs.frames =
                new FrameObservation[] {
                    new FrameObservation(1.0, false, Transform3d.ZERO, 0.0),
                    new FrameObservation(1.0, true, broken, 0.0)
                };
        inputs.tags =
                new TagObservation[] {
                    new TagObservation(0, 1, seen, seen, 0.1, false),
                    new TagObservation(1, 1, seen, seen, 0.1, true),
                    new TagObservation(1, 2, broken, broken, 0.1, true),
                    new TagObservation(5, 2, seen, seen, 0.1, true)
                };
        check.update(inputs);
        assertEquals(0, check.sampleCount());
    }

    /** Two tags a frame placed from the coprocessor's map, both right or both wrong. */
    private void exactFrames(int count, boolean wrong) {
        singleTarget = false;
        Pose3d camera = new Pose3d(5.0, 4.0, 0.4, Rotation3d.ZERO);
        for (int i = 0; i < count; i++) {
            check.update(frame(camera, wrong ? shifted(1.0, 0.0) : UnaryOperator.identity(), 1, 2));
        }
    }

    @Test
    void aVerdictNeedsTwentySightings() {
        exactFrames(9, true);
        assertEquals(18, check.sampleCount());
        assertFalse(check.isMismatched());
        exactFrames(1, true);
        assertTrue(check.isMismatched());
    }

    /** More than half of the last 50 sightings, so a fixed map is believed within seconds. */
    @Test
    void theVerdictIsThatOfMostOfTheLastFiftySightings() {
        exactFrames(12, true);
        exactFrames(12, false);
        assertEquals(48, check.sampleCount());
        assertFalse(check.isMismatched(), "24 of 48 is not most");
        exactFrames(1, true);
        assertEquals(50, check.sampleCount());
        assertTrue(check.isMismatched(), "26 of 50, and right ones among them");
        exactFrames(1, false);
        assertEquals(50, check.sampleCount(), "the oldest two are dropped");
        assertFalse(check.isMismatched(), "24 of 50");
    }

    @Test
    void onlyTheTagsThatDisagreeAreNamed() {
        singleTarget = false;
        Pose3d camera = new Pose3d(5.0, 4.0, 0.4, Rotation3d.ZERO);
        // Tag 2 alone was moved, on a map that is right about tag 1.
        UnaryOperator<Pose3d> tag2Moved =
                pose -> pose.getY() == 4.5 ? shifted(0.0, 0.5).apply(pose) : pose;
        for (int i = 0; i < 20; i++) {
            check.update(frame(camera, tag2Moved, 1, 2));
        }
        assertEquals(Set.of(2), check.wrongTags());
    }

    @Test
    void theErrorShownIsTheMiddleOneOfThoseThatHaveOne() {
        singleTarget = false;
        Pose3d camera = new Pose3d(5.0, 4.0, 0.4, Rotation3d.ZERO);
        for (double offBy : new double[] {0.9, 0.1, 0.4}) {
            check.update(frame(camera, shifted(offBy, 0.0), 1));
        }
        assertEquals(0.4, check.medianErrorMeters(), 1e-9);
        // Tags the robot's map does not have are off by no known distance.
        check.update(frame(camera, UnaryOperator.identity(), 21));
        check.update(frame(camera, UnaryOperator.identity(), 22));
        assertEquals(5, check.sampleCount());
        assertEquals(0.4, check.medianErrorMeters(), 1e-9);
    }

    /** 2 cm and 1 degree, written out: beyond rounding, and enough to notice a remeasured tag. */
    @Test
    void theLimitsForATagPlacedFromTheMap() {
        assertFalse(tagSeen(2.0, 0.019, false, true, true).orElseThrow().wrong());
        assertTrue(tagSeen(2.0, 0.021, false, true, true).orElseThrow().wrong());

        Pose3d camera = new Pose3d(5.0, 4.0, 0.4, Rotation3d.ZERO);
        for (double degrees : new double[] {-1.1, -0.9, 0.9, 1.1}) {
            Pose3d theirs =
                    TAGS.get(0)
                            .getPose()
                            .transformBy(
                                    new Transform3d(
                                            Translation3d.ZERO,
                                            new Rotation3d(0.0, 0.0, Math.toRadians(degrees))));
            Transform3d placed = new Transform3d(camera, theirs);
            var frame =
                    new FrameObservation(
                            1.0, true, new Transform3d(camera.getTranslation(), camera.getRotation()), 0.3);
            var tag = new TagObservation(0, 1, placed, placed, 0.0, true);
            assertEquals(
                    Math.abs(degrees) > 1.0,
                    TagMapCheck.sample(field(TAGS), frame, tag).orElseThrow().wrong(),
                    degrees + " degrees");
        }
    }

    /** For a tag solved from the image: 5 m at most, and 0.3 m plus a tenth of the distance. */
    @Test
    void theLimitsForATagSolvedFromTheImage() {
        assertTrue(tagSeen(5.0, 0.0, true, true, true).isPresent());
        assertTrue(tagSeen(5.01, 0.0, true, true, true).isEmpty());
        for (double meters : new double[] {1.0, 2.0, 4.0}) {
            double limit = 0.3 + 0.1 * meters;
            assertFalse(tagSeen(meters, limit - 0.01, true, true, true).orElseThrow().wrong());
            assertTrue(tagSeen(meters, limit + 0.01, true, true, true).orElseThrow().wrong());
        }
    }

    /** One bad index from a camera must not stop the robot code. */
    @Test
    void aTagOfNoFrameIsPassedOver() {
        Transform3d seen = new Transform3d(new Translation3d(2.0, 0.0, 0.0), FACING_BACK);
        VisionIOInputs inputs = frame(new Pose3d(6.0, 3.5, 0.5, Rotation3d.ZERO), UnaryOperator.identity(), 1);
        inputs.tags =
                new TagObservation[] {
                    new TagObservation(-1, 1, seen, seen, 0.1, true),
                    new TagObservation(1, 1, seen, seen, 0.1, true),
                    inputs.tags[0]
                };
        check.update(inputs);
        assertEquals(1, check.sampleCount());
    }

    /** A camera place that is not a number says nothing, neither right nor wrong. */
    @Test
    void aFrameWithoutARealCameraPlaceSaysNothing() {
        Transform3d seen = new Transform3d(new Translation3d(2.0, 0.0, 0.0), FACING_BACK);
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY}) {
            var frame =
                    new FrameObservation(
                            1.0, true, new Transform3d(new Translation3d(bad, 3.5, 0.5), Rotation3d.ZERO), 0.3);
            assertTrue(
                    TagMapCheck.sample(field(TAGS), frame, new TagObservation(0, 1, seen, seen, 0.1, true))
                            .isEmpty());
        }
    }
}
