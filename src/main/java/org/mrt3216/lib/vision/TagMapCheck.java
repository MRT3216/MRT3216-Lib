// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.HashSet;
import java.util.Optional;
import java.util.Set;
import java.util.TreeSet;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Notices a PhotonVision camera whose own tag map is not the robot's, for one camera.
 *
 * <p>The coprocessor solves multi-tag poses with the map uploaded to it, and PhotonVision gives
 * robot code no way to read that map. But each multi-tag frame carries both the camera's place on
 * the field and each used tag's place from the camera. Put together they say where the coprocessor
 * believes the tag is, which must be where the robot's map has it. Neither the gyro nor the camera
 * mount matters here.
 *
 * <p>How small a difference shows depends on a PhotonVision setting. By default a used tag's place is
 * worked out from the coprocessor's map, so there is no noise and {@link #EXACT_LIMIT_METERS} is
 * enough. With "Always Do Single-Target Estimation" on it is solved from the image alone, both of
 * its solutions differ, and only differences of about half a meter and more can be told from noise.
 *
 * <p>It says nothing until the camera has seen two or more tags, and only knows the tags seen so far.
 * A Limelight sends no camera-relative tag poses, so it is not checked.
 *
 * <p>Pure math on logged inputs, so it is unit tested and replays exactly.
 */
public final class TagMapCheck {
    /** Tag sightings kept, and the fewest that give a verdict. */
    static final int WINDOW = 50;

    static final int MIN_SAMPLES = 20;

    /** Largest difference for a tag placed from the coprocessor's own map, meters and radians. */
    static final double EXACT_LIMIT_METERS = 0.02;

    static final double EXACT_LIMIT_RAD = Math.toRadians(1.0);

    /** For tags solved from the image: farther ones are too noisy to judge a map by, meters. */
    private static final double MAX_DISTANCE_METERS = 5.0;

    /** Largest difference put down to a noisy solve: a fixed part plus a part of the distance. */
    private static final double BASE_LIMIT_METERS = 0.3;

    private static final double LIMIT_PER_METER = 0.1;

    /** One tag sighting: how far apart the maps put the tag, and whether that is too far. */
    record Sample(int tagId, double errorMeters, boolean wrong) {}

    private final Field field;
    private final Deque<Sample> samples = new ArrayDeque<>();

    /** The last loop's multi-tag frames of which no tag could be compared, by capture time. */
    private final Set<Double> unchecked = new HashSet<>();

    /** @param field the tag map the robot code uses */
    public TagMapCheck(Field field) {
        this.field = field;
    }

    /** Adds every multi-tag frame of one loop. */
    public void update(VisionIOInputs inputs) {
        Set<Double> used = new HashSet<>();
        Set<Double> compared = new HashSet<>();
        for (TagObservation tag : inputs.tags) {
            if (tag.frameIndex() < 0 || tag.frameIndex() >= inputs.frames.length) {
                continue;
            }
            FrameObservation frame = inputs.frames[tag.frameIndex()];
            if (frame.hasMultitag() && tag.usedInMultitag()) {
                used.add(frame.timestamp());
            }
            Optional<Sample> sample = sample(field, frame, tag);
            if (sample.isPresent()) {
                compared.add(frame.timestamp());
                samples.addLast(sample.get());
                if (samples.size() > WINDOW) {
                    samples.removeFirst();
                }
            }
        }
        unchecked.clear();
        unchecked.addAll(used);
        unchecked.removeAll(compared);
    }

    /**
     * True when the last {@link #update} could compare no tag of the frame taken at {@code timestamp}: with
     * single-target estimation on, all were too far. That solve may be on a wrong map, however many other
     * frames of the loop were compared.
     */
    boolean isUnchecked(double timestamp) {
        return unchecked.contains(timestamp);
    }

    /** What one tag in a multi-tag frame says about the coprocessor's map; empty when nothing. */
    static Optional<Sample> sample(Field field, FrameObservation frame, TagObservation tag) {
        if (!frame.hasMultitag() || !tag.usedInMultitag()) {
            return Optional.empty();
        }
        double distance = tag.bestCameraToTarget().getTranslation().getNorm();
        // Two equal solutions: not solved from the image, but placed from the coprocessor's map.
        boolean exact =
                tag.bestCameraToTarget()
                                .getTranslation()
                                .getDistance(tag.altCameraToTarget().getTranslation())
                        < 1e-6;
        if (!(distance > 0.0 && (exact || distance <= MAX_DISTANCE_METERS))) {
            return Optional.empty(); // also when it is not a number
        }
        Optional<Pose3d> ours = field.getTagPose(tag.id());
        if (ours.isEmpty()) {
            // The solve used this tag, so the coprocessor's map has it and ours does not.
            return Optional.of(new Sample(tag.id(), Double.NaN, true));
        }
        Pose3d camera =
                new Pose3d(frame.fieldToCamera().getTranslation(), frame.fieldToCamera().getRotation());
        Pose3d theirs = camera.transformBy(tag.bestCameraToTarget());
        double error = theirs.getTranslation().getDistance(ours.get().getTranslation());
        if (!Double.isFinite(error)) {
            return Optional.empty();
        }
        boolean wrong =
                exact
                        ? error > EXACT_LIMIT_METERS
                                || rotationError(ours.get(), theirs) > EXACT_LIMIT_RAD
                        : error > BASE_LIMIT_METERS + LIMIT_PER_METER * distance;
        return Optional.of(new Sample(tag.id(), error, wrong));
    }

    /**
     * How far apart two tags are turned, radians, 0 to pi. Not {@code getAngle}, which runs to 2 pi:
     * PhotonVision's own steps write the rotation of a tag it placed as the other, equal quaternion, so
     * two identical maps would read 360 degrees apart. The rotation vector takes the short way round.
     */
    private static double rotationError(Pose3d ours, Pose3d theirs) {
        return new Transform3d(ours, theirs).getRotation().toVector().norm();
    }

    /** Sightings the verdict is based on. */
    public int sampleCount() {
        return samples.size();
    }

    /**
     * True when most of the recent sightings disagree with the robot's map. It stays true while no
     * tags are in view, and clears only when later sightings agree.
     */
    public boolean isMismatched() {
        long wrong = samples.stream().filter(Sample::wrong).count();
        return samples.size() >= MIN_SAMPLES && 2 * wrong > samples.size();
    }

    /** The tags that disagree, in order, for the alert. */
    public Set<Integer> wrongTags() {
        Set<Integer> tags = new TreeSet<>();
        samples.stream().filter(Sample::wrong).forEach(sample -> tags.add(sample.tagId()));
        return tags;
    }

    /** Median distance between the two maps' tag positions, meters; NaN with no sightings. */
    public double medianErrorMeters() {
        double[] errors =
                samples.stream().mapToDouble(Sample::errorMeters).filter(Double::isFinite).sorted().toArray();
        return errors.length == 0 ? Double.NaN : errors[errors.length / 2];
    }
}
