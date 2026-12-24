// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Optional;
import java.util.Set;
import java.util.TreeSet;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;

/**
 * Notices a PhotonVision camera whose own tag map is not the robot's, for one camera.
 *
 * <p>The coprocessor solves multi-tag poses with the map uploaded to it, and PhotonVision gives
 * robot code no way to read that map. But each multi-tag frame carries both the camera's place on
 * the field (from the coprocessor's map) and each tag's place from the camera (from the image
 * alone). Put together they say where the coprocessor believes the tag is, which must be where the
 * robot's map has it. Neither the gyro nor the camera mount matters here.
 *
 * <p>It catches a map from another season, a practice map, or a different field origin: differences
 * of about half a meter and more. It <b>cannot</b> see the few centimeters between two versions of
 * the same field, and it says nothing until the camera has seen two or more tags. A Limelight sends
 * no camera-relative tag poses, so it is not checked.
 *
 * <p>Pure math on logged inputs, so it is unit tested and replays exactly.
 */
public final class TagMapCheck {
    /** Tag sightings kept, and the fewest that give a verdict. */
    static final int WINDOW = 50;

    static final int MIN_SAMPLES = 20;

    /** Farther tags are too noisy to judge a map by, meters. */
    private static final double MAX_DISTANCE_METERS = 5.0;

    /** Largest difference put down to a noisy solve: a fixed part plus a part of the distance. */
    private static final double BASE_LIMIT_METERS = 0.3;

    private static final double LIMIT_PER_METER = 0.1;

    /** One tag sighting: how far apart the maps put the tag, and whether that is too far. */
    record Sample(int tagId, double errorMeters, boolean wrong) {}

    private final Field field;
    private final Deque<Sample> samples = new ArrayDeque<>();

    /** @param field the tag map the robot code uses */
    public TagMapCheck(Field field) {
        this.field = field;
    }

    /** Adds every multi-tag frame of one loop. */
    public void update(VisionIOInputs inputs) {
        for (TagObservation tag : inputs.tags) {
            if (tag.frameIndex() < 0 || tag.frameIndex() >= inputs.frames.length) {
                continue;
            }
            sample(field, inputs.frames[tag.frameIndex()], tag)
                    .ifPresent(
                            sample -> {
                                samples.addLast(sample);
                                if (samples.size() > WINDOW) {
                                    samples.removeFirst();
                                }
                            });
        }
    }

    /** What one tag in a multi-tag frame says about the coprocessor's map; empty when nothing. */
    static Optional<Sample> sample(Field field, FrameObservation frame, TagObservation tag) {
        if (!frame.hasMultitag() || !tag.usedInMultitag()) {
            return Optional.empty();
        }
        double distance = tag.bestCameraToTarget().getTranslation().getNorm();
        if (!(distance > 0.0 && distance <= MAX_DISTANCE_METERS)) {
            return Optional.empty(); // also when it is not a number
        }
        Optional<Pose3d> ours = field.getTagPose(tag.id());
        if (ours.isEmpty()) {
            // The solve used this tag, so the coprocessor's map has it and ours does not.
            return Optional.of(new Sample(tag.id(), Double.NaN, true));
        }
        Pose3d camera =
                new Pose3d(frame.fieldToCamera().getTranslation(), frame.fieldToCamera().getRotation());
        double error =
                camera
                        .transformBy(tag.bestCameraToTarget())
                        .getTranslation()
                        .getDistance(ours.get().getTranslation());
        if (!Double.isFinite(error)) {
            return Optional.empty();
        }
        return Optional.of(
                new Sample(tag.id(), error, error > BASE_LIMIT_METERS + LIMIT_PER_METER * distance));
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
