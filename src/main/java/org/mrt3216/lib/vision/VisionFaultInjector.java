// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.mrt3216.lib.vision.VisionIO.FrameObservation;
import org.mrt3216.lib.vision.VisionIO.TagObservation;
import org.mrt3216.lib.vision.VisionIO.VisionIOInputs;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Makes one simulated camera fail on purpose, so a test or a sim run can show the fusion survives
 * it: dropped frames (a rate, or a time window), extra latency, noise on the tag and camera
 * poses, and a fully disconnected camera.
 *
 * <p>Everything is off by default and does nothing until set. Pure: the random numbers come from a
 * seeded generator and time comes from the caller, so a test is exactly repeatable. Used by {@link
 * VisionIOPhotonVisionSim}; never applies to a real camera. The idea is from YALL's vision sim
 * fault injection (MIT); this is our own code.
 */
public final class VisionFaultInjector {
    private static final VisionIO.TargetObservation NO_TARGET =
            new VisionIO.TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);

    private final Random random;

    /** The target in the last frame that got through, and that frame's time (NaN before the first). */
    private boolean keptHasTarget = false;

    private VisionIO.TargetObservation keptTarget = NO_TARGET;
    private double keptFrameTimestamp = Double.NaN;

    private boolean disconnected = false;
    private double dropRate = 0.0;
    private double dropWindowStart = Double.NaN;
    private double dropWindowEnd = Double.NaN;
    private double extraLatencySecs = 0.0;
    private double translationNoiseMeters = 0.0;
    private double rotationNoiseRad = 0.0;

    public VisionFaultInjector() {
        this(1L);
    }

    public VisionFaultInjector(long seed) {
        this.random = new Random(seed);
    }

    /** The camera reports not connected and sends nothing. */
    public VisionFaultInjector setDisconnected(boolean disconnected) {
        this.disconnected = disconnected;
        return this;
    }

    /** Drops each frame with this probability, 0 (none) to 1 (all). */
    public VisionFaultInjector setDropRate(double rate) {
        this.dropRate = Math.max(0.0, Math.min(1.0, rate));
        return this;
    }

    /** Drops every frame captured from {@code start} to {@code end}, seconds, robot time base. */
    public VisionFaultInjector setDropWindow(double start, double end) {
        this.dropWindowStart = start;
        this.dropWindowEnd = end;
        return this;
    }

    /** Removes the drop window. */
    public VisionFaultInjector clearDropWindow() {
        this.dropWindowStart = Double.NaN;
        this.dropWindowEnd = Double.NaN;
        return this;
    }

    /**
     * Makes frames arrive late: their capture timestamps move earlier by this much, as if the
     * camera took longer to deliver them.
     */
    public VisionFaultInjector setExtraLatencySecs(double secs) {
        this.extraLatencySecs = Math.max(0.0, secs);
        return this;
    }

    /** Adds zero-mean Gaussian noise (standard deviations) to every pose the camera reports. */
    public VisionFaultInjector setNoise(double translationMeters, double rotationRad) {
        this.translationNoiseMeters = Math.max(0.0, translationMeters);
        this.rotationNoiseRad = Math.max(0.0, rotationRad);
        return this;
    }

    /** True when any fault is set. */
    public boolean isActive() {
        return disconnected
                || dropRate > 0.0
                || !Double.isNaN(dropWindowStart)
                || extraLatencySecs > 0.0
                || translationNoiseMeters > 0.0
                || rotationNoiseRad > 0.0;
    }

    /** Turns every fault off. */
    public void clear() {
        disconnected = false;
        dropRate = 0.0;
        clearDropWindow();
        extraLatencySecs = 0.0;
        translationNoiseMeters = 0.0;
        rotationNoiseRad = 0.0;
    }

    /** Applies the faults to this loop's inputs, in place. */
    public void apply(VisionIOInputs inputs) {
        if (!isActive()) {
            if (inputs.frames.length > 0) {
                keepTarget(inputs, inputs.frames[inputs.frames.length - 1].timestamp());
            }
            return;
        }
        if (disconnected) {
            inputs.connected = false;
            clearKeptTarget();
            inputs.hasTarget = keptHasTarget;
            inputs.latestTargetObservation = keptTarget;
            inputs.frames = new FrameObservation[0];
            inputs.tags = new TagObservation[0];
            inputs.robotPoses = new VisionIO.RobotPoseObservation[0];
            inputs.robotPoseTagIds = new int[0];
            return;
        }

        // Frames first: keep some, remember where each kept frame lands, then fix the tag indexes.
        int[] newIndex = new int[inputs.frames.length];
        List<FrameObservation> keptFrames = new ArrayList<>();
        for (int i = 0; i < inputs.frames.length; i++) {
            FrameObservation frame = inputs.frames[i];
            if (isDropped(frame.timestamp())) {
                newIndex[i] = -1;
                continue;
            }
            newIndex[i] = keptFrames.size();
            keptFrames.add(
                    new FrameObservation(
                            frame.timestamp() - extraLatencySecs,
                            frame.hasMultitag(),
                            frame.hasMultitag() ? noisy(frame.fieldToCamera()) : frame.fieldToCamera(),
                            frame.multitagReprojectionError()));
        }
        List<TagObservation> keptTags = new ArrayList<>();
        for (TagObservation tag : inputs.tags) {
            int index = tag.frameIndex();
            if (index < 0 || index >= newIndex.length || newIndex[index] < 0) {
                continue;
            }
            keptTags.add(
                    new TagObservation(
                            newIndex[index],
                            tag.id(),
                            noisy(tag.bestCameraToTarget()),
                            noisy(tag.altCameraToTarget()),
                            tag.ambiguity(),
                            tag.usedInMultitag()));
        }
        dropTarget(inputs, newIndex);
        inputs.frames = keptFrames.toArray(new FrameObservation[0]);
        inputs.tags = keptTags.toArray(new TagObservation[0]);
        // A real camera's solved robot poses (Limelight) don't exist on the PhotonVision sim path,
        // so they are left alone.
    }

    /**
     * The camera IO took the target from the newest frame. If that frame is dropped, put back what
     * the last frame that got through shows, until it is too old to aim with.
     */
    private void dropTarget(VisionIOInputs inputs, int[] newIndex) {
        if (inputs.frames.length == 0) {
            return; // no new frame, so the target is still what the last loop left
        }
        int newest = inputs.frames.length - 1;
        double newestTimestamp = inputs.frames[newest].timestamp();
        if (newIndex[newest] >= 0) {
            keepTarget(inputs, newestTimestamp);
            return;
        }
        for (int i = 0; i < newest; i++) {
            if (newIndex[i] >= 0) {
                keepTargetOfFrame(inputs, i);
            }
        }
        if (!(newestTimestamp - keptFrameTimestamp <= VisionIOPhotonVision.TARGET_TIMEOUT_SECS)) {
            clearKeptTarget(); // also when no frame ever got through
        }
        inputs.hasTarget = keptHasTarget;
        inputs.latestTargetObservation = keptTarget;
    }

    private void keepTarget(VisionIOInputs inputs, double timestamp) {
        keptHasTarget = inputs.hasTarget;
        keptTarget = inputs.latestTargetObservation;
        keptFrameTimestamp = timestamp;
    }

    /**
     * As {@link #keepTarget}, for a frame that was not the newest. The IO reports no target for
     * those, so it is worked out from the frame's best tag, which comes first; without one the frame
     * shows no target.
     */
    private void keepTargetOfFrame(VisionIOInputs inputs, int frameIndex) {
        clearKeptTarget();
        keptFrameTimestamp = inputs.frames[frameIndex].timestamp();
        for (TagObservation tag : inputs.tags) {
            if (tag.frameIndex() == frameIndex) {
                keptHasTarget = true;
                keptTarget = targetAt(tag.bestCameraToTarget().getTranslation());
                return;
            }
        }
    }

    /** The angles PhotonVision gives a target at this place: right and up are positive. */
    static VisionIO.TargetObservation targetAt(Translation3d fromCamera) {
        double x = fromCamera.getX();
        double y = fromCamera.getY();
        return new VisionIO.TargetObservation(
                new Rotation2d(-Math.atan2(y, x)),
                new Rotation2d(Math.atan2(fromCamera.getZ(), Math.hypot(x, y))));
    }

    private void clearKeptTarget() {
        keptHasTarget = false;
        keptTarget = NO_TARGET;
    }

    private boolean isDropped(double timestamp) {
        if (!Double.isNaN(dropWindowStart)
                && timestamp >= dropWindowStart
                && timestamp <= dropWindowEnd) {
            return true;
        }
        return dropRate > 0.0 && random.nextDouble() < dropRate;
    }

    private Transform3d noisy(Transform3d transform) {
        if (translationNoiseMeters == 0.0 && rotationNoiseRad == 0.0) {
            return transform;
        }
        Translation3d t = transform.getTranslation();
        Rotation3d r = transform.getRotation();
        return new Transform3d(
                new Translation3d(
                        t.getX() + gaussian(translationNoiseMeters),
                        t.getY() + gaussian(translationNoiseMeters),
                        t.getZ() + gaussian(translationNoiseMeters)),
                new Rotation3d(
                        r.getX() + gaussian(rotationNoiseRad),
                        r.getY() + gaussian(rotationNoiseRad),
                        r.getZ() + gaussian(rotationNoiseRad)));
    }

    private double gaussian(double standardDeviation) {
        return standardDeviation == 0.0 ? 0.0 : random.nextGaussian() * standardDeviation;
    }
}
