// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.nio.file.Path;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.regex.Pattern;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * The AprilTag map vision uses: the official field layout, or a practice map measured on our own
 * practice field and saved under {@code src/main/deploy/apriltags/}.
 *
 * <p>Safety rule: a practice map must never steer the robot on a real field. Once the robot is
 * connected to a field (FMS attached) while a practice map is loaded, {@link #gate} stops passing
 * vision poses to the drive until the code restarts, and the robot raises a high
 * alert. Odometry keeps
 * working; only vision corrections stop. Vision cannot switch maps while running, because the map
 * is handed to vision once at start-up.
 *
 * @param field the layout vision and drive-to-tag commands use
 * @param name the map's name, logged under {@code Vision/TagMap/Name}
 * @param practice true when a practice map from the deploy folder is loaded
 * @param loadError why the practice map could not be loaded (the official map is used instead)
 */
public record TagMap(Field field, String name, boolean practice, Optional<String> loadError) {
    /** Deploy subfolder that holds practice maps. */
    public static final String FOLDER = "apriltags";

    /** A plain file name in {@link #FOLDER}: no folders, no "..", ends in .json. */
    private static final Pattern FILE_NAME = Pattern.compile("[A-Za-z0-9_-][A-Za-z0-9._-]*\\.json");

    /**
     * Picks the map for this run.
     *
     * @param practiceFile file name under {@code deploy/apriltags/}, or blank for the official map
     * @param deployDir the robot's deploy folder
     * @param official the official layout, used when no practice map is set or it fails to load
     * @param officialName name to log for the official layout
     */
    public static TagMap load(
            String practiceFile, Path deployDir, Field official, String officialName) {
        if (practiceFile == null || practiceFile.isBlank()) {
            return new TagMap(official, officialName, false, Optional.empty());
        }
        if (!FILE_NAME.matcher(practiceFile).matches() || practiceFile.contains("..")) {
            return fallback(
                    official,
                    officialName,
                    "\"" + practiceFile + "\" is not a plain .json file name in deploy/" + FOLDER);
        }
        try {
            // Inside the try: a bad file name (InvalidPathException) also falls back.
            Path file = deployDir.resolve(FOLDER).resolve(practiceFile);
            Field field = Field.loadFromFile(file);
            if (!field.hasTags() || field.getTags().isEmpty()) {
                return fallback(official, officialName, practiceFile + " has no tags");
            }
            if (!isPositiveFinite(field.getFieldLength())
                    || !isPositiveFinite(field.getFieldWidth())) {
                return fallback(official, officialName, practiceFile + " has no field size");
            }
            return new TagMap(field, practiceFile, true, Optional.empty());
        } catch (Exception e) {
            return fallback(
                    official, officialName, "could not load " + practiceFile + ": " + e.getMessage());
        }
    }

    private static boolean isPositiveFinite(double value) {
        return value > 0.0 && Double.isFinite(value);
    }

    private static TagMap fallback(Field official, String officialName, String reason) {
        return new TagMap(official, officialName, false, Optional.of(reason));
    }

    /**
     * True when a practice map was asked for, whether or not it loaded. When it failed to load the
     * robot code falls back to the official map, but the coprocessors may still hold the practice
     * layout, so it is treated as practice all the same.
     */
    public boolean practiceConfigured() {
        return practice || loadError.isPresent();
    }

    /**
     * True when vision poses must not reach the drive (and drive-to-tag must not run): a practice
     * map on a real field, or a practice map that failed to load, anywhere. A failed load leaves the
     * code on the official layout while the cameras may report positions from the practice one, so
     * neither can be trusted until the setting is fixed.
     */
    public boolean fusionBlocked(boolean fmsAttached) {
        return loadError.isPresent() || (practice && fmsAttached);
    }

    /**
     * Wraps the drive so vision poses and heading corrections are dropped while {@code blocked} is
     * true. Heading and turn rate still come from the drive, so vision's logging and checks keep
     * running.
     *
     * <p>{@code blocked} is also called every time vision reads the heading or turn rate, which
     * {@link Vision} does once per loop, so an interlock wired only through this wrapper still sees
     * the field connection every loop.
     *
     * <p>{@code Vision/Summary/FusedCount} counts the measurements vision accepted. This wrapper
     * logs, once per loop for the previous loop, {@code Vision/TagMap/ForwardedThisLoop} (reached
     * the drive) and {@code Vision/TagMap/DroppedThisLoop} (accepted but dropped here); the two add
     * up to {@code FusedCount}.
     */
    public static Gate gate(VisionConsumer drive, BooleanSupplier blocked) {
        return new Gate(drive, blocked);
    }

    /** The wrapper {@link #gate} returns. */
    public static final class Gate implements VisionConsumer {
        private final VisionConsumer drive;
        private final BooleanSupplier blocked;
        private long droppedTotal = 0;
        private long forwardedTotal = 0;
        private int droppedThisLoop = 0;
        private int forwardedThisLoop = 0;

        private Gate(VisionConsumer drive, BooleanSupplier blocked) {
            this.drive = drive;
            this.blocked = blocked;
        }

        /** Measurements dropped here since start-up. */
        public long droppedTotal() {
            return droppedTotal;
        }

        /** Measurements passed on to the drive since start-up. */
        public long forwardedTotal() {
            return forwardedTotal;
        }

        @Override
        public void addVisionMeasurement(
                Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
            if (blocked.getAsBoolean()) {
                droppedTotal++;
                droppedThisLoop++;
            } else {
                forwardedTotal++;
                forwardedThisLoop++;
                drive.addVisionMeasurement(visionRobotPose, timestampSeconds, stdDevs);
            }
        }

        @Override
        public Rotation2d getRotation() {
            blocked.getAsBoolean(); // polled every loop
            // Vision reads the heading once at the start of each loop: log the previous loop.
            Logger.recordOutput("Vision/TagMap/ForwardedThisLoop", forwardedThisLoop);
            Logger.recordOutput("Vision/TagMap/DroppedThisLoop", droppedThisLoop);
            forwardedThisLoop = 0;
            droppedThisLoop = 0;
            return drive.getRotation();
        }

        /** A wrong tag map gives a wrong heading too, so not while blocked. */
        @Override
        public Optional<HeadingControl> headingControl() {
            return drive.headingControl().map(this::unlessBlocked);
        }

        private HeadingControl unlessBlocked(HeadingControl control) {
            return new HeadingControl() {
                @Override
                public boolean turnHeading(Rotation2d by) {
                    return !blocked.getAsBoolean() && control.turnHeading(by);
                }

                @Override
                public void confirmHeading() {
                    if (!blocked.getAsBoolean()) {
                        control.confirmHeading();
                    }
                }

                @Override
                public HeadingSource headingSource() {
                    return control.headingSource();
                }

                @Override
                public boolean mayTurnHeading() {
                    return !blocked.getAsBoolean() && control.mayTurnHeading();
                }

                @Override
                public int headingSetCount() {
                    return control.headingSetCount();
                }

                @Override
                public int headingSetByDriverCount() {
                    return control.headingSetByDriverCount();
                }
            };
        }

        @Override
        public Optional<Rotation2d> headingAt(double timestampSeconds) {
            return drive.headingAt(timestampSeconds);
        }

        @Override
        public double yawRateRadPerSec() {
            blocked.getAsBoolean(); // polled every loop
            return drive.yawRateRadPerSec();
        }

        @Override
        public double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
            return drive.maxAbsYawRateBetween(startSeconds, endSeconds);
        }
    }
}
