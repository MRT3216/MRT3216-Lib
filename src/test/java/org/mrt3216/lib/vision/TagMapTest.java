// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.vision.TagTestFields.OFFICIAL_FIELD;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

class TagMapTest {
    private static final Path DEPLOY = Path.of("src/test/resources");
    private static final Field OFFICIAL = OFFICIAL_FIELD;

    @Test
    void blankSettingUsesTheOfficialMap() {
        TagMap map = TagMap.load("", DEPLOY, OFFICIAL, "official");
        assertSame(OFFICIAL, map.field());
        assertFalse(map.practice());
        assertTrue(map.loadError().isEmpty());
    }

    @Test
    void examplePracticeMapLoads() {
        TagMap map = TagMap.load("practice-example.json", DEPLOY, OFFICIAL, "official");
        assertTrue(map.practice(), () -> map.loadError().orElse(""));
        assertEquals(3, map.field().getTags().size());
        assertEquals(6.0, map.field().getFieldLength(), 1e-9);
        assertEquals(4.0, map.field().getFieldWidth(), 1e-9);
        // Tag 3 faces back toward the origin wall (yaw 180 degrees).
        double yaw = map.field().getTagPose(3).orElseThrow().getRotation().getZ();
        assertEquals(Math.PI, Math.abs(yaw), 1e-9);
    }

    @Test
    void missingFileFallsBackToTheOfficialMap() {
        TagMap map = TagMap.load("does-not-exist.json", DEPLOY, OFFICIAL, "official");
        assertSame(OFFICIAL, map.field());
        assertFalse(map.practice());
        assertTrue(map.loadError().isPresent());
    }

    @Test
    void invalidFileNameFallsBackToTheOfficialMap() {
        TagMap map = TagMap.load("bad\u0000name.json", DEPLOY, OFFICIAL, "official");
        assertSame(OFFICIAL, map.field());
        assertTrue(map.loadError().isPresent());
    }

    @Test
    void pathsOutsideTheFolderFallBack(@TempDir Path deploy) throws IOException {
        // Real, valid maps sit at every target, so only the file-name rule can reject them.
        Path folder = deploy.resolve(TagMap.FOLDER);
        Files.createDirectories(folder.resolve("sub"));
        Path example = DEPLOY.resolve(TagMap.FOLDER).resolve("practice-example.json");
        Path outside = deploy.resolve("outside.json");
        Files.copy(example, outside);
        Files.copy(example, folder.resolve("sub").resolve("practice.json"));
        Files.copy(example, folder.resolve("practice..json"));
        Files.copy(example, folder.resolve("practice.txt"));
        for (String name :
                List.of(
                        "../outside.json",
                        outside.toAbsolutePath().toString(),
                        "sub/practice.json",
                        "sub\\practice.json",
                        "practice..json",
                        "practice.txt")) {
            TagMap map = TagMap.load(name, deploy, OFFICIAL, "official");
            assertSame(OFFICIAL, map.field(), name);
            assertTrue(map.loadError().isPresent(), name);
        }
    }

    @Test
    void badFieldSizeFallsBackToTheOfficialMap(@TempDir Path deploy) throws IOException {
        Files.createDirectories(deploy.resolve(TagMap.FOLDER));
        String example =
                Files.readString(DEPLOY.resolve(TagMap.FOLDER).resolve("practice-example.json"));
        for (String length : List.of("0.0", "-6.0", "1e999")) {
            Files.writeString(
                    deploy.resolve(TagMap.FOLDER).resolve("size.json"),
                    example.replace("\"length\": 6.0", "\"length\": " + length));
            TagMap map = TagMap.load("size.json", deploy, OFFICIAL, "official");
            assertSame(OFFICIAL, map.field(), length);
            assertTrue(map.loadError().isPresent(), length);
        }
    }

    @Test
    void failedPracticeMapBlocksVisionEverywhere() {
        // The code fell back to the official layout, but the coprocessors may still hold the
        // practice one, so nothing from vision can be trusted on or off the field.
        TagMap map = TagMap.load("does-not-exist.json", DEPLOY, OFFICIAL, "official");
        assertTrue(map.practiceConfigured());
        assertTrue(map.fusionBlocked(false));
        assertTrue(map.fusionBlocked(true));
    }

    @Test
    void brokenFileFallsBackToTheOfficialMap(@TempDir Path deploy) throws IOException {
        Files.createDirectories(deploy.resolve(TagMap.FOLDER));
        Files.writeString(deploy.resolve(TagMap.FOLDER).resolve("broken.json"), "{ not json");
        TagMap map = TagMap.load("broken.json", deploy, OFFICIAL, "official");
        assertSame(OFFICIAL, map.field());
        assertTrue(map.loadError().isPresent());
    }

    @Test
    void mapWithoutTagsFallsBackToTheOfficialMap(@TempDir Path deploy) throws IOException {
        Files.createDirectories(deploy.resolve(TagMap.FOLDER));
        Files.writeString(
                deploy.resolve(TagMap.FOLDER).resolve("empty.json"),
                "{\"name\":\"x\",\"season\":\"2027\",\"game\":\"x\",\"program\":\"frc\","
                        + "\"field-dimensions\":{\"length\":6.0,\"width\":4.0}}");
        TagMap map = TagMap.load("empty.json", deploy, OFFICIAL, "official");
        assertSame(OFFICIAL, map.field());
        assertTrue(map.loadError().isPresent());
    }

    @Test
    void onlyAPracticeMapOnARealFieldBlocksVision() {
        TagMap official = new TagMap(OFFICIAL, "official", false, Optional.empty());
        TagMap practice = new TagMap(OFFICIAL, "practice", true, Optional.empty());
        assertFalse(official.fusionBlocked(false));
        assertFalse(official.fusionBlocked(true));
        assertFalse(practice.fusionBlocked(false));
        assertTrue(practice.fusionBlocked(true));
    }

    @Test
    void gateDropsPosesOnlyWhileBlocked() {
        List<Pose2d> received = new ArrayList<>();
        VisionConsumer drive =
                new VisionConsumer() {
                    @Override
                    public void addVisionMeasurement(
                            Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
                        received.add(pose);
                    }

                    @Override
                    public Rotation2d getRotation() {
                        return Rotation2d.fromDegrees(30.0);
                    }

                    @Override
                    public double yawRateRadPerSec() {
                        return 1.5;
                    }

                    @Override
                    public Optional<Rotation2d> headingAt(double timestampSeconds) {
                        return Optional.of(Rotation2d.fromDegrees(timestampSeconds * 10.0));
                    }

                    @Override
                    public double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
                        return endSeconds - startSeconds;
                    }
                };
        AtomicBoolean blocked = new AtomicBoolean(false);
        VisionConsumer gated = TagMap.gate(drive, blocked::get);
        Matrix<N3, N1> stdDevs = VecBuilder.fill(0.1, 0.1, 1.0);

        gated.addVisionMeasurement(new Pose2d(), 1.0, stdDevs);
        blocked.set(true);
        gated.addVisionMeasurement(new Pose2d(), 2.0, stdDevs);
        blocked.set(false);
        gated.addVisionMeasurement(new Pose2d(), 3.0, stdDevs);

        assertEquals(2, received.size());
        // Heading and turn rate pass through even while blocked.
        blocked.set(true);
        assertEquals(30.0, gated.getRotation().getDegrees(), 1e-9);
        assertEquals(1.5, gated.yawRateRadPerSec(), 1e-9);
        assertEquals(42.0, gated.headingAt(4.2).orElseThrow().getDegrees(), 1e-9);
        assertEquals(0.75, gated.maxAbsYawRateBetween(1.25, 2.0), 1e-9);
    }

    @Test
    void anUnsetOrBlankSettingUsesTheOfficialMapUnderItsOwnName() {
        for (String unset : new String[] {null, "", "   "}) {
            TagMap map = TagMap.load(unset, DEPLOY, OFFICIAL, "official");
            assertSame(OFFICIAL, map.field(), "\"" + unset + "\"");
            assertEquals("official", map.name());
            assertEquals(Optional.empty(), map.loadError());
            assertFalse(map.practiceConfigured());
        }
    }

    /** The name in the log says which map vision really uses. */
    @Test
    void theNameIsThatOfTheMapInUse() {
        TagMap practice = TagMap.load("practice-example.json", DEPLOY, OFFICIAL, "official");
        assertEquals("practice-example.json", practice.name());
        assertTrue(practice.practiceConfigured());
        for (String bad : List.of("does-not-exist.json", "../outside.json")) {
            TagMap fallback = TagMap.load(bad, DEPLOY, OFFICIAL, "official");
            assertEquals("official", fallback.name(), bad);
            assertFalse(fallback.practice(), bad);
            assertTrue(fallback.loadError().orElseThrow().contains(bad), "the error names the file");
        }
    }

    @Test
    void aHiddenFileOrOtherExtensionFallsBack(@TempDir Path deploy) throws IOException {
        Path folder = Files.createDirectories(deploy.resolve(TagMap.FOLDER));
        Path example = DEPLOY.resolve(TagMap.FOLDER).resolve("practice-example.json");
        for (String name : List.of(".practice.json", ".json", "practice.fmap", "practice.json.bak")) {
            Files.copy(example, folder.resolve(name));
            TagMap map = TagMap.load(name, deploy, OFFICIAL, "official");
            assertSame(OFFICIAL, map.field(), name);
            assertTrue(map.loadError().isPresent(), name);
        }
    }

    @Test
    void aBadFieldWidthFallsBackToTheOfficialMap(@TempDir Path deploy) throws IOException {
        Path folder = Files.createDirectories(deploy.resolve(TagMap.FOLDER));
        String example =
                Files.readString(DEPLOY.resolve(TagMap.FOLDER).resolve("practice-example.json"));
        assertTrue(example.contains("\"width\": 4.0"));
        for (String width : List.of("0.0", "-4.0", "1e999")) {
            Files.writeString(
                    folder.resolve("size.json"),
                    example.replace("\"width\": 4.0", "\"width\": " + width));
            TagMap map = TagMap.load("size.json", deploy, OFFICIAL, "official");
            assertSame(OFFICIAL, map.field(), width);
            assertTrue(map.loadError().isPresent(), width);
        }
    }

    @Test
    void theGatePassesAMeasurementOnUnchanged() {
        List<Object> received = new ArrayList<>();
        VisionConsumer drive =
                new VisionConsumer() {
                    @Override
                    public void addVisionMeasurement(
                            Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
                        received.addAll(List.of(pose, timestamp, stdDevs));
                    }

                    @Override
                    public Rotation2d getRotation() {
                        return Rotation2d.ZERO;
                    }
                };
        Pose2d pose = new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(30.0));
        Matrix<N3, N1> stdDevs = VecBuilder.fill(0.1, 0.2, Double.POSITIVE_INFINITY);
        TagMap.gate(drive, () -> false).addVisionMeasurement(pose, 1.25, stdDevs);
        assertEquals(List.of(pose, 1.25, stdDevs), received);
    }
}
