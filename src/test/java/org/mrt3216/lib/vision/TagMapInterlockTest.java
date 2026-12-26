// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.vision.TagTestFields.OFFICIAL_FIELD;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.AlertSim;
import org.wpilib.util.Alert;

/** The field transition: practice map loaded, then the robot connects to a real field. */
class TagMapInterlockTest {
    private static final TagMap PRACTICE =
            TagMap.load(
                    "practice-example.json",
                    Path.of("src/test/resources"),
                    OFFICIAL_FIELD,
                    "official");
    private static final TagMap OFFICIAL =
            new TagMap(OFFICIAL_FIELD, "official", false, Optional.empty());

    private static final class FakeDrive implements VisionConsumer {
        final List<Double> timestamps = new ArrayList<>();

        @Override
        public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
            timestamps.add(timestamp);
        }

        @Override
        public Rotation2d getRotation() {
            return Rotation2d.ZERO;
        }

        @Override
        public double yawRateRadPerSec() {
            return 0.0;
        }
    }

    @Test
    void practiceMapOnARealFieldStopsFusionAndDriveToTag() {
        assertTrue(PRACTICE.practice(), () -> PRACTICE.loadError().orElse(""));
        AtomicBoolean fms = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        FakeDrive drive = new FakeDrive();
        VisionConsumer gated = TagMap.gate(drive, interlock::blocked);
        Matrix<N3, N1> stdDevs = VecBuilder.fill(0.1, 0.1, 1.0);

        // Practice field: both paths use the practice map.
        gated.addVisionMeasurement(new Pose2d(), 1.0, stdDevs);
        assertSame(PRACTICE.field(), interlock.fieldForDriving().orElseThrow());

        // Connected to a real field: fusion stops and drive-to-tag has no target.
        fms.set(true);
        gated.addVisionMeasurement(new Pose2d(), 2.0, stdDevs);
        assertTrue(interlock.fieldForDriving().isEmpty());

        // Field connection drops mid-match: both stay off until the code restarts.
        fms.set(false);
        gated.addVisionMeasurement(new Pose2d(), 3.0, stdDevs);
        assertTrue(interlock.blocked());
        assertTrue(interlock.fieldForDriving().isEmpty());

        assertEquals(List.of(1.0), drive.timestamps);
    }

    /** Other test classes share this JVM's scheduler: start from an empty one. */
    @BeforeEach
    void freshScheduler() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        CommandScheduler.getInstance().getActiveButtonLoop().clear();
    }

    @AfterEach
    void clearScheduler() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().getActiveButtonLoop().clear();
    }

    @Test
    void heldDriveToTagIsCancelledWhenTheFieldConnects() {
        assertTrue(HAL.initialize());
        CommandScheduler scheduler = CommandScheduler.getInstance();
        AtomicBoolean fms = new AtomicBoolean(false);
        AtomicBoolean xHeld = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        // Stands in for DriveToPose, bound the same way RobotContainer binds the X button.
        Command driveToTag = Commands.idle().ignoringDisable(true);
        interlock.guard(new Trigger(xHeld::get)).whileTrue(driveToTag);

        scheduler.run();
        xHeld.set(true);
        scheduler.run();
        assertTrue(driveToTag.isScheduled(), "X held on the practice field drives to the tag");

        fms.set(true);
        scheduler.run();
        assertFalse(driveToTag.isScheduled(), "cancelled while X is still held");

        fms.set(false);
        scheduler.run();
        assertFalse(driveToTag.isScheduled(), "stays off after the field connection drops");

        xHeld.set(false);
        scheduler.run();
        xHeld.set(true);
        scheduler.run();
        assertFalse(driveToTag.isScheduled(), "a fresh press cannot start it again");
    }

    @Test
    void fieldConnectionBetweenPressesStillTrips() {
        assertTrue(HAL.initialize());
        CommandScheduler scheduler = CommandScheduler.getInstance();
        AtomicBoolean fms = new AtomicBoolean(false);
        AtomicBoolean xHeld = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        Command driveToTag = Commands.idle().ignoringDisable(true);
        interlock.guard(new Trigger(xHeld::get)).whileTrue(driveToTag);

        scheduler.run();
        fms.set(true); // the field connects while the button is up...
        scheduler.run();
        fms.set(false); // ...and drops again before anyone presses it
        scheduler.run();
        xHeld.set(true);
        scheduler.run();
        assertFalse(driveToTag.isScheduled(), "the connection was seen even with the button up");
        assertTrue(interlock.blocked());
    }

    @Test
    void visionOnlyWiringSeesAFieldConnectionBetweenMeasurements() {
        // No guarded button and no periodic call: only vision's per-loop heading read touches the
        // gate, the way Vision.periodic does.
        AtomicBoolean fms = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        FakeDrive drive = new FakeDrive();
        VisionConsumer gated = TagMap.gate(drive, interlock::blocked);
        Matrix<N3, N1> stdDevs = VecBuilder.fill(0.1, 0.1, 1.0);

        gated.getRotation();
        fms.set(true); // the field connects between two measurements...
        gated.yawRateRadPerSec();
        fms.set(false); // ...and drops again before the next one
        gated.getRotation();
        gated.addVisionMeasurement(new Pose2d(), 5.0, stdDevs);

        assertTrue(interlock.blocked());
        assertEquals(List.of(), drive.timestamps, "the practice map never reaches the drive");
    }

    @Test
    void trippingRaisesTheAlertAndGateCountsSeparateDroppedFromForwarded() {
        AtomicBoolean fms = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        FakeDrive drive = new FakeDrive();
        TagMap.Gate gated = TagMap.gate(drive, interlock::blocked);
        Matrix<N3, N1> stdDevs = VecBuilder.fill(0.1, 0.1, 1.0);

        gated.addVisionMeasurement(new Pose2d(), 1.0, stdDevs);
        assertFalse(interlock.alertRaised());
        assertEquals(1, gated.forwardedTotal());
        assertEquals(0, gated.droppedTotal());

        fms.set(true);
        gated.addVisionMeasurement(new Pose2d(), 2.0, stdDevs);
        gated.addVisionMeasurement(new Pose2d(), 3.0, stdDevs);
        assertTrue(interlock.alertRaised(), "tripping raises the high alert");
        assertEquals(1, gated.forwardedTotal(), "only the first reached the drive");
        assertEquals(2, gated.droppedTotal());
        assertEquals(List.of(1.0), drive.timestamps);
    }

    @Test
    void fieldConnectionAlreadyUpAtConstructionTrips() {
        AtomicBoolean fms = new AtomicBoolean(true);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        fms.set(false); // dropped right after construction, before anyone called blocked()
        assertTrue(interlock.blocked());
    }

    @Test
    void failedPracticeMapBlocksBothPathsOffTheFieldToo() {
        TagMap failed =
                TagMap.load(
                        "does-not-exist.json",
                        Path.of("src/test/resources"),
                        OFFICIAL_FIELD,
                        "official");
        TagMapInterlock interlock = new TagMapInterlock(failed, () -> false);
        FakeDrive drive = new FakeDrive();
        TagMap.gate(drive, interlock::blocked)
                .addVisionMeasurement(new Pose2d(), 1.0, VecBuilder.fill(0.1, 0.1, 1.0));
        assertTrue(drive.timestamps.isEmpty());
        assertTrue(interlock.fieldForDriving().isEmpty());
    }

    @Test
    void officialMapIsNeverBlocked() {
        AtomicBoolean fms = new AtomicBoolean(true);
        TagMapInterlock interlock = new TagMapInterlock(OFFICIAL, fms::get);
        assertFalse(interlock.blocked());
        assertSame(OFFICIAL.field(), interlock.fieldForDriving().orElseThrow());
    }

    private static Optional<AlertSim.AlertInfo> blockedAlert() {
        return Arrays.stream(AlertSim.getActive())
                .filter(alert -> alert.text.startsWith("Practice tag map on a real field"))
                .findFirst();
    }

    /** What the drivers see: nothing else tells them that vision is off. */
    @Test
    void theHighAlertIsShownOnceTripped() {
        assertTrue(HAL.initialize());
        AtomicBoolean fms = new AtomicBoolean(true);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        fms.set(false);
        assertTrue(interlock.blocked());
        assertEquals(Optional.of(Alert.Level.HIGH), blockedAlert().map(alert -> alert.level));
    }

    /** Either of the two reads vision makes each loop is enough to see the field connection. */
    @Test
    void readingTheHeadingOrTheTurnRateChecksTheFieldConnection() {
        List<Consumer<VisionConsumer>> reads =
                List.of(VisionConsumer::getRotation, VisionConsumer::yawRateRadPerSec);
        for (Consumer<VisionConsumer> read : reads) {
            AtomicBoolean fms = new AtomicBoolean(false);
            TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
            VisionConsumer gated = TagMap.gate(new FakeDrive(), interlock::blocked);
            fms.set(true);
            read.accept(gated);
            fms.set(false);
            assertTrue(interlock.blocked());
        }
    }

    /** The only call is the one for a target: it must look at the field connection itself. */
    @Test
    void askingForTheMapToDriveToChecksTheFieldConnection() {
        AtomicBoolean fms = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        fms.set(true);
        assertTrue(interlock.fieldForDriving().isEmpty());
        fms.set(false);
        assertTrue(interlock.fieldForDriving().isEmpty(), "until the code restarts");
    }
}
