// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogReplaySource;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.CapturedLog;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/** What the log says about the heading correction after a restart, and that a replay decides by it. */
class RestartHeadingLogTest {
    private static final String INPUTS = "Vision/RestartHeading/Inputs/";
    private static final String STATE = "Vision/RestartHeading/State";
    private static final String CORRECTION = "Vision/RestartHeading/CorrectionDeg";

    private static final Rotation3d FACING_BACK = new Rotation3d(0.0, 0.0, Math.PI);
    private static final List<FieldTag> TAGS =
            List.of(
                    new FieldTag(1, new Pose3d(6.0, 3.5, 0.0, FACING_BACK)),
                    new FieldTag(2, new Pose3d(6.0, 4.5, 0.0, FACING_BACK)));
    private static final org.wpilib.fields.Field FIELD =
            new org.wpilib.fields.Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", TAGS);

    /** The robot really faces 60 degrees to the left of where it thinks it does. */
    private static final double OFF_DEG = 60.0;

    /** Sees both tags in every loop. */
    private static final class CameraIO implements VisionIO {
        @Override
        public void updateInputs(VisionIOInputs inputs) {
            Pose3d camera =
                    new Pose3d(4.0, 4.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(OFF_DEG)));
            inputs.connected = true;
            inputs.frames =
                    new FrameObservation[] {
                        new FrameObservation(
                                Timer.getTimestamp() - 0.01,
                                true,
                                new Transform3d(camera.getTranslation(), camera.getRotation()),
                                0.3)
                    };
            inputs.tags =
                    TAGS.stream()
                            .map(tag -> observe(tag.getID(), new Transform3d(camera, tag.getPose())))
                            .toArray(TagObservation[]::new);
        }

        private static TagObservation observe(int id, Transform3d seen) {
            return new TagObservation(0, id, seen, seen, 0.1, true);
        }
    }

    /** A drive that stands still, and may refuse to turn its heading. */
    private static final class Drive implements VisionConsumer, VisionConsumer.HeadingControl {
        Rotation2d heading = Rotation2d.ZERO;
        /** How much of its heading it turned since the picture was taken. */
        Rotation2d turnedSince = Rotation2d.ZERO;
        boolean refuses = false;
        int asked = 0;

        @Override
        public void addVisionMeasurement(
                Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {}

        @Override
        public Rotation2d getRotation() {
            return heading;
        }

        @Override
        public Optional<Rotation2d> headingAt(double timestampSeconds) {
            return Optional.of(heading.minus(turnedSince));
        }

        @Override
        public Optional<HeadingControl> headingControl() {
            return Optional.of(this);
        }

        @Override
        public boolean turnHeading(Rotation2d by) {
            asked++;
            if (!refuses) {
                heading = heading.plus(by);
            }
            return !refuses;
        }

        @Override
        public boolean mayTurnHeading() {
            return true;
        }

        @Override
        public int headingSetCount() {
            return 0;
        }

        @Override
        public int headingSetByDriverCount() {
            return 0;
        }
    }

    private static int number = 0;

    private final Drive drive = new Drive();
    private CapturedLog log;
    private Object replayBefore;
    private Vision vision;

    @BeforeEach
    void start() throws ReflectiveOperationException {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        SimHooks.stepTiming(1.0);
        noStation();
        replayBefore = replaySource().get(null);
        log = new CapturedLog();
        vision =
                new Vision(
                        drive,
                        FIELD,
                        Set.of(),
                        VisionParams.defaults(),
                        List.of(new CameraConfig("restart-log-" + number++, Transform3d.ZERO)),
                        new CameraIO());
        vision.correctHeadingAfterRestart();
    }

    @AfterEach
    void stop() throws ReflectiveOperationException {
        replaySource().set(null, replayBefore);
        log.close();
        CommandScheduler.getInstance().unregisterSubsystem(vision);
        SimHooks.resumeTiming();
        noStation();
    }

    private static Field replaySource() throws ReflectiveOperationException {
        Field field = Logger.class.getDeclaredField("replaySource");
        field.setAccessible(true);
        return field;
    }

    /** From here on the inputs come from the log, as in a replay. */
    private void replay(boolean attached, boolean field, boolean enabled)
            throws ReflectiveOperationException {
        LogReplaySource source = table -> true;
        replaySource().set(null, source);
        LogTable inputs = log.inputs().getSubtable(INPUTS.substring(0, INPUTS.length() - 1));
        inputs.put("DsAttached", attached);
        inputs.put("FmsAttached", field);
        inputs.put("Enabled", enabled);
    }

    private static void station(boolean attached, boolean field, boolean enabled) {
        DriverStationSim.setDsAttached(attached);
        DriverStationSim.setFmsAttached(field);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    /** Any packet marks the station as attached, so this is without one. */
    private static void noStation() {
        station(false, false, false);
        DriverStationSim.setDsAttached(false);
        DriverStationBackend.refreshData();
        assertFalse(RobotState.isDSAttached());
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            SimHooks.stepTiming(0.02);
            vision.periodic();
        }
    }

    private String state() {
        return log.outputs().get(STATE, "not logged");
    }

    private void assertInputs(boolean attached, boolean field, boolean enabled) {
        assertEquals(attached, log.inputs().get(INPUTS + "DsAttached", !attached), "station");
        assertEquals(field, log.inputs().get(INPUTS + "FmsAttached", !field), "field");
        assertEquals(enabled, log.inputs().get(INPUTS + "Enabled", !enabled), "enabled");
    }

    @Test
    void whatTheDriverStationSaysIsInTheLogEveryLoop() {
        loops(1);
        assertInputs(false, false, false);
        station(true, false, false);
        loops(1);
        assertInputs(true, false, false);
        station(true, true, false);
        loops(1);
        assertInputs(true, true, false);
        station(true, true, true);
        loops(1);
        assertInputs(true, true, true);
    }

    @Test
    void theLogShowsTheWaitTheCorrectionAndTheEnd() {
        loops(3);
        assertEquals("BOOTING", state());
        station(true, true, true);
        loops(10);
        assertEquals("WATCHING", state());
        assertEquals(null, log.outputs().get(CORRECTION), "nothing was corrected yet");
        loops(40);
        assertEquals("DONE", state());
        assertEquals(1, drive.asked);
        assertEquals(OFF_DEG, log.outputs().get(CORRECTION, Double.NaN), 1e-6, "in degrees");
    }

    /** The picture is compared with the heading back then, not with the heading of this loop. */
    @Test
    void aTurningRobotIsCorrectedByItsHeadingWhenThePictureWasTaken() {
        station(true, true, true);
        drive.heading = Rotation2d.fromDegrees(25.0);
        drive.turnedSince = Rotation2d.fromDegrees(15.0);
        loops(60);
        assertEquals(1, drive.asked);
        assertEquals(OFF_DEG - 10.0, log.outputs().get(CORRECTION, Double.NaN), 1e-6);
    }

    /** The old comparisons say how far off it was, so they must not keep the alert on. */
    @Test
    void theHeadingWarningEndsInTheLoopOfTheCorrection() {
        station(true, true, true);
        boolean warned = false;
        for (int i = 0; i < 60 && drive.asked == 0; i++) {
            warned = log.outputs().get("Vision/HeadingCheck/Mismatched", false);
            loops(1);
        }
        assertEquals(1, drive.asked);
        assertTrue(warned, "before the correction");
        assertFalse(log.outputs().get("Vision/HeadingCheck/Mismatched", true));
        assertEquals(0, log.outputs().get("Vision/HeadingCheck/Samples", -1));
    }

    /** The drive may say no at the last moment. That is not a correction, so it is asked again. */
    @Test
    void aRefusedCorrectionIsNotLoggedAndIsTriedAgain() {
        station(true, true, true);
        drive.refuses = true;
        loops(60);
        assertTrue(drive.asked > 1, "asked " + drive.asked + " times");
        assertEquals("WATCHING", state());
        assertEquals(null, log.outputs().get(CORRECTION));
        assertEquals(0.0, drive.heading.getDegrees(), 1e-9);

        drive.refuses = false;
        int before = drive.asked;
        loops(10);
        assertEquals(before + 1, drive.asked);
        assertEquals("DONE", state());
        assertEquals(OFF_DEG, drive.heading.getDegrees(), 1e-6);
    }

    /** The computer that replays has no Driver Station, or one that says something else. */
    @Test
    void aReplayOfARestartCorrectsTheHeadingToo() throws ReflectiveOperationException {
        replay(true, true, true);
        loops(60);
        assertEquals("DONE", state());
        assertEquals(OFF_DEG, drive.heading.getDegrees(), 1e-6);
    }

    @Test
    void aReplayOfANormalStartLeavesTheHeadingAlone() throws ReflectiveOperationException {
        station(true, true, true);
        replay(true, true, false);
        loops(60);
        assertEquals("DONE", state());
        assertEquals(0, drive.asked);
    }
}
