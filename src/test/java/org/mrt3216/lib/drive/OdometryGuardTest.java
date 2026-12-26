// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.Arrays;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.OdometryGuard.Reject;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.AlertSim;
import org.wpilib.system.RobotController;

/**
 * {@link OdometryGuard}, alone and inside {@link SwerveDrive}: modules that freeze, drop to zero,
 * reboot or come back must not move the robot on the map (issue #56).
 */
class OdometryGuardTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double MAX_SPEED = 4.0;
    private static final double SAMPLE_SECS = 0.004;
    private static final int SAMPLES_PER_LOOP = 5;
    private static final Translation2d[] MODULES = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)
    };

    /** A module that rolls as told, with faults a test can switch on. */
    private static final class FakeModuleIO implements ModuleIO {
        /** Where the wheel really is, and what it reports (a reboot shifts the report). */
        double trueMeters = 0.0;
        double reportOffsetMeters = 0.0;
        double turnRad = 0.0;
        boolean answering = true;
        /** Not answering, but only late. */
        boolean late = false;
        /** Whether a message of the drive motor comes for each sample. */
        boolean driveIsNew = true;
        /** Whether it says so at all: a simulated module and an older log don't. */
        boolean tellsNews = true;
        /** The first sample of a loop that has data again, for a motor that comes back mid-loop. */
        int firstGoodSample = 0;
        /** What a module that does not answer reports: its last value, or zero. */
        boolean reportZero = false;
        double frozenMeters = 0.0;
        double[] timestamps = {};
        double[] positions = {};
        boolean[] valid = {};

        double reported(boolean answered) {
            if (!answered) {
                return reportZero ? 0.0 : frozenMeters;
            }
            frozenMeters = trueMeters + reportOffsetMeters;
            return frozenMeters;
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true; // debounced, so still true early in an outage
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.odometryValid = valid;
            inputs.odometryLate = new boolean[valid.length];
            for (int i = 0; i < valid.length; i++) {
                inputs.odometryLate[i] = late && !valid[i];
            }
            inputs.odometryDriveIsNew = new boolean[tellsNews ? valid.length : 0];
            Arrays.fill(inputs.odometryDriveIsNew, driveIsNew);
            inputs.odometryTimestamps = timestamps;
            inputs.odometryDrivePositionsRad =
                    Arrays.stream(positions).map(meters -> meters / WHEEL_RADIUS).toArray();
            inputs.odometryTurnPositions = new Rotation2d[positions.length];
            Arrays.fill(inputs.odometryTurnPositions, new Rotation2d(turnRad));
            inputs.turnPosition = new Rotation2d(turnRad);
        }
    }

    private static final class FakeGyroIO implements GyroIO {
        boolean connected = true;
        double yawRad = 0.0;

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = connected;
            inputs.odometryYawPositions = new Rotation2d[connected ? SAMPLES_PER_LOOP : 0];
            Arrays.fill(inputs.odometryYawPositions, new Rotation2d(yawRad));
            inputs.odometryYawTimestamps = new double[inputs.odometryYawPositions.length];
        }
    }

    private final FakeGyroIO gyro = new FakeGyroIO();
    private final FakeModuleIO[] io = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private final SwerveDrive drive = new SwerveDrive(config(), gyro, io[0], io[1], io[2], io[3]);
    private double clock = 0.0;
    /** One per loop: the samples of a loop were all taken before it began. */
    private double loopStart = 0.0;

    /** Leaves no alert on (all drives share them), and no drive for the next test class to run. */
    @AfterEach
    void healAndUnregisterTheDrive() {
        for (FakeModuleIO module : io) {
            module.answering = true;
            module.firstGoodSample = 0;
        }
        roll(0.0, 0.04);
        CommandScheduler.getInstance().unregisterSubsystem(drive);
    }

    /** Rolls every wheel at {@code metersPerSec} for {@code seconds}, five samples a loop. */
    private void roll(double metersPerSec, double seconds) {
        int loops = (int) Math.round(seconds / (SAMPLE_SECS * SAMPLES_PER_LOOP));
        for (int loop = 0; loop < loops; loop++) {
            double[] timestamps = new double[SAMPLES_PER_LOOP];
            for (FakeModuleIO module : io) {
                module.positions = new double[SAMPLES_PER_LOOP];
                module.valid = new boolean[SAMPLES_PER_LOOP];
            }
            for (int i = 0; i < SAMPLES_PER_LOOP; i++) {
                clock += SAMPLE_SECS;
                timestamps[i] = clock;
                for (FakeModuleIO module : io) {
                    module.trueMeters += metersPerSec * SAMPLE_SECS;
                    module.valid[i] = module.answering && i >= module.firstGoodSample;
                    module.positions[i] = module.reported(module.valid[i]);
                }
            }
            for (FakeModuleIO module : io) {
                module.timestamps = timestamps;
            }
            loopStart = clock + 0.001;
            drive.periodic();
        }
    }

    /**
     * One wheel, seen by the guard alone. It counts when it was not called a jump; the other three
     * do the same, so nothing stands in for it.
     */
    private static final class OneWheel {
        final OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        double time = 0.0;
        double meters = 0.0;

        /** A sample {@code seconds} after the last one, with the wheel at {@code reading}. */
        Reject read(double seconds, double reading) {
            return read(seconds, reading, true);
        }

        Reject read(double seconds, double reading, boolean isNew) {
            time += seconds;
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            Arrays.setAll(raw, i -> new SwerveModulePosition(reading, Rotation2d.ZERO));
            guard.update(time, ALL, NONE, isNew ? ALL : NONE, raw);
            return guard.reject(0);
        }

        void roll(double metersPerSec, double seconds) {
            for (int i = 0; i < Math.round(seconds / SAMPLE_SECS); i++) {
                meters += metersPerSec * SAMPLE_SECS;
                read(SAMPLE_SECS, meters);
            }
        }

        /** The wheel stands still, and its motors go on saying so. */
        void stand(double seconds) {
            for (int i = 0; i < Math.round(seconds / SAMPLE_SECS); i++) {
                assertEquals(Reject.NONE, read(SAMPLE_SECS, meters));
            }
        }

        /**
         * The wheel rolls on, but no message comes: every sample repeats the last reading. The guard
         * waits for as long as a pause may be, and then gives up.
         */
        void pause(double metersPerSec, double seconds) {
            double start = time;
            boolean alreadyHolding = guard.isHolding();
            for (int i = 0; i < Math.round(seconds / SAMPLE_SECS); i++) {
                Reject reject = read(SAMPLE_SECS, meters, false);
                boolean waits = time - start <= OdometryGuard.MAX_PAUSE_SECS;
                assertEquals(!waits || alreadyHolding, guard.isHolding(), "the alert after " + (time - start) + " s");
                if (waits && !alreadyHolding) {
                    assertEquals(Reject.NONE, reject);
                }
            }
            meters += metersPerSec * seconds;
        }

        double counted() {
            return guard.positions()[0].distance;
        }
    }

    /** The bus pauses at speed; the first frame afterwards brings all of the distance. */
    @Test
    void aBusThatPausesLosesNoDistance() {
        for (double speed : new double[] {MAX_SPEED, -MAX_SPEED, 2.0, 0.3}) {
            for (int samples = 1; samples <= 10; samples++) { // up to the 40 ms a reading may be old
                OneWheel wheel = new OneWheel();
                wheel.read(0.0, 0.0);
                wheel.roll(speed, 0.2);
                for (int again = 0; again < 3; again++) {
                    wheel.pause(speed, samples * SAMPLE_SECS);
                    wheel.roll(speed, 0.1);
                }
                assertEquals(
                        wheel.meters, wheel.counted(), 1e-9, samples + " samples at " + speed + " m/s");
            }
        }
    }

    /** It brakes or speeds up during the pause, as hard as good tires allow. */
    @Test
    void aWheelThatChangesSpeedDuringThePauseStillCounts() {
        for (double acceleration : new double[] {-12.0, 12.0}) {
            OneWheel wheel = new OneWheel();
            wheel.read(0.0, 0.0);
            wheel.roll(3.0, 0.2);
            wheel.pause(3.0 + acceleration * 0.02, 0.04);
            assertEquals(Reject.NONE, wheel.read(SAMPLE_SECS, wheel.meters));
            assertEquals(wheel.meters, wheel.counted(), 1e-9);
        }
    }

    /** What a wheel may jump in one step: 4 m/s with a quarter more for 20 ms, and 2 cm. */
    private static final double NORMAL_LIMIT = 0.12;

    /**
     * A wheel at rest may not jump farther after a pause than at any other time. After more than the
     * longest pause no jump counts at all: the wait gave up, and everything starts anew.
     */
    @Test
    void aPauseGivesAWheelAtRestNoRoomToJump() {
        for (double restSecs : new double[] {0.03, 0.04, 0.056, 0.1, 2.0}) {
            for (double sign : new double[] {-1.0, 1.0}) {
                for (boolean over : new boolean[] {false, true}) {
                    OneWheel wheel = new OneWheel();
                    wheel.read(0.0, 0.0);
                    wheel.stand(0.1);
                    wheel.pause(0.0, restSecs);
                    double jump = sign * (NORMAL_LIMIT + (over ? 0.001 : -0.001));
                    boolean gaveUp = restSecs > OdometryGuard.MAX_PAUSE_SECS;
                    assertEquals(gaveUp, wheel.guard.isHolding(), "the alert after " + restSecs + " s");
                    Reject judged = over ? Reject.JUMP : Reject.NONE;
                    assertEquals(
                            gaveUp ? Reject.NEW_BASELINE : judged,
                            wheel.read(SAMPLE_SECS, jump),
                            jump + " m after " + restSecs + " s");
                    assertEquals(over || gaveUp ? 0.0 : jump, wheel.counted(), 1e-9);
                }
            }
        }
    }

    /** At speed the step must fit the speed: not back, not twice as far, not back to zero. */
    @Test
    void aJumpAfterAPauseAtSpeedIsStillAJump() {
        double wentOn = 3.0 * 0.036; // nine samples of 4 ms
        double[] steps = {-0.13, wentOn - 0.125, wentOn + 0.125, 0.3, -0.6};
        for (double step : steps) {
            OneWheel wheel = new OneWheel();
            wheel.read(0.0, 0.0);
            wheel.roll(3.0, 0.2);
            wheel.pause(0.0, 0.032);
            // Below the normal limit a step counts with or without a pause.
            assertEquals(
                    Math.abs(step) < NORMAL_LIMIT ? Reject.NONE : Reject.JUMP,
                    wheel.read(SAMPLE_SECS, wheel.meters + step),
                    step + " m");
        }
    }

    /**
     * At full speed the step after a pause may not be farther than a wheel can go in that time, even
     * when it is close enough to what its speed says: 4 m/s with a quarter more, and 2 cm.
     */
    @Test
    void aStepAfterAPauseIsNoFartherThanAWheelCanGo() {
        for (double sign : new double[] {-1.0, 1.0}) {
            for (int samples = 5; samples <= 12; samples++) {
                double limit = 5.0 * (samples + 1) * SAMPLE_SECS + 0.02;
                for (double step : new double[] {limit - 0.001, limit + 0.001}) {
                    OneWheel wheel = new OneWheel();
                    wheel.read(0.0, 0.0);
                    wheel.roll(sign * 4.0, 0.2);
                    wheel.pause(0.0, samples * SAMPLE_SECS);
                    assertEquals(
                            step > limit ? Reject.JUMP : Reject.NONE,
                            wheel.read(SAMPLE_SECS, wheel.meters + sign * step),
                            sign * step + " m after " + samples + " samples");
                }
            }
        }
    }

    /** Steps that each pass the normal limit can add up to a speed no wheel has: it is not believed. */
    @Test
    void aSpeedNoWheelHasDoesNotSpoilTheNextPause() {
        for (double sign : new double[] {-1.0, 1.0}) {
            OneWheel wheel = new OneWheel();
            wheel.read(0.0, 0.0);
            wheel.roll(sign * 4.0, 0.2);
            for (int i = 0; i < 10; i++) {
                wheel.meters += sign * 0.1;
                assertEquals(Reject.NONE, wheel.read(SAMPLE_SECS, wheel.meters));
            }
            wheel.pause(sign * 4.0, 0.036);
            assertEquals(Reject.NONE, wheel.read(SAMPLE_SECS, wheel.meters), "a real pause still counts");
        }
    }

    /** Nothing was heard for longer than a pause: the speed from before must not make room now. */
    @Test
    void aSpeedFromBeforeALongSilenceIsForgotten() {
        for (double speed : new double[] {4.0, 0.3}) { // the slow one would reach 0.15 m in this time
            OneWheel wheel = new OneWheel();
            wheel.read(0.0, 0.0);
            wheel.roll(speed, 0.2);
            wheel.pause(0.0, 0.5);
            assertTrue(wheel.guard.isHolding(), "a silence this long gives the alert");
            double before = wheel.counted();
            assertEquals(Reject.NEW_BASELINE, wheel.read(SAMPLE_SECS, wheel.meters + 0.15));
            assertEquals(before, wheel.counted(), 1e-9, "the jump does not count");
            wheel.read(SAMPLE_SECS, wheel.meters + 0.15);
            wheel.pause(0.0, 0.036);
            assertEquals(
                    Reject.JUMP, wheel.read(SAMPLE_SECS, wheel.meters + 0.3), "no room at " + speed + " m/s");
        }
    }

    /** All encoders start anew: one step after that says too little about the speed to make room. */
    @Test
    void theSpeedFromBeforeAllJumpedIsForgotten() {
        for (int samples = 50; samples < 56; samples++) {
            OneWheel wheel = new OneWheel();
            wheel.read(0.0, 0.0);
            wheel.roll(4.0, samples * SAMPLE_SECS);
            wheel.meters = 0.0;
            assertEquals(Reject.JUMP, wheel.read(SAMPLE_SECS, wheel.meters));
            wheel.roll(4.0, SAMPLE_SECS);
            wheel.pause(0.0, 0.036);
            assertEquals(Reject.JUMP, wheel.read(SAMPLE_SECS, wheel.meters + 0.15), samples + " samples");
        }
    }

    /** Two messages in one step make it look fast. The room is that of the speed over some steps. */
    @Test
    void aLongStepBeforeAPauseMakesNoRoom() {
        for (boolean over : new boolean[] {false, true}) {
            OneWheel wheel = new OneWheel();
            wheel.read(0.0, 0.0);
            wheel.roll(1.0, 0.2);
            wheel.meters += 0.02;
            wheel.read(SAMPLE_SECS, wheel.meters);
            wheel.pause(0.0, 0.036);
            double step = 0.04 + NORMAL_LIMIT + (over ? 0.03 : -0.001);
            assertEquals(
                    over ? Reject.JUMP : Reject.NONE, wheel.read(SAMPLE_SECS, wheel.meters + step));
        }
    }

    /** One reading that is not a number must not cost the module its next pause. */
    @Test
    void aBadReadingBeforeAPauseDoesNotSpoilTheSpeed() {
        for (int samples = 2; samples <= 12; samples++) {
            for (int start = 50; start < 56; start++) {
                FourWheels wheels = new FourWheels();
                wheels.samples(start);
                wheels.badAngle = 0;
                wheels.sample();
                wheels.badAngle = -1;
                wheels.samples(samples);
                wheels.samples(8, 0, 1, 2, 3);
                wheels.sample();
                assertEquals(Reject.NONE, wheels.guard.reject(0), start + ", " + samples);
            }
        }
    }

    /**
     * A wheel that stops from speed repeats its reading as in a pause, but its messages go on. One that
     * then jumps, onward and just as far as it would have rolled, gets no more room than ever.
     */
    @Test
    void rightAfterAStopAJumpOnwardIsAJump() {
        for (double sign : new double[] {-1.0, 1.0}) {
            for (int samples = 1; samples <= 15; samples++) {
                for (boolean over : new boolean[] {false, true}) {
                    OneWheel wheel = new OneWheel();
                    wheel.read(0.0, 0.0);
                    wheel.roll(sign * 4.0, 0.2);
                    wheel.stand(samples * SAMPLE_SECS);
                    double jump = NORMAL_LIMIT + (over ? 0.001 : -0.001);
                    assertEquals(
                            over ? Reject.JUMP : Reject.NONE,
                            wheel.read(SAMPLE_SECS, wheel.meters + sign * jump),
                            jump + " m after " + samples + " samples");
                }
            }
        }
    }

    /** It stopped, and then the bus pauses: the speed from before the stop is no longer its speed. */
    @Test
    void aPauseAfterAStopMakesNoRoom() {
        OneWheel wheel = new OneWheel();
        wheel.read(0.0, 0.0);
        wheel.roll(4.0, 0.2);
        wheel.stand(0.048);
        wheel.pause(0.0, 0.032);
        assertEquals(Reject.JUMP, wheel.read(SAMPLE_SECS, wheel.meters + 0.13));
    }

    /**
     * However short the stop before it, even one message, and wherever in the measurement of the speed it
     * comes. A wheel that bounces back counts as stopped too.
     */
    @Test
    void aPauseRightAfterAStopMakesNoRoomEither() {
        for (double sign : new double[] {-1.0, 1.0}) {
            for (int rolled = 40; rolled < 50; rolled++) {
                for (int stood = 1; stood <= 8; stood++) {
                    for (double back : new double[] {0.0, 0.001, 0.02}) {
                        for (int silent = 1; silent <= 12; silent++) {
                            for (boolean over : new boolean[] {false, true}) {
                                OneWheel wheel = new OneWheel();
                                wheel.read(0.0, 0.0);
                                wheel.roll(sign * 4.0, rolled * SAMPLE_SECS);
                                for (int i = 0; i < stood; i++) {
                                    wheel.meters -= sign * back;
                                    wheel.read(SAMPLE_SECS, wheel.meters);
                                }
                                wheel.pause(0.0, silent * SAMPLE_SECS);
                                double jump = NORMAL_LIMIT + (over ? 0.001 : -0.001);
                                assertEquals(
                                        over ? Reject.JUMP : Reject.NONE,
                                        wheel.read(SAMPLE_SECS, wheel.meters + sign * jump),
                                        rolled + " rolled, " + stood + " stood, " + silent + " silent");
                            }
                        }
                    }
                }
            }
        }
    }

    /** A wheel that slows down gets the room of its new speed, also when a message of it was missed. */
    @Test
    void aWheelThatSlowedDownGetsTheRoomOfItsNewSpeed() {
        for (int missed = 0; missed <= 1; missed++) {
            for (boolean over : new boolean[] {false, true}) {
                OneWheel wheel = new OneWheel();
                wheel.read(0.0, 0.0);
                wheel.roll(4.0, 0.2);
                for (int i = 0; i < missed; i++) {
                    wheel.read(SAMPLE_SECS, wheel.meters, false);
                }
                wheel.meters += 2.0 * SAMPLE_SECS * (1 + missed); // now 2 m/s
                wheel.read(SAMPLE_SECS, wheel.meters);
                wheel.pause(0.0, 0.036);
                double step = 2.0 * 0.04 + NORMAL_LIMIT + (over ? 0.001 : -0.001);
                assertEquals(
                        over ? Reject.JUMP : Reject.NONE,
                        wheel.read(SAMPLE_SECS, wheel.meters + step),
                        missed + " missed");
            }
        }
    }

    /** Messages that come unevenly make one step short. The distance of a pause still counts then. */
    @Test
    void aShortStepBeforeAPauseDoesNotLoseItsDistance() {
        for (double sign : new double[] {-1.0, 1.0}) {
            for (int silent = 1; silent <= 10; silent++) {
                OneWheel wheel = new OneWheel();
                wheel.read(0.0, 0.0);
                wheel.roll(sign * 4.0, 0.2);
                // Two samples but only one message's distance; the other one comes after the pause
                wheel.read(SAMPLE_SECS, wheel.meters, false);
                wheel.meters += sign * 0.016;
                wheel.read(SAMPLE_SECS, wheel.meters);
                wheel.meters += sign * 0.016;
                wheel.pause(sign * 4.0, silent * SAMPLE_SECS);
                assertEquals(
                        Reject.NONE,
                        wheel.read(SAMPLE_SECS, wheel.meters + sign * 0.016),
                        silent + " silent samples");
            }
        }
    }

    /** A reboot starts another count; the speed is measured in that one, not across the jump. */
    @Test
    void aSpeedIsNotMeasuredAcrossARejectedJump() {
        OneWheel wheel = new OneWheel();
        wheel.read(0.0, 0.0);
        wheel.roll(3.0, 0.4);
        wheel.meters = 0.0;
        assertEquals(Reject.JUMP, wheel.read(SAMPLE_SECS, 0.0));
        double before = wheel.counted();
        wheel.roll(3.0, 0.024);
        wheel.pause(3.0, 0.036);
        assertEquals(Reject.NONE, wheel.read(SAMPLE_SECS, wheel.meters));
        assertEquals(before + 3.0 * 0.060, wheel.counted(), 1e-9);
    }

    /**
     * The jump itself, right before a pause, is not a speed that makes room for another one, nor is the
     * speed from before it. At each point of the speed measurement.
     */
    @Test
    void aJumpBeforeAPauseIsNoSpeed() {
        for (int samples = 50; samples < 57; samples++) {
            for (double jump : new double[] {-0.2, 0.2}) {
                for (double next : new double[] {-0.25, 0.15, 0.2}) {
                    OneWheel wheel = new OneWheel();
                    wheel.read(0.0, 0.0);
                    wheel.roll(3.0, samples * SAMPLE_SECS);
                    wheel.meters += jump;
                    assertEquals(Reject.JUMP, wheel.read(SAMPLE_SECS, wheel.meters));
                    wheel.pause(0.0, 0.032);
                    assertEquals(
                            Reject.JUMP,
                            wheel.read(SAMPLE_SECS, wheel.meters + next),
                            jump + " m, then " + next + " m, " + samples + " samples");
                }
            }
        }
    }

    /** With no pause, or one lost frame, the limit is what it always was, however fast the wheel is. */
    @Test
    void withoutAPauseSpeedMakesNoRoom() {
        for (double pauseSecs : new double[] {0.0, SAMPLE_SECS}) {
            OneWheel wheel = new OneWheel();
            wheel.read(0.0, 0.0);
            wheel.roll(4.0, 0.2);
            wheel.pause(0.0, pauseSecs);
            assertEquals(Reject.JUMP, wheel.read(SAMPLE_SECS, wheel.meters + NORMAL_LIMIT + 0.001));
        }
    }

    /** Samples stamped almost at the same time must not look like a wheel at enormous speed. */
    @Test
    void timestampJitterDoesNotSpoilTheSpeed() {
        for (int samples : new int[] {50, 51}) { // the last one late, or right behind the one before
            for (boolean jump : new boolean[] {false, true}) {
                OneWheel wheel = new OneWheel();
                wheel.read(0.0, 0.0);
                for (int i = 0; i < samples; i++) {
                    wheel.meters += 0.016;
                    wheel.read(i % 2 == 0 ? 1e-6 : 0.008 - 1e-6, wheel.meters);
                }
                wheel.pause(4.0, 0.036);
                assertEquals(
                        jump ? Reject.JUMP : Reject.NONE,
                        wheel.read(SAMPLE_SECS, wheel.meters + (jump ? 0.2 : 0.0)));
            }
        }
    }

    /** Four wheels at 4 m/s, seen by the guard alone; each can stand still in what it reports. */
    private static final class FourWheels {
        final OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        final double[] truth = new double[4];
        final double[] reported = new double[4];
        final boolean[] answering = {true, true, true, true};
        final boolean[] late = {false, false, false, false};
        double time = 0.0;
        double sampleSecs = SAMPLE_SECS;
        double angle = 0.0;
        /** A wheel whose angle is not a number. */
        int badAngle = -1;

        /** One sample. From the wheels in {@code still} no message came: they repeat the last reading. */
        void sample(int... still) {
            time += sampleSecs;
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            boolean[] driveNew = new boolean[4];
            for (int i = 0; i < 4; i++) {
                truth[i] += 4.0 * sampleSecs;
                int wheel = i;
                if (Arrays.stream(still).noneMatch(s -> s == wheel)) {
                    reported[i] = truth[i];
                    driveNew[i] = answering[i] || late[i]; // a dead one says nothing
                }
                raw[i] = new SwerveModulePosition(
                                reported[i], new Rotation2d(i == badAngle ? Double.NaN : angle));
            }
            guard.update(time, answering, late, driveNew, raw);
        }

        void samples(int count, int... still) {
            for (int i = 0; i < count; i++) {
                sample(still);
            }
        }
    }

    /**
     * One wheel repeats its reading while the others go on, then it jumps. The others say where it is by
     * now, so its step gets no more room than any other, however long it was silent.
     */
    @Test
    void oneWheelThatStandsStillAloneGetsNoRoomToJump() {
        for (int lone = 0; lone < 4; lone++) {
            for (int samples = 5; samples <= 14; samples++) {
                FourWheels wheels = new FourWheels();
                wheels.samples(50);
                wheels.samples(9, 0, 1, 2, 3); // a real pause long before must not help
                wheels.samples(50);
                wheels.samples(Math.min(samples, 5), lone);
                if (samples > 5) { // no message for more than 20 ms: late
                    wheels.answering[lone] = false;
                    wheels.late[lone] = true;
                    wheels.samples(samples - 5, lone);
                    wheels.answering[lone] = true;
                    wheels.late[lone] = false;
                }
                wheels.truth[lone] += NORMAL_LIMIT + 0.001 - 4.0 * SAMPLE_SECS;
                wheels.sample();
                String what = "wheel " + lone + ", " + samples + " samples";
                assertEquals(Reject.JUMP, wheels.guard.reject(lone), what);
                double others = wheels.truth[(lone + 1) % 4] - 4.0 * SAMPLE_SECS;
                double said = wheels.guard.positions()[lone].distance;
                assertEquals(others, said, 1e-9, "the others stand in for it, " + what);
            }
        }
    }



    /** The turn motors are late while the drive motors are heard: the distance waits, and is not lost. */
    @Test
    void modulesOfWhichOnlyTheTurnMotorIsLateLoseNothing() {
        for (int samples = 1; samples <= 10; samples++) {
            FourWheels wheels = new FourWheels();
            wheels.samples(20);
            Arrays.fill(wheels.answering, false);
            Arrays.fill(wheels.late, true);
            wheels.samples(samples);
            Arrays.fill(wheels.answering, true);
            Arrays.fill(wheels.late, false);
            wheels.sample();
            assertEquals(
                    wheels.truth[0] - 4.0 * SAMPLE_SECS,
                    wheels.guard.positions()[0].distance,
                    1e-9,
                    samples + " samples");
        }
    }

    /** The messages of one device can be a sample apart from those of the others, on both ends. */
    @Test
    void aPauseThatIsNotTheSameForAllWheelsStillCounts() {
        for (int early = 0; early <= 1; early++) {
            for (int late = 0; late <= 1; late++) {
                FourWheels wheels = new FourWheels();
                wheels.samples(50);
                wheels.samples(early, 2);
                wheels.samples(8, 0, 1, 2, 3);
                wheels.samples(late, 2);
                wheels.samples(3);
                assertEquals(
                        wheels.truth[2] - 4.0 * SAMPLE_SECS, // the first sample is only the baseline
                        wheels.guard.positions()[2].distance,
                        1e-9,
                        "early " + early + ", late " + late);
            }
        }
        // On a slower bus the last wheel can be 10 ms behind.
        FourWheels wheels = new FourWheels();
        wheels.sampleSecs = 0.01;
        wheels.samples(50);
        wheels.samples(3, 0, 1, 2, 3);
        wheels.sample(2);
        wheels.sample();
        assertEquals(wheels.truth[2] - 0.04, wheels.guard.positions()[2].distance, 1e-9);

        // Or a sample earlier at the start and one later at the end, 5.5 ms each.
        wheels = new FourWheels();
        wheels.sampleSecs = 0.0055;
        wheels.samples(50);
        wheels.sample(2);
        wheels.samples(5, 0, 1, 2, 3);
        wheels.sample(2);
        wheels.sample();
        assertEquals(wheels.truth[2] - 0.022, wheels.guard.positions()[2].distance, 1e-9);
    }

    /** One sample in which some modules are late: they repeat what they said last. */
    private static void sampleWithLate(FourWheels wheels, boolean[] late) {
        int[] still = new int[4];
        for (int i = 0; i < 4; i++) {
            boolean dead = !wheels.answering[i] && !wheels.late[i];
            still[i] = late[i] && !dead ? i : -1;
            if (!dead) {
                wheels.late[i] = late[i];
                wheels.answering[i] = !late[i];
            }
        }
        wheels.sample(still);
    }

    /**
     * A pause of the bus in which every module goes late and comes back at its own time: all 6,561 ways
     * of being up to two samples apart at each end. No distance may get lost, with one module dead or not.
     */
    @Test
    void aPauseThatStartsAndEndsUnevenlyLosesNothing() {
        for (boolean oneDead : new boolean[] {false, true}) {
            for (int way = 0; way < 6561; way++) {
                FourWheels wheels = new FourWheels();
                wheels.samples(12);
                if (oneDead) {
                    wheels.answering[3] = false;
                    wheels.samples(2);
                }
                String what = "way " + way + (oneDead ? ", one dead" : "");
                double[] last = distances(wheels);
                for (int sample = 0; sample < 12; sample++) {
                    boolean[] late = new boolean[4];
                    for (int i = 0, rest = way; i < 4; i++, rest /= 9) {
                        late[i] = sample >= rest % 3 && sample < 8 + rest / 3 % 3;
                    }
                    sampleWithLate(wheels, late);
                    assertFalse(wheels.guard.isHolding(), "nothing is lost yet: no alert, " + what);
                    // At every step: either all wait, or all are where the robot really is
                    double[] now = distances(wheels);
                    double real = wheels.truth[0] - 4.0 * SAMPLE_SECS;
                    if (!Arrays.equals(now, last)) {
                        for (int i = 0; i < 4; i++) {
                            assertEquals(real, now[i], 1e-9, i + " at " + sample + ", " + what);
                        }
                    }
                    last = now;
                }
                wheels.samples(3);
                double counted = wheels.truth[0] - 4.0 * SAMPLE_SECS;
                for (int i = 0; i < 4; i++) {
                    assertEquals(counted, wheels.guard.positions()[i].distance, 1e-9, i + ", " + what);
                }
            }
        }
    }

    private static double[] distances(FourWheels wheels) {
        return Arrays.stream(wheels.guard.positions()).mapToDouble(p -> p.distance).toArray();
    }

    /**
     * Known limit: during a pause one encoder starts anew and two modules die. Only one module still
     * knows the distance of that pause, so it is lost, once. From then on the two that are left count.
     */
    @Test
    void aPauseThatLeavesOnlyOneModuleIsLostOnce() {
        for (int waits = 1; waits <= 12; waits++) {
            FourWheels wheels = new FourWheels();
            wheels.samples(20);
            double before = wheels.guard.positions()[0].distance;
            double truthBefore = wheels.truth[0];
            for (int i = 0; i < 8 && i + waits < 12; i++) {
                sampleWithLate(wheels, new boolean[] {true, true, true, true});
            }
            wheels.truth[1] = 0.0; // it starts anew
            for (int i = 0; i < waits; i++) {
                sampleWithLate(wheels, new boolean[] {false, false, true, true});
                assertFalse(wheels.guard.isHolding(), "the late ones may still bring it all");
            }
            wheels.answering[2] = wheels.answering[3] = false;
            Arrays.fill(wheels.late, false);
            wheels.sample();
            assertTrue(wheels.guard.isHolding(), "the position is known to be off");
            double lost = wheels.truth[0] - truthBefore;
            assertTrue(lost < 4.0 * OdometryGuard.MAX_PAUSE_SECS, "lost " + lost);
            assertEquals(before, wheels.guard.positions()[0].distance, 1e-9);
            wheels.samples(10);
            assertFalse(wheels.guard.isHolding());
            for (int i = 0; i < 4; i++) {
                assertEquals(
                        before + 10 * 4.0 * SAMPLE_SECS,
                        wheels.guard.positions()[i].distance,
                        1e-9,
                        i + " after " + waits);
            }
        }
    }

    /** The same, but the two late ones come back: then nothing is lost. */
    @Test
    void anEncoderThatStartsAnewDuringAWaitLosesNothing() {
        for (int waits = 1; waits <= 8; waits++) {
            FourWheels wheels = new FourWheels();
            wheels.samples(20);
            wheels.truth[1] = -1.0;
            for (int i = 0; i < waits; i++) {
                sampleWithLate(wheels, new boolean[] {false, false, true, true});
            }
            sampleWithLate(wheels, NONE);
            wheels.samples(3);
            for (int i = 0; i < 4; i++) {
                assertEquals(
                        wheels.truth[0] - 4.0 * SAMPLE_SECS,
                        wheels.guard.positions()[i].distance,
                        1e-9,
                        i + " after " + waits);
            }
        }
    }

    /** On a slow bus or a busy computer the samples are farther apart than messages usually are. */
    @Test
    void aPauseWithSlowSamplesLosesNothing() {
        for (double sampleSecs : new double[] {0.01, 0.0121, 0.014, 0.019}) {
            for (int samples = 1; (samples + 1) * sampleSecs < OdometryGuard.MAX_PAUSE_SECS - 1e-6; samples++) {
                // Repeated and still called good, or late, or late with the drive motors still heard
                for (int kind = 0; kind < 3; kind++) {
                    FourWheels wheels = new FourWheels();
                    wheels.sampleSecs = sampleSecs;
                    wheels.samples(20);
                    Arrays.fill(wheels.answering, kind == 0);
                    Arrays.fill(wheels.late, kind != 0);
                    wheels.samples(samples, kind == 2 ? new int[0] : new int[] {0, 1, 2, 3});
                    Arrays.fill(wheels.answering, true);
                    Arrays.fill(wheels.late, false);
                    wheels.sample();
                    assertEquals(
                            wheels.truth[0] - 4.0 * sampleSecs,
                            wheels.guard.positions()[0].distance,
                            1e-9,
                            samples + " samples of " + sampleSecs + " s, kind " + kind);
                }
            }
        }
    }

    /** Nor do slow samples make room for a wheel that is silent alone. */
    @Test
    void oneWheelThatIsSilentAloneGetsNoRoomWithSlowSamplesEither() {
        for (double sampleSecs : new double[] {0.009, 0.014}) {
            FourWheels wheels = new FourWheels();
            wheels.sampleSecs = sampleSecs;
            wheels.samples(20);
            wheels.samples(2, 1);
            wheels.truth[1] += NORMAL_LIMIT + 0.001 - 4.0 * sampleSecs;
            wheels.sample();
            assertEquals(Reject.JUMP, wheels.guard.reject(1), sampleSecs + " s");
        }
    }

    /** Only one module goes on for the whole pause. Alone it says nothing, but its distance counts too. */
    @Test
    void theOneModuleThatIsNotLateWaitsForTheOthers() {
        for (int samples = 1; samples <= 9; samples++) {
            FourWheels wheels = new FourWheels();
            wheels.samples(20);
            double before = wheels.guard.positions()[0].distance;
            for (int i = 0; i < samples; i++) {
                sampleWithLate(wheels, new boolean[] {false, true, true, true});
                assertEquals(before, wheels.guard.positions()[0].distance, "it waits");
            }
            sampleWithLate(wheels, NONE);
            for (int i = 0; i < 4; i++) {
                assertEquals(
                        before + 4.0 * (samples + 1) * SAMPLE_SECS,
                        wheels.guard.positions()[i].distance,
                        1e-9,
                        i + " after " + samples);
                assertEquals(0, wheels.guard.rejectCount(i), "late is not bad");
            }
        }
    }

    /** While two others are good they stand in for a late module, so its own distance must not count too. */
    @Test
    void aModuleThatIsLateAloneDoesNotCountTwice() {
        for (int samples = 1; samples <= 10; samples++) {
            FourWheels wheels = new FourWheels();
            wheels.samples(20);
            for (int i = 0; i < samples; i++) {
                sampleWithLate(wheels, new boolean[] {true, false, false, true});
            }
            sampleWithLate(wheels, NONE);
            assertEquals(Reject.NONE, wheels.guard.reject(0), "it goes on where the others say it is");
            assertEquals(0, wheels.guard.rejectCount(0), "late is not bad");
            wheels.samples(3);
            double counted = wheels.truth[0] - 4.0 * SAMPLE_SECS;
            for (int i = 0; i < 4; i++) {
                assertEquals(counted, wheels.guard.positions()[i].distance, 1e-9, i + " after " + samples);
            }
        }
    }

    /** A module that was never heard has nothing to bring: the others don't wait for it. */
    @Test
    void nobodyWaitsForAModuleThatWasNeverHeard() {
        FourWheels wheels = new FourWheels();
        boolean[] last = {false, false, false, true};
        sampleWithLate(wheels, last);
        sampleWithLate(wheels, last);
        assertEquals(Reject.NONE, wheels.guard.reject(0));
        assertEquals(4.0 * SAMPLE_SECS, wheels.guard.positions()[0].distance, 1e-9);
    }

    /** Waiting makes no room for a count that starts anew, nor for a pause that was too long. */
    @Test
    void whatComesAfterTheWaitCanStillBeAJump() {
        for (int samples : new int[] {4, 9, 15}) {
            FourWheels wheels = new FourWheels();
            wheels.samples(20);
            for (int i = 0; i < samples; i++) {
                sampleWithLate(wheels, new boolean[] {true, true, true, true});
            }
            boolean gaveUp = samples == 15; // 60 ms
            assertEquals(gaveUp, wheels.guard.isHolding(), samples + " samples");
            double before = wheels.guard.positions()[2].distance;
            wheels.truth[2] = -0.25;
            sampleWithLate(wheels, NONE);
            assertEquals(gaveUp ? Reject.NEW_BASELINE : Reject.JUMP, wheels.guard.reject(2));
            assertEquals(gaveUp ? Reject.NEW_BASELINE : Reject.NONE, wheels.guard.reject(0));
            double went = gaveUp ? 0.0 : 4.0 * SAMPLE_SECS * (samples + 1);
            assertEquals(went, wheels.guard.positions()[2].distance - before, 1e-9);
        }
    }

    /**
     * The angle of two modules is a little old, then right again, while the robot drives straight on.
     * What they add when they are heard again must not count a second time what the others said.
     */
    @Test
    void twoModulesWithAnOldAngleDoNotCountTwice() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        for (int sample = 0; sample < 60; sample++) {
            boolean old = sample >= 30 && sample < 35;
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            double before = sample < 30 ? 3.0 * SAMPLE_SECS * sample : 3.0 * SAMPLE_SECS * 29;
            for (int i = 0; i < 4; i++) {
                boolean stale = old && i < 2;
                raw[i] = new SwerveModulePosition(
                        stale ? before : 3.0 * SAMPLE_SECS * sample,
                        stale ? Rotation2d.fromDegrees(-90.0) : Rotation2d.ZERO);
            }
            boolean[] late = {old, old, false, false};
            boolean[] heard = {!old, !old, true, true};
            guard.update(SAMPLE_SECS * sample, heard, late, heard, raw);
            for (SwerveModulePosition position : guard.positions()) {
                assertEquals(3.0 * SAMPLE_SECS * sample, position.distance, 1e-9, "sample " + sample);
            }
        }
    }

    /** Messages come less often than samples, so some samples bring nothing. No distance drifts away. */
    @Test
    void messagesSlowerThanTheSamplesLoseNothing() {
        SwerveDriveKinematics kinematics = new SwerveDriveKinematics(MODULES);
        for (double messageSecs : new double[] {0.005, 0.007, 0.01, 0.02}) {
            OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
            SwerveModulePosition[] before = guard.positions();
            Translation2d robot = Translation2d.ZERO; // as the pose estimator does it, with a gyro
            double startedAt = Double.NaN;
            double path = 0.0;
            double[] last = new double[4];
            for (int sample = 0; sample < 5000; sample++) {
                double time = sample * SAMPLE_SECS;
                boolean[] isNew = new boolean[4];
                SwerveModulePosition[] raw = new SwerveModulePosition[4];
                for (int i = 0; i < 4; i++) {
                    double phase = i * messageSecs / 4.0;
                    double message = Math.floor((time + phase) / messageSecs + 1e-9) * messageSecs - phase;
                    isNew[i] = message > last[i] + 1e-9 || sample == 0;
                    last[i] = message;
                    raw[i] = new SwerveModulePosition(3.0 * message, Rotation2d.ZERO);
                }
                guard.update(time, ALL, NONE, isNew, raw);
                if (Double.isNaN(startedAt) && !guard.isHolding()) {
                    startedAt = time;
                }
                assertTrue(sample < 12 || startedAt < 0.045, "it starts at once");
                assertEquals(Double.isNaN(startedAt), guard.isHolding(), messageSecs + " s, " + sample);
                SwerveModulePosition[] after = guard.positions();
                Twist2d step = kinematics.toTwist2d(before, after);
                before = after;
                robot = robot.plus(new Translation2d(step.dx, step.dy));
                path += Math.hypot(step.dx, step.dy);
                if (sample >= 12) {
                    // Behind by the age of the messages, the wait for all of them, and the start: no drift
                    double behind = 3.0 * time - robot.getX();
                    String what = messageSecs + " s, sample " + sample + ", behind " + behind;
                    assertTrue(behind > -0.01 && behind < 3.0 * (3.0 * messageSecs + SAMPLE_SECS), what);
                    assertEquals(0.0, robot.getY(), 0.03, what);
                    assertEquals(robot.getX(), path, 0.02, "back and forth, " + what);
                }
            }
        }
    }

    /**
     * The robot drives a curve without turning, so all wheels steer along it, and the bus pauses again
     * and again, for all modules or for two of them. Each way back is near enough halfway between the
     * angles before and after, also after the first pause.
     */
    @Test
    void wheelsThatSteerDuringAPauseGoHalfwayBetweenTheAngles() {
        SwerveDriveKinematics kinematics = new SwerveDriveKinematics(MODULES);
        double speed = 3.0;
        double steerRate = 8.0;
        for (int silent : new int[] {2, 4, -2}) { // -2: two, and late from the start
            boolean isLate = silent < 0;
            OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
            SwerveModulePosition[] before = guard.positions();
            Translation2d robot = Translation2d.ZERO;
            double heard = 0.0;
            SwerveModulePosition last = guard.positions()[0];
            Translation2d went = Translation2d.ZERO; // the first wheel
            Translation2d wentBefore = went;
            for (int sample = 0; sample < 200; sample++) {
                double time = sample * SAMPLE_SECS;
                boolean pause = sample > 20 && sample % 20 < 9;
                heard = pause ? heard : time;
                boolean[] good = new boolean[4];
                boolean[] late = new boolean[4];
                boolean[] isNew = new boolean[4];
                SwerveModulePosition[] raw = new SwerveModulePosition[4];
                for (int i = 0; i < 4; i++) {
                    isNew[i] = !pause || i >= Math.abs(silent);
                    late[i] = isLate && !isNew[i];
                    good[i] = !late[i];
                    double says = isNew[i] ? time : heard;
                    raw[i] = new SwerveModulePosition(speed * says, new Rotation2d(steerRate * says));
                }
                guard.update(time, good, late, isNew, raw);
                SwerveModulePosition[] after = guard.positions();
                Twist2d step = kinematics.toTwist2d(before, after);
                before = after;
                robot = robot.plus(new Translation2d(step.dx, step.dy));
                went = went.plus(new Translation2d(after[0].distance - last.distance, after[0].angle));
                last = after[0];
                if (sample > 40 && sample % 20 == 9) { // heard again: this wheel went along the chord
                    double half = steerRate * 10 * SAMPLE_SECS / 2.0;
                    Rotation2d halfway = new Rotation2d(steerRate * time - half);
                    double chord = 2.0 * speed / steerRate * Math.sin(half);
                    Translation2d wrong = went.minus(wentBefore).minus(new Translation2d(chord, halfway));
                    assertEquals(0.0, wrong.getNorm(), 0.002, silent + " silent, sample " + sample);
                }
                wentBefore = sample % 20 == 19 ? went : wentBefore;
                if (!pause) {
                    if (sample > 0 && sample % 20 != 9) { // the first after a pause goes halfway
                        assertEquals(0.0, after[0].angle.minus(raw[0].angle).getRadians(), 1e-9);
                    }
                    double radius = speed / steerRate;
                    double angle = steerRate * time;
                    Translation2d right = new Translation2d(
                            radius * Math.sin(angle), radius * (1.0 - Math.cos(angle)));
                    // The angle at the end of each sample stands for all of it: up to 1.6 % of a turn's radius
                    assertEquals(0.0, robot.getDistance(right), 0.014, silent + " silent, sample " + sample);
                }
            }
        }
    }

    /** At rest the wheels still steer, and the positions say so. */
    @Test
    void theAngleFollowsAtRest() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        for (int sample = 0; sample < 20; sample++) {
            Rotation2d angle = new Rotation2d(0.05 * sample);
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            Arrays.setAll(raw, i -> new SwerveModulePosition(0.0, angle));
            guard.update(sample * SAMPLE_SECS, ALL, NONE, ALL, raw);
            if (sample > 0) {
                assertEquals(angle.getRadians(), guard.positions()[2].angle.getRadians(), 1e-9);
            }
        }
    }

    /**
     * All distance of a long pause was lost, and after it no two modules are ever heard in the same sample. They
     * must start together all the same, or the position holds for good.
     */
    @Test
    void afterALossModulesThatAreNeverHeardTogetherStartAgain() {
        for (int every : new int[] {2, 3, 5}) { // samples from one message to the next: up to 20 ms
            for (int alive : new int[] {2, 4}) {
                if (alive > every) {
                    continue; // then two do come together
                }
                for (int apart = 1; apart < every; apart++) {
                    OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
                    boolean[] answering = new boolean[4];
                    boolean[] late = new boolean[4];
                    int[] heardAt = new int[4];
                    double[] says = new double[4];
                    int startedAt = -1;
                    double counted = 0.0;
                    for (int sample = 0; sample < 300; sample++) {
                        boolean pause = sample >= 100 && sample < 120; // too long for the guard to wait
                        boolean[] isNew = new boolean[4];
                        SwerveModulePosition[] raw = new SwerveModulePosition[4];
                        for (int i = 0; i < 4; i++) {
                            int beat = alive == 2 ? i * apart : i;
                            boolean together = sample < 100 && sample % every == 0;
                            isNew[i] = i < alive && !pause && (together || (sample + beat) % every == 0);
                            heardAt[i] = isNew[i] ? sample : heardAt[i];
                            int silent = sample - heardAt[i]; // late after 20 ms, dead after 50 ms
                            answering[i] = i < alive && silent <= 5;
                            late[i] = i < alive && silent > 5 && silent <= 12;
                            says[i] = isNew[i] ? 3.0 * SAMPLE_SECS * sample : says[i];
                            raw[i] = new SwerveModulePosition(says[i], Rotation2d.ZERO);
                        }
                        guard.update(sample * SAMPLE_SECS, answering, late, isNew, raw);
                        if (sample == 119) {
                            assertTrue(guard.isHolding(), "the pause is lost");
                        } else if (sample > 119 && !guard.isHolding() && startedAt < 0) {
                            startedAt = sample;
                        } else if (startedAt > 0 && sample > startedAt) {
                            assertFalse(guard.isHolding(), "it goes on, sample " + sample);
                        }
                        counted = sample == 150 ? guard.positions()[0].distance : counted;
                    }
                    String what = alive + " modules, every " + every + " samples, apart " + apart;
                    assertTrue(startedAt > 0 && startedAt <= 121 + 2 * every, what + ": " + startedAt);
                    double went = guard.positions()[0].distance - counted;
                    assertEquals(3.0 * SAMPLE_SECS * 149, went, 0.1, what);
                }
            }
        }
    }

    /** Two modules carry the position, and two others are only heard in the samples between. All count. */
    @Test
    void modulesHeardBetweenTheOthersStartToo() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        for (int sample = 0; sample < 60; sample++) {
            boolean[] answering = {true, true, sample >= 20, sample >= 20};
            boolean even = sample % 2 == 0;
            boolean[] isNew = {even, even, sample > 20 && !even, sample > 20 && !even};
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            for (int i = 0; i < 4; i++) {
                int says = i < 2 == even ? sample : sample - 1;
                raw[i] = new SwerveModulePosition(3.0 * SAMPLE_SECS * says, Rotation2d.ZERO);
            }
            guard.update(sample * SAMPLE_SECS, answering, NONE, isNew, raw);
            if (sample > 24) {
                assertEquals(Reject.NONE, guard.reject(2), "sample " + sample);
                assertEquals(Reject.NONE, guard.reject(3), "sample " + sample);
                assertFalse(guard.isHolding());
            }
        }
    }

    /** Two pairs of modules disagree by some centimeters. The position must not go back and forth. */
    @Test
    void pairsThatDisagreeAndTakeTurnsDoNotShakeThePosition() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        SwerveDriveKinematics kinematics = new SwerveDriveKinematics(MODULES);
        SwerveModulePosition[] before = guard.positions();
        double path = 0.0;
        double x = 0.0;
        for (int sample = 0; sample < 500; sample++) {
            SwerveModulePosition[] raw = new SwerveModulePosition[4];
            boolean[] isNew = new boolean[4];
            for (int i = 0; i < 4; i++) {
                isNew[i] = sample < 20 || (i < 2) == (sample % 2 == 0);
                double slipped = i < 2 && sample >= 100 ? 0.05 : 0.0;
                int says = isNew[i] ? sample : sample - 1;
                raw[i] = new SwerveModulePosition(3.0 * SAMPLE_SECS * says + slipped, Rotation2d.ZERO);
            }
            guard.update(sample * SAMPLE_SECS, ALL, NONE, isNew, raw);
            SwerveModulePosition[] after = guard.positions();
            Twist2d step = kinematics.toTwist2d(before, after);
            before = after;
            path += Math.hypot(step.dx, step.dy);
            x += step.dx;
            assertTrue(step.dx > -1e-9, "back by " + step.dx + " at " + sample);
        }
        assertEquals(3.0 * SAMPLE_SECS * 499, x, 0.05);
        assertEquals(x, path, 1e-6);
    }

    /** All modules take turns: in one sample the drive messages come, in the next only the steering. */
    @Test
    void driveMessagesInEverySecondSampleLoseNothing() {
        FourWheels wheels = new FourWheels();
        wheels.samples(20);
        for (int i = 0; i < 100; i++) {
            sampleWithLate(wheels, new boolean[] {i % 2 == 0, i % 2 == 0, i % 2 == 1, i % 2 == 1});
            assertFalse(wheels.guard.isHolding());
        }
        wheels.samples(2);
        assertEquals(wheels.truth[0] - 4.0 * SAMPLE_SECS, wheels.guard.positions()[0].distance, 1e-9);
    }

    /** When the late ones turn out to be dead, the guard holds and says so. */
    @Test
    void modulesThatAreLateForTooLongAreDead() {
        FourWheels wheels = new FourWheels();
        wheels.samples(20);
        for (int i = 0; i < 10; i++) {
            sampleWithLate(wheels, new boolean[] {false, true, true, true});
        }
        assertFalse(wheels.guard.isHolding());
        Arrays.fill(wheels.late, false);
        wheels.sample(1, 2, 3);
        assertTrue(wheels.guard.isHolding());
        assertEquals(Reject.NOT_ANSWERING, wheels.guard.reject(1));
        assertEquals(1, wheels.guard.rejectCount(1));
    }

    /** What a dead module reports does not hide a pause of the others. */
    @Test
    void aDeadModulesReadingsDoNotHideAPause() {
        FourWheels wheels = new FourWheels();
        wheels.samples(50);
        wheels.answering[3] = false;
        wheels.samples(10);
        wheels.samples(8, 0, 1, 2); // the dead one reports something else each time
        wheels.sample();
        assertEquals(Reject.NONE, wheels.guard.reject(0));
        double counted = wheels.truth[0] - 4.0 * SAMPLE_SECS;
        assertEquals(counted, wheels.guard.positions()[0].distance, 1e-9);
        assertEquals(counted, wheels.guard.positions()[3].distance, 1e-9, "the others stand in");
    }

    /** Nor does the reading of a module that dies in the middle of the pause, or is no real number. */
    @Test
    void aModuleThatDiesDuringAPauseDoesNotHideIt() {
        for (boolean notANumber : new boolean[] {false, true}) {
            FourWheels wheels = new FourWheels();
            wheels.samples(50);
            wheels.samples(4, 0, 1, 2, 3);
            wheels.reported[3] = notANumber ? Double.NaN : 0.0;
            wheels.answering[3] = notANumber;
            wheels.samples(4, 0, 1, 2, 3);
            wheels.sample(3);
            assertEquals(Reject.NONE, wheels.guard.reject(0), "not a number " + notANumber);
        }
    }

    /** The bus pauses before the speed of a module that just came back is known: nothing is lost. */
    @Test
    void aPauseRightAfterOneModuleComesBackLosesNothing() {
        for (int samples = 1; samples <= 8; samples++) {
            FourWheels wheels = new FourWheels();
            wheels.samples(50);
            wheels.answering[1] = false;
            wheels.samples(25);
            wheels.answering[1] = true;
            wheels.samples(samples);
            wheels.samples(8, 0, 1, 2, 3);
            wheels.samples(5);
            double counted = wheels.truth[1] - 4.0 * SAMPLE_SECS;
            for (int i = 0; i < 4; i++) {
                assertEquals(
                        counted, wheels.guard.positions()[i].distance, 1e-9, i + " after " + samples);
            }
        }
    }

    /**
     * When all of them just came back nobody knows a speed yet, so that one pause is lost: a known
     * limit. It is lost once, and no more than it brought.
     */
    @Test
    void aPauseRightAfterAllModulesComeBackIsLostOnce() {
        FourWheels wheels = new FourWheels();
        wheels.samples(2);
        wheels.samples(8, 0, 1, 2, 3);
        wheels.samples(50);
        assertEquals(1, wheels.guard.rejectCount(0));
        double lost = wheels.truth[0] - 4.0 * SAMPLE_SECS - wheels.guard.positions()[0].distance;
        assertEquals(4.0 * 9 * SAMPLE_SECS, lost, 1e-9);

        // After six steps, 24 ms, their speeds are known
        wheels = new FourWheels();
        wheels.samples(7);
        wheels.samples(8, 0, 1, 2, 3);
        wheels.samples(50);
        assertEquals(0, wheels.guard.rejectCount(0));
    }

    /** The first sample sets the starting positions; then the pose starts at the origin. */
    private void start() {
        roll(0.0, 0.02);
        drive.setPose(Pose2d.ZERO);
    }

    @Test
    void normalDrivingIsUnchanged() {
        start();
        roll(3.0, 1.0);
        assertEquals(3.0, drive.getPose().getX(), 1e-6);
        assertEquals(0.0, drive.getPose().getY(), 1e-6);
    }

    @Test
    void aDeadModuleDoesNotShortenTheDrive() {
        start();
        io[1].answering = false;
        roll(2.0, 2.0);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);
    }

    @Test
    void twoDeadModulesStillLeaveEnough() {
        start();
        io[0].answering = false;
        io[3].answering = false;
        roll(2.0, 2.0);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
    }

    @Test
    void aDeadModuleDoesNotTurnTheRobotWhenTheGyroIsOut() {
        start();
        gyro.connected = false;
        io[1].answering = false;
        roll(2.0, 2.0);
        assertEquals(0.0, drive.getRotation().getDegrees(), 0.1);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
    }

    /** With the gyro out the heading comes from the wheels: a real turn must show, and only that. */
    @Test
    void aTurnWithTheGyroOutAndAModuleDeadIsStillMeasured() {
        for (int i = 0; i < io.length; i++) {
            // Each wheel at right angles to its arm: positive speed turns the robot left in place.
            io[i].turnRad = Math.atan2(MODULES[i].getX(), -MODULES[i].getY());
        }
        gyro.connected = false;
        start();
        io[1].answering = false;
        double turnRadPerSec = 1.0;
        roll(turnRadPerSec * MODULES[0].getNorm(), 1.5);
        assertEquals(1.5, drive.getRotation().getRadians(), 0.01);
        assertEquals(0.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);

        roll(-turnRadPerSec * MODULES[0].getNorm(), 1.0);
        assertEquals(0.5, drive.getRotation().getRadians(), 0.01);
    }

    @Test
    void aModuleThatComesBackIsUsedAgainWithNoJump() {
        start();
        roll(2.0, 0.5);
        io[2].answering = false;
        roll(2.0, 1.0);
        io[2].answering = true;
        roll(2.0, 0.5);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);

        // Only modules 1 and 2 left: module 2 must be one that counts again.
        io[0].answering = false;
        io[3].answering = false;
        roll(2.0, 1.0);
        assertEquals(6.0, drive.getPose().getX(), 0.02);
    }

    /** A CANivore that loses its link: everything reads zero for 1.3 s, then comes back. */
    @Test
    void anAllZeroBurstHoldsThePosition() {
        start();
        roll(3.0, 2.0);
        for (FakeModuleIO module : io) {
            module.answering = false;
            module.reportZero = true;
        }
        roll(0.0, 1.3);
        assertEquals(6.0, drive.getPose().getX(), 0.05);
        for (FakeModuleIO module : io) {
            module.answering = true;
        }
        roll(3.0, 1.0);
        assertEquals(9.0, drive.getPose().getX(), 0.05);
    }

    /** The same burst while the motors still claim to answer: the jumps themselves are rejected. */
    @Test
    void aBurstOfZerosThatLooksHealthyIsRejectedAsAJump() {
        start();
        roll(3.0, 2.0);
        for (FakeModuleIO module : io) {
            module.reportOffsetMeters = -module.trueMeters;
        }
        roll(0.0, 1.3);
        assertEquals(6.0, drive.getPose().getX(), 0.05, "the jump to zero moved the robot");
        for (FakeModuleIO module : io) {
            module.reportOffsetMeters = 0.0;
        }
        roll(3.0, 1.0);
        assertEquals(9.0, drive.getPose().getX(), 0.05);
    }

    /**
     * The motors come back in the middle of a loop. Its first samples are still zeros: were they
     * taken as good, the step from zero to the real 0.1 m would count as travel.
     */
    @Test
    void motorsThatComeBackMidLoopDoNotMoveTheRobot() {
        start();
        roll(1.0, 0.1);
        for (FakeModuleIO module : io) {
            module.answering = false;
            module.reportZero = true;
        }
        roll(0.0, 0.1);
        for (FakeModuleIO module : io) {
            module.answering = true;
            module.firstGoodSample = 3;
        }
        roll(0.0, 0.02);
        for (FakeModuleIO module : io) {
            module.firstGoodSample = 0;
        }
        roll(0.0, 0.1);
        assertEquals(0.1, drive.getPose().getX(), 0.005);
    }

    @Test
    void theAlertIsOnOnlyWhileThePositionHolds() {
        assertFalse(isHeldAlertOn());
        start(); // the first sample only sets the baselines
        assertFalse(isHeldAlertOn(), "no alert from starting up");
        io[0].answering = false;
        io[1].answering = false;
        roll(1.0, 0.1);
        assertFalse(isHeldAlertOn(), "two good modules are enough");
        io[2].answering = false;
        roll(1.0, 0.1);
        assertTrue(isHeldAlertOn());
        for (FakeModuleIO module : io) {
            module.answering = true;
        }
        roll(1.0, 0.1);
        assertFalse(isHeldAlertOn(), "clears when the modules are back");
    }

    private static boolean isHeldAlertOn() {
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.text.startsWith("Too few swerve modules"));
    }

    /**
     * The readings repeat for a loop and then go on where the wheels would be by now. The drive passes
     * on whether messages of the drive motors came (1) or not (0), which is a pause. A module that does
     * not say so is taken to have heard them (2).
     */
    @Test
    void theDriveKnowsAPauseByTheMessages() {
        for (int heard = 0; heard <= 2; heard++) {
            start();
            roll(4.0, 0.2);
            for (FakeModuleIO module : io) {
                module.tellsNews = heard != 2;
                module.driveIsNew = heard != 0;
            }
            double before = drive.getPose().getX();
            roll(0.0, 0.04);
            for (FakeModuleIO module : io) {
                module.driveIsNew = true;
                module.trueMeters += 4.0 * 0.04;
            }
            roll(4.0, 0.02);
            // The step itself is dropped, not what comes after it
            double wanted = heard == 0 ? 4.0 * 0.06 : 4.0 * (0.02 - SAMPLE_SECS);
            assertEquals(before + wanted, drive.getPose().getX(), 1e-6, "heard " + heard);
        }
    }

    /** All modules late for two loops: the drive passes that on, waits, and gets all of the distance. */
    @Test
    void aPauseOfAllModulesLosesNothingInTheDrive() {
        start();
        roll(3.0, 0.5);
        for (boolean late : new boolean[] {true, false}) {
            double before = drive.getPose().getX();
            for (FakeModuleIO module : io) {
                module.answering = false;
                module.late = late;
                module.driveIsNew = false;
            }
            roll(3.0, 0.04);
            assertEquals(before, drive.getPose().getX(), 1e-6);
            assertEquals(!late, isHeldAlertOn(), "late " + late);
            for (FakeModuleIO module : io) {
                module.answering = true;
                module.driveIsNew = true;
            }
            roll(3.0, 0.1);
            double lost = 3.0 * (0.04 + SAMPLE_SECS); // dead ones start over
            assertEquals(before + 3.0 * 0.14 - (late ? 0.0 : lost), drive.getPose().getX(), 1e-6);
        }
    }

    @Test
    void aRebootedDriveMotorRestartsWithNoJump() {
        start();
        roll(2.0, 1.0);
        io[0].reportOffsetMeters = -io[0].trueMeters;
        roll(2.0, 1.0);
        assertEquals(4.0, drive.getPose().getX(), 0.02);
        assertEquals(0.0, drive.getPose().getY(), 0.02);
    }

    /** A late frame makes the drive give newer corrections again: none from before the reset. */
    @Test
    void aPoseResetForgetsEarlierVisionCorrections() {
        RobotController.setTimeSource(() -> Math.round(loopStart * 1e9)); // as AdvantageKit does
        try {
            start();
            roll(0.0, 1.0);
            Matrix<N3, N1> trusted = VecBuilder.fill(0.01, 0.01, Double.POSITIVE_INFINITY);
            drive.addVisionMeasurement(new Pose2d(5.0, 3.0, Rotation2d.ZERO), clock - 0.02, trusted);
            assertTrue(drive.getPose().getX() > 1.0, "vision reaches the pose: " + drive.getPose());

            drive.setPose(Pose2d.ZERO);
            double resetTime = clock;
            for (FakeModuleIO module : io) {
                module.timestamps = new double[0];
            }
            drive.periodic(); // the rest of that loop, had the reset come before the drive's part
            roll(0.0, 0.1);
            // Taken before the reset, and only here now.
            drive.addVisionMeasurement(new Pose2d(5.0, 3.0, Rotation2d.ZERO), resetTime - 0.05, trusted);
            // In the last loop before the reset, after its newest sample.
            drive.addVisionMeasurement(new Pose2d(5.0, 3.0, Rotation2d.ZERO), resetTime + 0.004, trusted);
            assertEquals(0.0, drive.getPose().getX(), 1e-6);
            assertEquals(0.0, drive.getPose().getY(), 1e-6);
            // Taken after it, this one counts, and brings back nothing from before.
            drive.addVisionMeasurement(new Pose2d(0.0, 1.0, Rotation2d.ZERO), clock - 0.02, trusted);
            assertEquals(0.0, drive.getPose().getX(), 1e-6);
            assertTrue(drive.getPose().getY() > 0.2, "vision still works: " + drive.getPose());
        } finally {
            RobotController.setTimeSource(RobotController::getMonotonicTime);
        }
    }

    @Test
    void aPoseResetDuringAnOutageHolds() {
        start();
        io[3].answering = false;
        roll(2.0, 1.0);
        drive.setPose(new Pose2d(1.0, 2.0, Rotation2d.ZERO));
        assertEquals(1.0, drive.getPose().getX(), 1e-9);
        roll(2.0, 1.0);
        assertEquals(3.0, drive.getPose().getX(), 0.02);
        assertEquals(2.0, drive.getPose().getY(), 0.02);
    }

    // --- The guard alone ----------------------------------------------------------------------

    private static SwerveModulePosition[] positions(double meters) {
        SwerveModulePosition[] out = new SwerveModulePosition[4];
        Arrays.setAll(out, i -> new SwerveModulePosition(meters, Rotation2d.ZERO));
        return out;
    }

    private static final boolean[] ALL = {true, true, true, true};
    private static final boolean[] NONE = {false, false, false, false};

    @Test
    void theMissingModuleGetsTheMotionOfATurningRobot() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NONE, ALL, positions(0.0));
        // Robot motion: 1 cm forward, 0.5 cm left and 0.02 rad counterclockwise.
        double dTheta = 0.02;
        SwerveModulePosition[] raw = new SwerveModulePosition[4];
        Translation2d[] expected = new Translation2d[4];
        for (int i = 0; i < 4; i++) {
            expected[i] =
                    new Translation2d(
                            0.01 - dTheta * MODULES[i].getY(), 0.005 + dTheta * MODULES[i].getX());
            raw[i] =
                    new SwerveModulePosition(
                            expected[i].getNorm(),
                            new Rotation2d(Math.atan2(expected[i].getY(), expected[i].getX())));
        }
        raw[2] = new SwerveModulePosition(0.0, Rotation2d.ZERO); // frozen
        guard.update(0.02, new boolean[] {true, true, false, true}, NONE, ALL, raw);

        assertEquals(dTheta, guard.headingChangeRad(), 1e-9);
        SwerveModulePosition filled = guard.positions()[2];
        assertEquals(expected[2].getNorm(), filled.distance, 1e-9);
        assertEquals(Math.atan2(expected[2].getY(), expected[2].getX()), filled.angle.getRadians(), 1e-9);
        assertEquals(Reject.NOT_ANSWERING, guard.reject(2));
        assertEquals(1, guard.rejectCount(2));
        assertFalse(guard.isHolding());
    }

    @Test
    void aReadingThatIsNotARealNumberNeverReachesTheEstimator() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NONE, ALL, positions(0.0));
        SwerveModulePosition[] raw = positions(0.01);
        raw[0] = new SwerveModulePosition(Double.NaN, Rotation2d.ZERO);
        guard.update(0.02, ALL, NONE, ALL, raw);
        assertEquals(Reject.NOT_FINITE, guard.reject(0));
        assertEquals(0.01, guard.positions()[0].distance, 1e-9);
        guard.update(0.04, ALL, NONE, ALL, positions(0.02)); // the good reading after it is only a baseline
        assertEquals(Reject.NEW_BASELINE, guard.reject(0));
        guard.update(0.06, ALL, NONE, ALL, positions(0.03));
        assertEquals(Reject.NONE, guard.reject(0));
        assertEquals(0.03, guard.positions()[0].distance, 1e-9);
    }

    @Test
    void aBadAngleIsLeftOutToo() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NONE, ALL, positions(0.0));
        SwerveModulePosition[] raw = positions(0.01);
        raw[1] = new SwerveModulePosition(0.01, new Rotation2d(Double.NaN));
        guard.update(0.02, ALL, NONE, ALL, raw);
        assertEquals(Reject.NOT_FINITE, guard.reject(1));
        assertEquals(0.01, guard.positions()[1].distance, 1e-9);
    }

    @Test
    void aJumpIsCountedOnceAndABaselineIsNot() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NONE, ALL, positions(0.0));
        assertEquals(Reject.NEW_BASELINE, guard.reject(3));
        assertEquals(0, guard.rejectCount(3), "a first reading is not a bad one");
        SwerveModulePosition[] raw = positions(0.01);
        raw[3] = new SwerveModulePosition(-5.0, Rotation2d.ZERO);
        guard.update(0.02, ALL, NONE, ALL, raw);
        assertEquals(Reject.JUMP, guard.reject(3));
        assertEquals(1, guard.rejectCount(3));
        assertEquals(0.01, guard.positions()[3].distance, 1e-9);
        raw = positions(0.02);
        raw[3] = new SwerveModulePosition(-4.99, Rotation2d.ZERO);
        guard.update(0.04, ALL, NONE, ALL, raw);
        assertEquals(Reject.NONE, guard.reject(3));
        assertEquals(1, guard.rejectCount(3));
    }

    /** The fewest modules that can do it, on a robot that turns in place. */
    @Test
    void twoGoodModulesGiveTheTurn() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NONE, ALL, positions(0.0));
        double dTheta = 0.02;
        SwerveModulePosition[] raw = positions(0.0);
        for (int i = 0; i < 2; i++) {
            Translation2d arm = MODULES[i];
            raw[i] =
                    new SwerveModulePosition(
                            dTheta * arm.getNorm(),
                            new Rotation2d(Math.atan2(arm.getX(), -arm.getY())));
        }
        guard.update(0.02, new boolean[] {true, true, false, false}, NONE, ALL, raw);
        assertFalse(guard.isHolding());
        assertEquals(dTheta, guard.headingChangeRad(), 1e-9);
        for (int i = 2; i < 4; i++) {
            SwerveModulePosition now = guard.positions()[i];
            Translation2d went = new Translation2d(now.distance, now.angle);
            assertEquals(-dTheta * MODULES[i].getY(), went.getX(), 1e-9);
            assertEquals(dTheta * MODULES[i].getX(), went.getY(), 1e-9);
        }
    }

    @Test
    void aLongGapBetweenSamplesAllowsTheTravelThatFitsIt() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NONE, ALL, positions(0.0));
        guard.update(0.2, ALL, NONE, ALL, positions(0.8)); // 4 m/s through a 0.2 s stall
        assertEquals(0.8, guard.positions()[0].distance, 1e-9);
    }

    @Test
    void fewerThanTwoGoodModulesHold() {
        OdometryGuard guard = new OdometryGuard(MODULES, MAX_SPEED);
        guard.update(0.0, ALL, NONE, ALL, positions(0.0));
        guard.update(0.02, new boolean[] {true, false, false, false}, NONE, ALL, positions(0.05));
        assertTrue(guard.isHolding());
        assertEquals(0.0, guard.positions()[0].distance, 1e-9);
        assertEquals(0.0, guard.headingChangeRad(), 0.0);
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(MODULES[0]),
                module(MODULES[1]),
                module(MODULES[2]),
                module(MODULES[3]),
                MAX_SPEED,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                null,
                null,
                null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(Translation2d location) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = location.getX();
        m.LocationY = location.getY();
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }
}
