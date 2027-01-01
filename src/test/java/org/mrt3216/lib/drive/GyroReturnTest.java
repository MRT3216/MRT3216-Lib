// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.Pigeon2;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;

/**
 * A Pigeon that goes silent while the robot turns, then comes back, all the way through: Phoenix's
 * simulated Pigeon, {@link PhoenixOdometryThread}'s own sampling, {@link GyroIOPigeon2} and {@link
 * SwerveDrive}. Only the wheels are scripted.
 */
class GyroReturnTest {
    private static final int PIGEON_ID = 32;
    private static final double RATE_HZ = 250.0;
    private static final double LIMIT_SECS = 10.0;
    private static final double WHEEL_RADIUS = 0.05;
    private static final double METERS_PER_SAMPLE = 0.02;
    private static final double[] SPIN_ANGLES_DEGREES = {135, 45, -135, -45};

    private final PhoenixOdometryThread thread = new PhoenixOdometryThread(); // sampled by hand
    private final Wheels[] wheels = {new Wheels(), new Wheels(), new Wheels(), new Wheels()};
    private double clock = 0.0;
    private double expectedX = 0.0;
    private double expectedY = 0.0;

    /** What the Pigeon's IO gave the drive this loop. */
    private double[] yawSamples = {};

    private boolean[] yawIsNew = {};

    private double newestYaw = 0.0;

    /**
     * The thread samples the yaw from before the outage twice more, and only then a new frame comes in.
     * The loop that reads both must not turn the robot back, not for one sample: the robot drives, so a
     * wrong heading also shows in its position. Small turns count too: they are no jump. One of the old
     * samples can also be queued only after that loop, when the thread was in the middle of it. In a
     * long silence Phoenix reports the reads as failed; the time of the last frame must not move then.
     */
    @ParameterizedTest
    @CsvSource({
        "60, 0, 0, 0", "60, 1, 0, 0", "6, 0, 0, 0", "6, 1, 0, 0", "60, 0, 1, 0", "6, 0, 1, 0",
        "60, 0, 1, 1.5", "6, 1, 0, 1.5"
    })
    void samplesFromBeforeAnOutageDoNotTurnTheRobotBack(
            double turnDegrees, int freshSamples, int lateSamples, double silentSecs)
            throws InterruptedException, ReflectiveOperationException {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        try (Pigeon2 pigeon = new Pigeon2(PIGEON_ID, bus)) {
            GyroIOPigeon2Test.awaitAnswer(pigeon);
            GyroIOPigeon2 io = new GyroIOPigeon2(config(bus), pigeon, thread);
            StatusSignal<Angle> yaw = pigeon.getYaw().clone();
            SwerveDrive drive =
                    new SwerveDrive(config(bus), spied(io), wheels[0], wheels[1], wheels[2], wheels[3]);
            awaitYaw(yaw, 0.0);
            loopUntilYawIsUsed(drive, true);
            straightLoop(drive, 1);
            drive.setPose(Pose2d.ZERO);

            GyroIOPigeon2Test.setRates(pigeon, 0.0); // 0 stops the frames
            loopUntilYawIsUsed(drive, false);
            pigeon.getSimState().setRawYaw(turnDegrees);
            for (int i = 0; i < 20; i++) {
                sample(1, turnDegrees / 20, 0.0);
                drive.periodic();
            }
            double lastFrame = PhoenixOdometryThread.frameTime(yaw.refresh(false));
            for (long end = System.nanoTime() + (long) (silentSecs * 1e9); System.nanoTime() < end; ) {
                sample(1, 0.0, 0.0);
                drive.periodic();
                assertEquals(lastFrame, PhoenixOdometryThread.frameTime(yaw.refresh(false)));
                assertEquals(lastFrame, PhoenixOdometryThread.frameTime(pigeon.getYaw()), "a second copy");
            }
            // Phoenix fails the read once the last frame is 0.3 s old (measured here). A busy computer can
            // take that long to get here, so a short silence is only called one when it really was.
            double silence = Utils.getCurrentTimeSeconds() - lastFrame;
            if (silentSecs > 1.0) {
                assertFalse(yaw.getStatus().isOK(), "a long silence is a failed read");
            } else if (silence < 0.28) {
                assertTrue(yaw.getStatus().isOK(), "a short silence is not");
            }
            assertEquals(turnDegrees, drive.getRotation().getDegrees(), 0.01, "the wheels turned it");

            sample(2, 0.0, METERS_PER_SAMPLE);
            GyroIOPigeon2Test.setRates(pigeon, RATE_HZ);
            awaitYaw(yaw, turnDegrees);
            sample(freshSamples, 0.0, METERS_PER_SAMPLE);
            List<Runnable> late = lateSamples > 0 ? holdBackLastSample(io) : List.of();
            drive.periodic();
            int samples = 2 + freshSamples - lateSamples;
            assertEquals(samples, yawSamples.length, "the return loop's samples");
            for (int i = 0; i < samples; i++) {
                assertEquals(i < 2 ? 0.0 : turnDegrees, yawSamples[i], 0.01, "sample " + i);
                assertEquals(i >= 2, yawIsNew[i], "sample " + i);
            }
            assertEquals(turnDegrees, newestYaw, 0.01, "the gyro is back");
            assertDroveStraight(drive, turnDegrees, samples);
            if (lateSamples > 0) {
                late.forEach(Runnable::run);
                straightLoop(drive, 1);
                assertEquals(0.0, yawSamples[0], 0.01, "still from before the outage");
                assertFalse(yawIsNew[0]);
                assertTrue(yawIsNew[1]);
                assertDroveStraight(drive, turnDegrees, 2);
            }

            for (int loop = 1; loop <= 40; loop++) { // past the half second of GyroHeading
                straightLoop(drive, 2);
                assertDroveStraight(drive, turnDegrees, 2);
            }
            // On a busy computer frames can stay away for a moment again, and then the wheels stand in.
            for (long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
                    !drive.isGyroYawFromGyro() && System.nanoTime() < end; ) {
                straightLoop(drive, 1);
                assertDroveStraight(drive, turnDegrees, 1);
            }
            assertTrue(drive.isGyroYawFromGyro());
        }
    }

    /** Takes the last sample out of every queue, and returns what puts it back. */
    private List<Runnable> holdBackLastSample(GyroIOPigeon2 io) throws ReflectiveOperationException {
        List<Runnable> putBack = new ArrayList<>();
        for (String name : new String[] {"yawPositionQueue", "yawTimestampQueue", "yawFrameTimeQueue"}) {
            Field field = GyroIOPigeon2.class.getDeclaredField(name);
            field.setAccessible(true);
            @SuppressWarnings("unchecked")
            Queue<Double> queue = (Queue<Double>) field.get(io);
            List<Double> samples = new ArrayList<>(queue);
            queue.clear();
            queue.addAll(samples.subList(0, samples.size() - 1));
            putBack.add(() -> queue.add(samples.get(samples.size() - 1)));
        }
        for (Wheels wheel : wheels) {
            wheel.holdBackLast();
            putBack.add(wheel::putBack);
        }
        return putBack;
    }

    /** Heading and position after {@code samples} more samples straight ahead. */
    private void assertDroveStraight(SwerveDrive drive, double headingDegrees, int samples) {
        double heading = Math.toRadians(headingDegrees);
        expectedX += samples * METERS_PER_SAMPLE * Math.cos(heading);
        expectedY += samples * METERS_PER_SAMPLE * Math.sin(heading);
        assertEquals(headingDegrees, drive.getRotation().getDegrees(), 0.01);
        assertEquals(expectedX, drive.getPose().getX(), 1e-4);
        assertEquals(expectedY, drive.getPose().getY(), 1e-4);
    }

    private void straightLoop(SwerveDrive drive, int samples) throws InterruptedException {
        sample(samples, 0.0, METERS_PER_SAMPLE);
        drive.periodic();
    }

    /** At rest, until the IO passes on the yaw samples, or no longer does. */
    private void loopUntilYawIsUsed(SwerveDrive drive, boolean used) throws InterruptedException {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        do {
            sample(1, 0.0, 0.0);
            drive.periodic();
        } while (yawSamples.length > 0 != used && System.nanoTime() < end);
        assertEquals(used, yawSamples.length > 0, "yaw samples passed on");
    }

    /** The thread takes samples of the yaw, the wheels one step for each. */
    private void sample(int count, double turnDegrees, double forwardMeters)
            throws InterruptedException {
        for (int i = 0; i < count; i++) {
            thread.sampleOnce();
            clock += 0.02;
            for (int wheel = 0; wheel < 4; wheel++) {
                if (turnDegrees != 0.0) {
                    double meters = Math.hypot(0.3, 0.3) * Math.toRadians(turnDegrees);
                    wheels[wheel].roll(clock, meters, SPIN_ANGLES_DEGREES[wheel]);
                } else {
                    wheels[wheel].roll(clock, forwardMeters, 0.0);
                }
            }
        }
    }

    private static void awaitYaw(StatusSignal<Angle> yaw, double degrees) {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        do {
            yaw.waitForUpdate(0.25, false);
        } while (!(PhoenixOdometryThread.isArriving(yaw)
                        && Math.abs(yaw.getValueAsDouble() - degrees) < 0.01)
                && System.nanoTime() < end);
        assertEquals(degrees, yaw.getValueAsDouble(), 0.01, "the simulated yaw never came");
        assertTrue(PhoenixOdometryThread.isArriving(yaw), "only an old reading of the simulated yaw");
    }

    private GyroIO spied(GyroIO io) {
        return new GyroIO() {
            @Override
            public void updateInputs(GyroIOInputs inputs) {
                io.updateInputs(inputs);
                newestYaw = inputs.yawPosition.getDegrees();
                yawIsNew = inputs.odometryYawIsNew;
                yawSamples = new double[inputs.odometryYawPositions.length];
                for (int i = 0; i < yawSamples.length; i++) {
                    yawSamples[i] = inputs.odometryYawPositions[i].getDegrees();
                }
            }
        };
    }

    /** One module's scripted samples since the last loop. */
    private static final class Wheels implements ModuleIO {
        private final List<Double> times = new ArrayList<>();
        private final List<Double> positionsRad = new ArrayList<>();
        private final List<Rotation2d> angles = new ArrayList<>();
        private double meters = 0.0;
        private double heldTime;
        private double heldPositionRad;
        private Rotation2d heldAngle;

        void holdBackLast() {
            heldTime = times.remove(times.size() - 1);
            heldPositionRad = positionsRad.remove(positionsRad.size() - 1);
            heldAngle = angles.remove(angles.size() - 1);
        }

        void putBack() {
            times.add(heldTime);
            positionsRad.add(heldPositionRad);
            angles.add(heldAngle);
        }

        void roll(double time, double deltaMeters, double angleDegrees) {
            meters += deltaMeters;
            times.add(time);
            positionsRad.add(meters / WHEEL_RADIUS);
            angles.add(Rotation2d.fromDegrees(angleDegrees));
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.odometryTimestamps = times.stream().mapToDouble(t -> t).toArray();
            inputs.odometryDrivePositionsRad = positionsRad.stream().mapToDouble(p -> p).toArray();
            inputs.odometryTurnPositions = angles.toArray(new Rotation2d[0]);
            times.clear();
            positionsRad.clear();
            angles.clear();
        }
    }

    private static SwerveConfig config(CANBus bus) {
        return new SwerveConfig(
                bus,
                PIGEON_ID,
                null,
                SwerveDrivePeriodicTest.module(0.3, 0.3),
                SwerveDrivePeriodicTest.module(0.3, -0.3),
                SwerveDrivePeriodicTest.module(-0.3, 0.3),
                SwerveDrivePeriodicTest.module(-0.3, -0.3),
                4.0,
                RATE_HZ,
                true,
                50.0,
                5.0,
                1.5,
                null,
                null,
                null);
    }
}
