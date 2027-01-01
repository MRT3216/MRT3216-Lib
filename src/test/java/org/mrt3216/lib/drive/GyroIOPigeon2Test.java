// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.SimulatedMotors.CALL_TIMEOUT_SECS;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.GyroTrimConfigs;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import java.lang.reflect.Field;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.drive.GyroIO.GyroIOInputs;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/** {@link GyroIOPigeon2} when the Pigeon goes silent. Phoenix simulates the Pigeon. */
class GyroIOPigeon2Test {
    private static final int PIGEON_ID = 30;
    private static final int RATE_SOURCE_ID = 31;
    private static final double RATE_HZ = 250.0;
    private static final double LIMIT_SECS = 10.0;

    /**
     * Phoenix keeps a silent signal's status OK for some tenths of a second. The yaw rate and the yaw
     * samples must each stop counting before that, on their own age, and count again when the signal
     * is back. Each goes silent while the other goes on, then both together.
     *
     * <p>One simulated Pigeon sends yaw and yaw rate in the same frame, so neither can stop alone. The
     * yaw rate here comes from a second Pigeon.
     */
    @Test
    void silentSignalsStopCountingOnTheirOwnAge() throws Exception {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        try (Pigeon2 yawSource = new Pigeon2(PIGEON_ID, bus);
                Pigeon2 rateSource = new Pigeon2(RATE_SOURCE_ID, bus)) {
            awaitAnswer(yawSource);
            awaitAnswer(rateSource);
            setRates(rateSource, RATE_HZ);
            PhoenixOdometryThread thread = new PhoenixOdometryThread(); // never started: read by hand
            GyroIOPigeon2 io = new GyroIOPigeon2(config(bus), yawSource, thread);
            Field rateField = GyroIOPigeon2.class.getDeclaredField("yawVelocity");
            rateField.setAccessible(true);
            rateField.set(io, rateSource.getAngularVelocityZWorld());

            Bench bench = new Bench(io, thread, yawSource, rateSource);
            bench.loopUntilFresh();
            assertTrue(bench.inputs.connected);
            bench.silence(false, true);
            bench.silence(true, false);
            bench.silence(true, true);
        }
    }

    @Test
    void aRebootIsReportedOnceAndItsRatesAreSentAgainOnlyWhileDisabled() {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        boolean[] reset = {true};
        try (Pigeon2 pigeon = new Pigeon2(PIGEON_ID, bus)) {
            awaitAnswer(pigeon);
            GyroIOPigeon2 io =
                    new GyroIOPigeon2(config(bus), pigeon, new PhoenixOdometryThread(), () -> reset[0]);
            assertRunningRates(pigeon);
            GyroIOInputs inputs = new GyroIOInputs();
            setEnabled(false);
            forgetRates(pigeon);
            io.updateInputs(inputs);
            assertFalse(inputs.resetOccurred, "the first answer is the boot");
            assertEquals(SLOW_HZ, yawRateHz(pigeon), 1.0);

            setEnabled(true);
            io.updateInputs(inputs);
            assertTrue(inputs.resetOccurred);
            reset[0] = false;
            io.updateInputs(inputs);
            assertFalse(inputs.resetOccurred);
            assertEquals(SLOW_HZ, yawRateHz(pigeon), 1.0, "it blocks, so not while enabled");

            setEnabled(false);
            io.updateInputs(inputs);
            assertFalse(inputs.resetOccurred);
            assertRunningRates(pigeon);

            forgetRates(pigeon);
            io.updateInputs(inputs);
            assertEquals(SLOW_HZ, yawRateHz(pigeon), 1.0, "once per reboot");
        } finally {
            setEnabled(false);
        }
    }

    private static final double SLOW_HZ = 20.0;

    /** Every rate somewhere else, as after a reboot. Through 0: a frame keeps its highest rate. */
    private static void forgetRates(Pigeon2 pigeon) {
        setRates(pigeon, 0.0);
        setRates(pigeon, SLOW_HZ);
    }

    private static double yawRateHz(Pigeon2 pigeon) {
        return pigeon.getYaw(false).getAppliedUpdateFrequency();
    }

    /** The yaw for odometry, everything else at least once per loop. */
    private static void assertRunningRates(Pigeon2 pigeon) {
        assertEquals(RATE_HZ, yawRateHz(pigeon), 1.0);
        for (BaseStatusSignal signal : signalsOf(pigeon)) {
            assertTrue(
                    signal.getAppliedUpdateFrequency() >= 49.0,
                    signal.getName() + " at " + signal.getAppliedUpdateFrequency());
        }
    }

    private static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
        assertEquals(enabled, !RobotState.isDisabled());
    }

    /** Runs the IO, and judges each loop against each signal's own age and limit. */
    private static final class Bench {
        final GyroIOInputs inputs = new GyroIOInputs();
        private final GyroIOPigeon2 io;
        private final PhoenixOdometryThread thread;
        private final Pigeon2 yawSource;
        private final Pigeon2 rateSource;
        // Clones, so reading them does not refresh the IO's own signals.
        private final StatusSignal<Angle> yaw;
        private final StatusSignal<AngularVelocity> rate;

        Bench(
                GyroIOPigeon2 io,
                PhoenixOdometryThread thread,
                Pigeon2 yawSource,
                Pigeon2 rateSource) {
            this.io = io;
            this.thread = thread;
            this.yawSource = yawSource;
            this.rateSource = rateSource;
            yaw = yawSource.getYaw().clone();
            rate = rateSource.getAngularVelocityZWorld().clone();
        }

        /** What a loop proved about one signal. */
        private enum Seen {
            /** Fresh, and used. */
            FRESH,
            /** Too old and not used, although its status was still OK. */
            OLD_BUT_OK,
            /** Too old and not used, and its status said so too. */
            OLD,
            /** Nothing: a frame came in, or the age passed the limit, while the IO was reading. */
            UNCLEAR
        }

        private Seen yawSeen = Seen.UNCLEAR;
        private Seen rateSeen = Seen.UNCLEAR;

        /** One robot loop with one odometry sample. */
        private void loop() throws InterruptedException {
            thread.sampleOnce();
            double yawBefore = age(yaw);
            double rateBefore = age(rate);
            io.updateInputs(inputs);
            yawSeen =
                    judge(
                            yaw,
                            inputs.odometryYawPositions.length > 0,
                            yawBefore,
                            PhoenixOdometryThread.MAX_POSITION_AGE_SECS);
            rateSeen =
                    judge(
                            rate,
                            inputs.yawVelocityValid,
                            rateBefore,
                            GyroIOPigeon2.MAX_YAW_RATE_AGE_SECS);
        }

        /** The IO read the signal after {@code before} and before now, so its age was in between. */
        private static Seen judge(
                StatusSignal<?> signal, boolean used, double before, double limit) {
            double after = age(signal);
            if (after < before) {
                return Seen.UNCLEAR;
            }
            if (before > limit) {
                assertFalse(used, signal.getName() + " used at " + before + " s old");
                return signal.getStatus().isOK() ? Seen.OLD_BUT_OK : Seen.OLD;
            }
            if (after <= limit) {
                assertTrue(used, signal.getName() + " not used at " + after + " s old");
                return Seen.FRESH;
            }
            return Seen.UNCLEAR;
        }

        private static double age(StatusSignal<?> signal) {
            return signal.refresh(false).getTimestamp().getLatency();
        }

        void loopUntilFresh() throws InterruptedException {
            long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
            do {
                loop();
            } while (!(yawSeen == Seen.FRESH && rateSeen == Seen.FRESH) && System.nanoTime() < end);
            assertEquals(Seen.FRESH, yawSeen, "the yaw samples never counted");
            assertEquals(Seen.FRESH, rateSeen, "the yaw rate never counted");
        }

        /**
         * Stops one signal or both until a loop shows it too old with its status still OK, and the
         * other one fresh. Then starts it again. A pause of the machine can skip that moment, so this
         * tries a few times.
         */
        void silence(boolean stopYaw, boolean stopRate) throws InterruptedException {
            Seen wantedYaw = stopYaw ? Seen.OLD_BUT_OK : Seen.FRESH;
            Seen wantedRate = stopRate ? Seen.OLD_BUT_OK : Seen.FRESH;
            boolean shown = false;
            for (int attempt = 0; attempt < 5 && !shown; attempt++) {
                if (stopYaw) {
                    setRates(yawSource, 0.0); // 0 stops the frames
                }
                if (stopRate) {
                    setRates(rateSource, 0.0);
                }
                long end = System.nanoTime() + 1_000_000_000L;
                do {
                    loop();
                    shown = yawSeen == wantedYaw && rateSeen == wantedRate;
                } while (!shown && System.nanoTime() < end);
                if (shown && !(stopYaw && stopRate)) {
                    assertTrue(inputs.connected, "one old signal is not a lost gyro");
                }
                setRates(yawSource, RATE_HZ);
                setRates(rateSource, RATE_HZ);
                loopUntilFresh();
            }
            assertTrue(shown, "never saw yaw " + wantedYaw + " with yaw rate " + wantedRate);
        }
    }

    /**
     * Every signal the IO reads, because several share one CAN frame. One at a time: a frame keeps the
     * highest rate asked of it, and one call for all of them leaves it running.
     */
    static void setRates(Pigeon2 pigeon, double hz) {
        for (BaseStatusSignal signal : signalsOf(pigeon)) {
            SimulatedMotors.setRate(signal, hz);
        }
    }

    private static BaseStatusSignal[] signalsOf(Pigeon2 pigeon) {
        return new BaseStatusSignal[] {
            pigeon.getYaw(false),
            pigeon.getAngularVelocityZWorld(false),
            pigeon.getPitch(false),
            pigeon.getRoll(false),
            pigeon.getAccelerationX(false),
            pigeon.getAccelerationY(false),
            pigeon.getGravityVectorX(false),
            pigeon.getGravityVectorY(false)
        };
    }

    /** The simulated CAN bus starts with the first device, and can take a while on a slow machine. */
    static void awaitAnswer(Pigeon2 pigeon) {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        StatusCode status;
        do {
            status = pigeon.getVersion(false).waitForUpdate(0.25, false).getStatus();
        } while (!status.isOK() && System.nanoTime() < end);
        assertTrue(status.isOK(), "simulated Pigeon never answered: " + status);
    }

    /** The mount calibration from Tuner X is a config stored in the Pigeon. */
    @Test
    void aStoredMountCalibrationIsKeptUnlessTheRobotGivesItsOwn() {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        try (Pigeon2 pigeon = new Pigeon2(PIGEON_ID, bus)) {
            awaitAnswer(pigeon);
            storeMount(pigeon, 90.0, -3.0, 1.5);
            SimulatedMotors.write(
                    () ->
                            pigeon.getConfigurator()
                                    .apply(new GyroTrimConfigs().withGyroScalarZ(2.0), CALL_TIMEOUT_SECS));
            SimulatedMotors.write(() -> pigeon.getConfigurator().setYaw(77.0, CALL_TIMEOUT_SECS));
            awaitYaw(pigeon, 77.0);
            new GyroIOPigeon2(config(bus), pigeon, new PhoenixOdometryThread());
            assertMount(pigeon, 90.0, -3.0, 1.5);
            GyroTrimConfigs trim = new GyroTrimConfigs();
            SimulatedMotors.readBack(() -> pigeon.getConfigurator().refresh(trim, CALL_TIMEOUT_SECS));
            assertEquals(2.0, trim.GyroScalarZ, 0.1, "no other stored setting changes");
            awaitYaw(pigeon, 0.0); // the start heading is reset all the same

            Pigeon2Configuration own = new Pigeon2Configuration();
            own.MountPose.withMountPoseYaw(-45.0).withMountPosePitch(2.0).withMountPoseRoll(4.0);
            new GyroIOPigeon2(config(bus, own), pigeon, new PhoenixOdometryThread());
            assertMount(pigeon, -45.0, 2.0, 4.0);
        }
    }

    private static void awaitYaw(Pigeon2 pigeon, double degrees) {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        double yaw;
        do {
            yaw = pigeon.getYaw(false).waitForUpdate(0.25, false).getValueAsDouble();
        } while (Math.abs(yaw - degrees) > 0.5 && System.nanoTime() < end);
        assertEquals(degrees, yaw, 0.5);
    }

    private static void storeMount(Pigeon2 pigeon, double yaw, double pitch, double roll) {
        MountPoseConfigs mount =
                new MountPoseConfigs()
                        .withMountPoseYaw(yaw)
                        .withMountPosePitch(pitch)
                        .withMountPoseRoll(roll);
        SimulatedMotors.write(() -> pigeon.getConfigurator().apply(mount, CALL_TIMEOUT_SECS));
        assertMount(pigeon, yaw, pitch, roll);
    }

    private static void assertMount(Pigeon2 pigeon, double yaw, double pitch, double roll) {
        MountPoseConfigs mount = new MountPoseConfigs();
        SimulatedMotors.readBack(() -> pigeon.getConfigurator().refresh(mount, CALL_TIMEOUT_SECS));
        assertEquals(yaw, mount.MountPoseYaw, 0.1);
        assertEquals(pitch, mount.MountPosePitch, 0.1);
        assertEquals(roll, mount.MountPoseRoll, 0.1);
    }

    private static SwerveConfig config(CANBus bus) {
        return config(bus, null);
    }

    private static SwerveConfig config(CANBus bus, Pigeon2Configuration pigeonConfigs) {
        return new SwerveConfig(
                bus, PIGEON_ID, pigeonConfigs, null, null, null, null, 4.0, RATE_HZ, true, 50.0, 5.0, 1.5, null,
                null, null);
    }
}
