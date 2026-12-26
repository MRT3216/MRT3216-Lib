// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import java.lang.reflect.Field;
import java.util.Arrays;
import java.util.concurrent.locks.LockSupport;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.mechanisms.ProLicense;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DriverStationSim;

/**
 * A steer CANcoder dies on a real {@link ModuleIOTalonFX}, on the motors Phoenix simulates. This is
 * how the simulated motor behaves; a real one on FusedCANcoder may steer on instead.
 */
class SteerFallbackSimTest {
    private static final double STEER_RATIO = 12.8;
    private static final double CLOSE = 0.02; // rotations, 7 degrees
    private static final double DRIVE_RATIO = 6.0;
    /** Drive motor rotations for each turn of the steering. */
    private static final double COUPLING = 3.5;

    private static int nextId = 1; // 1 to 8, again and again: each test closes its motors

    private static Rig running;

    /** The module, and a steering that turns as its motor says. */
    private static final class Rig {
        final TalonFX drive;
        final TalonFX steer;
        final CANcoder cancoder;
        final Module module;
        final ModuleIOTalonFX io;
        final ModuleIO.ModuleIOInputs seen = new ModuleIO.ModuleIOInputs();
        final double motorSign;
        double angle; // where the wheel really points, rotations
        double target;
        double stepSeconds = System.nanoTime() / 1e9;
        int drivenWhileLost = 0;
        int steersNothing = 0;
        int steeredWhileLost = 0;
        /** Its own: another test may have started the shared one, whose lock then stops this loop. */
        final PhoenixOdometryThread odometryThread = new PhoenixOdometryThread();

        int badSamples = 0;
        int loops = 0;
        int lostLoops = 0;
        double longestLoopSecs = 0.0;
        int goodSamples = 0;
        double steerSupplyVolts = 12.0;
        double lastSample = Double.NaN; // the newest good angle for the odometry, rotations
        double lastDistance = Double.NaN; // and the wheel's distance with it, radians
        final double startAngle;
        double pushedPerSec = Double.NaN; // a motor without power does not hold its wheel
        int goodSamplesWhileLost = 0;
        /** What a robot with four of this module makes of its samples. */
        final OdometryGuard guard = new OdometryGuard(SQUARE, 4.0);
        static final Translation2d[] SQUARE = {
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3)
        };

        Rig(boolean inverted, double startAngle, SteerFeedbackType feedback) {
            CANBus bus = new CANBus("");
            int id = nextId;
            nextId = id == 7 ? 1 : id + 2;
            motorSign = inverted ? -1.0 : 1.0;
            angle = startAngle;
            this.startAngle = startAngle;
            target = startAngle;
            drive = SimulatedMotors.awaitAnswer(new TalonFX(id, bus));
            steer = SimulatedMotors.awaitAnswer(new TalonFX(id + 1, bus));
            // A simulated motor goes on with the last command of an earlier test that used its id
            drive.setControl(new NeutralOut().withUpdateFreqHz(0));
            steer.setControl(new NeutralOut().withUpdateFreqHz(0));
            cancoder = new CANcoder(id, bus);
            moveSteering();
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                    new SwerveModuleConstants<>();
            m.WheelRadius = 0.05;
            m.DriveMotorId = id;
            m.SteerMotorId = id + 1;
            m.EncoderId = id;
            m.DriveMotorGearRatio = DRIVE_RATIO;
            m.CouplingGearRatio = COUPLING;
            m.SteerMotorGearRatio = STEER_RATIO;
            m.SlipCurrent = 60.0;
            m.FeedbackSource = feedback;
            m.SteerMotorInverted = inverted;
            m.SteerMotorGains = new Slot0Configs().withKP(60.0).withKD(0.3);
            m.DriveMotorInitialConfigs = new TalonFXConfiguration();
            m.SteerMotorInitialConfigs = new TalonFXConfiguration();
            m.EncoderInitialConfigs = new CANcoderConfiguration();
            ModuleIOTalonFX io =
                    new ModuleIOTalonFX(
                            new SwerveConfig(
                                    bus, 0, null, m, m, m, m, 4.0, 100.0, false, 50.0, 5.0, 1.5, null, null,
                                    null),
                            m,
                            odometryThread);
            SimulatedMotors.setRate(drive.getControlMode(), 100.0);
            ModuleIO spy =
                    new ModuleIO() {
                        @Override
                        public void updateInputs(ModuleIOInputs inputs) {
                            io.updateInputs(inputs);
                            seen.turnSteeringLost = inputs.turnSteeringLost;
                            seen.turnOnMotorEncoder = inputs.turnOnMotorEncoder;
                            seen.turnPosition = inputs.turnPosition;
                            seen.drivePositionRad = inputs.drivePositionRad;
                            for (int i = 0; i < inputs.odometryValid.length; i++) {
                                boolean[] good = new boolean[4];
                                Arrays.fill(good, inputs.odometryValid[i]);
                                SwerveModulePosition[] raw = new SwerveModulePosition[4];
                                Arrays.fill(
                                        raw,
                                        new SwerveModulePosition(
                                                inputs.odometryDrivePositionsRad[i] * 0.05,
                                                inputs.odometryTurnPositions[i]));
                                guard.update(inputs.odometryTimestamps[i], good, raw);
                                if (inputs.odometryValid[i]) {
                                    goodSamples++;
                                    lastSample = inputs.odometryTurnPositions[i].getRotations();
                                    lastDistance = inputs.odometryDrivePositionsRad[i];
                                }
                            }
                            for (boolean valid : inputs.odometryValid) {
                                badSamples += valid ? 0 : 1;
                                goodSamplesWhileLost += valid && inputs.turnSteeringLost ? 1 : 0;
                            }
                        }

                        @Override
                        public void setDriveVelocity(double velocity) {
                            io.setDriveVelocity(velocity);
                            if (seen.turnSteeringLost) {
                                drivenWhileLost++;
                            }
                        }

                        @Override
                        public void coastDrive() {
                            io.coastDrive();
                        }

                        @Override
                        public void setTurnPosition(Rotation2d rotation) {
                            io.setTurnPosition(rotation);
                            if (io.turnTalon.getAppliedControl() instanceof NeutralOut) {
                                steersNothing++;
                            } else if (seen.turnSteeringLost) {
                                steeredWhileLost++;
                            }
                        }
                    };
            module = new Module(spy, 0, m);
            this.io = io;
            running = this;
        }

        /**
         * Stops the motors and closes every handle. Without both, Phoenix goes on sending the last command,
         * and a later test's motor with the same id obeys it, on any bus.
         */
        void close() throws Exception {
            for (String name : new String[] {"driveTalon", "turnTalon", "cancoder"}) {
                Field device = ModuleIOTalonFX.class.getDeclaredField(name);
                device.setAccessible(true);
                Object handle = device.get(io);
                if (handle instanceof TalonFX motor) {
                    motor.setControl(new NeutralOut().withUpdateFreqHz(0));
                }
                ((AutoCloseable) handle).close();
            }
            drive.close();
            steer.close();
            cancoder.close();
        }

        double offTarget() {
            double error = angle - target;
            return error - Math.rint(error * 2.0) / 2.0; // a wheel may also run backwards
        }

        /** How far the logged angle is from the real one, rotations. */
        double saidWrong() {
            double difference = seen.turnPosition.getRotations() - angle;
            return difference - Math.rint(difference);
        }

        /** The same for the angle that the odometry gets. */
        double sampleWrong() {
            double difference = lastSample - angle;
            return difference - Math.rint(difference);
        }

        /**
         * The wheel never rolls here, and turning the steering must not look as if it did, nor may another
         * count of whole turns after a change of encoder. In turns of the module.
         */
        double distanceWrong() {
            return turnsOf(lastDistance);
        }

        private static double turnsOf(double driveRad) {
            return driveRad / (2.0 * Math.PI) / (COUPLING / DRIVE_RATIO);
        }

        private void moveSteering() {
            double now = System.nanoTime() / 1e9;
            double dt = Math.min(now - stepSeconds, 0.02);
            stepSeconds = now;
            var motor = steer.getSimState();
            motor.Orientation =
                    motorSign > 0
                            ? ChassisReference.CounterClockwise_Positive
                            : ChassisReference.Clockwise_Positive;
            motor.setSupplyVoltage(steerSupplyVolts);
            double rotorSpeed = motor.getMotorVoltage() * 8.0;
            if (!Double.isNaN(pushedPerSec)) {
                rotorSpeed = pushedPerSec * STEER_RATIO;
            }
            angle += rotorSpeed / STEER_RATIO * dt;
            // The motor's own encoder starts anywhere: here 0.3 module rotations off
            motor.setRawRotorPosition((angle - 0.3) * STEER_RATIO);
            motor.setRotorVelocity(rotorSpeed);
            drive.getSimState().setSupplyVoltage(12.0);
            drive.getSimState().setRawRotorPosition((angle - startAngle) * COUPLING);
            var sensor = cancoder.getSimState();
            sensor.setSupplyVoltage(12.0);
            sensor.setRawPosition(angle);
            sensor.setVelocity(rotorSpeed / STEER_RATIO);
        }

        /** Runs the robot's loop for so long, or until it holds. */
        boolean run(double seconds, BooleanSupplier until) {
            long end = System.nanoTime() + (long) (seconds * 1e9);
            while (System.nanoTime() < end) {
                long loopStart = System.nanoTime();
                Unmanaged.feedEnable(1000);
                for (int i = 0; i < 5; i++) {
                    moveSteering();
                    try {
                        Thread.sleep(4);
                    } catch (InterruptedException e) {
                        throw new IllegalStateException(e);
                    }
                }
                try {
                    odometryThread.sampleOnce();
                } catch (InterruptedException e) {
                    throw new IllegalStateException(e);
                }
                module.periodic();
                module.runSetpoint(new SwerveModuleVelocity(2.0, Rotation2d.fromRotations(target)));
                loops++;
                lostLoops += seen.turnSteeringLost ? 1 : 0;
                longestLoopSecs = Math.max(longestLoopSecs, (System.nanoTime() - loopStart) / 1e9);
                if (until.getAsBoolean()) {
                    return true;
                }
            }
            return false;
        }

        void run(double seconds) {
            run(seconds, () -> false);
        }

        /** All of these come in one message, as often as any of them asks for. */
        void silenceSteerMotor(boolean silent) {
            for (BaseStatusSignal signal :
                    new BaseStatusSignal[] {
                        steer.getPosition(false),
                        steer.getVelocity(false),
                        steer.getMotorVoltage(false),
                        steer.getStatorCurrent(false),
                        steer.getSupplyCurrent(false),
                        steer.getDeviceTemp(false),
                        steer.getFaultField(false),
                        steer.getRotorPosition(false),
                        steer.getRotorVelocity(false),
                        steer.getFault_RemoteSensorDataInvalid(false),
                        new ProLicense(steer).signal()
                    }) {
                SimulatedMotors.setRate(signal, silent ? 0.0 : 100.0);
            }
        }

        void awaitMotorAtZero() {
            long end = System.nanoTime() + 5_000_000_000L;
            do {
                assertTrue(System.nanoTime() < end, "the motor still says " + steer.getPosition());
                Unmanaged.feedEnable(1000);
                moveSteering();
                LockSupport.parkNanos(4_000_000L);
            } while (steer.getPosition().getValueAsDouble() != 0.0);
        }

        void silenceCancoder(boolean silent) {
            double rate = silent ? 0.0 : 100.0;
            for (BaseStatusSignal signal :
                    new BaseStatusSignal[] {
                        cancoder.getPosition(),
                        cancoder.getAbsolutePosition(),
                        cancoder.getVelocity(),
                        cancoder.getMagnetHealth()
                    }) {
                SimulatedMotors.setRate(signal, rate);
            }
        }

        FeedbackSensorSourceValue feedbackSource() {
            FeedbackConfigs config = new FeedbackConfigs();
            assertTrue(
                    steer.getConfigurator().refresh(config, SimulatedMotors.CALL_TIMEOUT_SECS).isOK());
            return config.FeedbackSensorSource;
        }

        ControlModeValue driveMode() {
            return drive.getControlMode().getValue();
        }

        void steersTo(double wanted, String what) {
            target = wanted;
            loops = 0;
            lostLoops = 0;
            longestLoopSecs = 0.0;
            // Counted in loops, not time: it still moves when it gets there, and one slow loop of a busy
            // machine could be all there is in a fixed time. The limit only ends a test that fails.
            int[] settled = {0};
            int[] seenSamples = {goodSamples};
            boolean stays =
                    run(
                            15.0,
                            () -> {
                                boolean there =
                                        Math.abs(offTarget()) < CLOSE
                                                && Math.abs(saidWrong()) < CLOSE
                                                && Math.abs(sampleWrong()) < CLOSE
                                                && Math.abs(distanceWrong()) < CLOSE
                                                && Math.abs(turnsOf(seen.drivePositionRad)) < CLOSE;
                                // An old good sample says nothing about now
                                boolean fresh = goodSamples > seenSamples[0];
                                seenSamples[0] = goodSamples;
                                settled[0] = there && fresh ? settled[0] + 1 : 0;
                                return settled[0] >= 10;
                            });
            assertTrue(
                    stays,
                    what
                            + ": does not stay there. Off by "
                            + offTarget()
                            + ", reported wrong by "
                            + saidWrong()
                            + ", to the odometry by "
                            + sampleWrong()
                            + ", its distance by "
                            + distanceWrong()
                            + ". Loops: "
                            + loops
                            + ", steering lost in "
                            + lostLoops
                            + ", there in the last "
                            + settled[0]
                            + ", longest "
                            + longestLoopSecs
                            + " s");
        }
    }

    @BeforeAll
    static void startHal() {
        assertTrue(HAL.initialize());
    }

    private static void enable(boolean enabled) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
        DriverStationBackend.refreshData();
    }

    @AfterEach
    void stop() throws Exception {
        enable(false);
        running.close();
    }

    @Test
    void aWheelWhoseCancoderDiesDrivesOnAfterHalfASecond() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
        rig.run(1.0);
        rig.steersTo(0.35, "healthy");
        assertFalse(rig.seen.turnOnMotorEncoder);
        assertEquals(0, rig.steersNothing);
        // Phoenix sends these 4 times a second on a CAN 2.0 bus unless told otherwise
        assertTrue(rig.steer.getFault_RemoteSensorDataInvalid().getAppliedUpdateFrequency() >= 50.0);
        assertTrue(rig.steer.getRotorPosition().getAppliedUpdateFrequency() >= 50.0);
        rig.badSamples = 0;
        rig.run(0.5);
        assertEquals(0, rig.badSamples, "a healthy module's odometry counts");

        rig.silenceCancoder(true);
        assertTrue(rig.run(2.0, () -> rig.seen.turnSteeringLost), "steering lost");
        rig.longestLoopSecs = 0.0;
        double lostAt = System.nanoTime() / 1e9;
        rig.target = 0.5; // it cannot follow this yet
        assertTrue(
                rig.run(0.4, () -> rig.driveMode() == ControlModeValue.CoastOut), "the wheel rolls freely");
        assertEquals(0.0, rig.saidWrong(), CLOSE, "the log says where the wheel points");
        assertTrue(rig.run(3.0, () -> rig.seen.turnOnMotorEncoder), "on the motor's own encoder");
        double tookSecs = System.nanoTime() / 1e9 - lostAt;
        assertTrue(tookSecs > 0.45, "not for a short dropout: " + tookSecs);
        assertTrue(
                tookSecs < 1.5 + 5 * rig.longestLoopSecs,
                "half a second, and the change: " + tookSecs + ", longest loop " + rig.longestLoopSecs);
        assertFalse(rig.seen.turnSteeringLost);
        assertEquals(FeedbackSensorSourceValue.RotorSensor, rig.feedbackSource());
        assertEquals(0, rig.drivenWhileLost, "never driven while it cannot steer");
        assertEquals(0, rig.steeredWhileLost, "nor told an angle");
        assertTrue(rig.steersNothing > 0, "told nothing while its angle is about to jump");
        assertTrue(rig.badSamples > 0);
        assertEquals(0, rig.goodSamplesWhileLost, "made-up angles stay out of the odometry");
        rig.steersNothing = 0;
        double longest = 0.0;
        for (double target : new double[] {0.5, 0.1, -0.15}) {
            rig.steersTo(target, "dead CANcoder, to " + target);
            longest = Math.max(longest, rig.longestLoopSecs);
        }
        assertEquals(ControlModeValue.VelocityVoltageFOC, rig.driveMode(), "and drives");
        // After a stall of the robot's loop it may wait a moment
        assertTrue(rig.steersNothing == 0 || longest > 0.06, "told nothing " + rig.steersNothing);

        rig.lostLoops = 0;
        rig.longestLoopSecs = 0.0;
        for (int i = 0; i < 12; i++) {
            rig.target = i % 2 == 0 ? 0.1 : -0.12;
            rig.run(0.15);
        }
        assertTrue(
                rig.lostLoops == 0 || rig.longestLoopSecs > 0.06, "steering hard, lost in " + rig.lostLoops);
        rig.steersTo(-0.15, "after steering hard");

        // Pushed around by more than a turn: back on the CANcoder the motor counts from another one
        rig.pushedPerSec = 1.0;
        rig.run(1.3);
        rig.pushedPerSec = Double.NaN;
        rig.steersTo(0.2, "after more than a turn");
        assertTrue(rig.angle > 0.8, "it really turned: " + rig.angle);

        rig.silenceCancoder(false);
        rig.run(1.5);
        assertTrue(rig.seen.turnOnMotorEncoder, "never changes back while enabled");
        enable(false);
        double disabledAt = System.nanoTime() / 1e9;
        assertTrue(rig.run(4.0, () -> !rig.seen.turnOnMotorEncoder), "changes back when disabled");
        double waitedSecs = System.nanoTime() / 1e9 - disabledAt;
        assertTrue(waitedSecs > 0.95, "only after a second: " + waitedSecs);
        rig.run(0.6);
        assertEquals(FeedbackSensorSourceValue.FusedCANcoder, rig.feedbackSource());
        enable(true);
        rig.steersTo(0.3, "on the CANcoder again");
        assertFalse(rig.seen.turnSteeringLost);
        assertFalse(rig.seen.turnOnMotorEncoder);
    }

    /**
     * At power-up the steer motor answers before its CANcoder does, and says 0. When the real angle comes,
     * the wheel did not roll: not in the drive position, nor in the first good samples, nor for the robot.
     */
    @Test
    void aCancoderThatStartsLaterThanItsMotorIsNoDistance() {
        enable(true);
        Rig rig = new Rig(false, 0.4, SteerFeedbackType.FusedCANcoder);
        rig.silenceCancoder(true);
        rig.pushedPerSec = 0.0;
        rig.awaitMotorAtZero(); // before the robot's first loop
        rig.run(0.5);
        assertTrue(rig.seen.turnSteeringLost, "without its CANcoder nobody knows the angle");
        double before = Rig.turnsOf(rig.seen.drivePositionRad);
        rig.silenceCancoder(false);
        assertTrue(rig.run(3.0, () -> !rig.seen.turnSteeringLost), "its angle is known");
        assertTrue(Math.abs(rig.saidWrong()) < CLOSE, "off by " + rig.saidWrong());
        assertEquals(before, Rig.turnsOf(rig.seen.drivePositionRad), 0.01, "in the first loop");
        rig.run(0.3);
        assertEquals(before, Rig.turnsOf(rig.seen.drivePositionRad), 0.01, "and after it");
        assertEquals(before, rig.distanceWrong(), 0.01, "in the odometry's samples");
        assertFalse(rig.guard.isHolding());
        assertEquals(0.0, rig.guard.positions()[0].distance, 0.001, "the robot stands still");
    }

    /** A steer motor that reboots or loses power does not hold its wheel, and cannot say where it points. */
    @Test
    void aWheelThatTurnsWhileItsSteerMotorIsSilentIsNotDriven() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
        rig.run(1.0);
        rig.steersTo(0.35, "healthy");
        rig.silenceSteerMotor(true);
        rig.pushedPerSec = 0.0;
        double silentAt = System.nanoTime() / 1e9;
        rig.longestLoopSecs = 0.0;
        assertTrue(rig.run(2.0, () -> rig.seen.turnSteeringLost), "free, though it still points there");
        double tookSecs = System.nanoTime() / 1e9 - silentAt;
        // Long before Module's own check, half a second after Phoenix no longer calls the message OK
        assertTrue(tookSecs < 0.12 + 2 * rig.longestLoopSecs, "after " + tookSecs);
        rig.pushedPerSec = 2.0; // more than a whole turn
        rig.goodSamplesWhileLost = 0;
        rig.run(0.6);
        rig.pushedPerSec = 0.0;
        rig.run(0.3);
        assertTrue(rig.seen.turnSteeringLost);
        assertEquals(0, rig.drivenWhileLost);
        assertEquals(0, rig.goodSamplesWhileLost);
        rig.silenceSteerMotor(false);
        rig.pushedPerSec = Double.NaN;
        rig.steersTo(0.1, "it answers again");
        assertFalse(rig.seen.turnSteeringLost);
    }

    /** RemoteCANcoder: what a motor without a Pro license does when it is set to FusedCANcoder. */
    @Test
    void anInvertedSteerMotorWhoseMagnetIsOutOfRangeDrivesOnToo() {
        enable(true);
        Rig rig = new Rig(true, -0.1, SteerFeedbackType.RemoteCANcoder);
        rig.run(1.0);
        rig.steersTo(-0.3, "healthy");
        rig.cancoder.getSimState().setMagnetHealth(MagnetHealthValue.Magnet_Red);
        assertTrue(rig.run(4.0, () -> rig.seen.turnOnMotorEncoder), "on the motor's own encoder");
        for (double target : new double[] {-0.1, 0.2}) {
            rig.steersTo(target, "bad magnet, to " + target);
        }
    }

    /**
     * Without its CANcoder the motor says 0, and here that is also where the wheel points: nothing
     * looks wrong but that it does not follow its target.
     */
    @Test
    void aWheelThatPointsAtZeroWhenItsCancoderDiesIsSeenByWhatItDoesNotDo() {
        enable(true);
        Rig rig = new Rig(false, 0.1, SteerFeedbackType.FusedCANcoder);
        rig.run(1.0);
        rig.steersTo(0.0, "healthy");
        rig.silenceCancoder(true);
        rig.run(0.4);
        assertFalse(rig.seen.turnSteeringLost, "its angle is still right");
        rig.target = 0.2;
        assertTrue(rig.run(1.0, () -> rig.seen.turnSteeringLost), "it does not steer");
        assertTrue(rig.run(3.0, () -> rig.seen.turnOnMotorEncoder), "on the motor's own encoder");
        rig.steersTo(0.2, "dead CANcoder");
    }

    /**
     * The steer motor gets no power for a moment, and nobody says why (this simulation never reports a
     * brownout). The wheel rolls freely, and drives again as soon as its motor steers.
     */
    @Test
    void aWheelWhoseMotorHadNoPowerDrivesAgain() {
        enable(true);
        Rig rig = new Rig(false, 0.02, SteerFeedbackType.FusedCANcoder);
        rig.run(1.0);
        rig.steersTo(0.02, "healthy");
        rig.steerSupplyVolts = 0.0;
        rig.target = 0.2;
        assertTrue(rig.run(1.0, () -> rig.seen.turnSteeringLost), "the motor does nothing");
        rig.badSamples = 0;
        rig.run(0.7);
        assertTrue(rig.seen.turnSteeringLost);
        assertFalse(rig.seen.turnOnMotorEncoder, "with a good CANcoder there is no need");
        assertEquals(0.02, rig.angle, CLOSE, "it really had no power");
        assertEquals(0, rig.badSamples, "its angle is right all the time");
        rig.steerSupplyVolts = 12.0;
        assertTrue(rig.run(1.0, () -> !rig.seen.turnSteeringLost), "it steers again");
        rig.steersTo(0.2, "after the outage");
    }


    /**
     * The motor listens to a CANcoder that is not there, while the robot still hears the real one. The
     * angle 0 it makes up must not be believed, however long it lasts.
     */
    @Test
    void aMotorThatDoesNotHearAGoodCancoderIsNotDrivenUntilItDoes() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
        rig.run(1.0);
        rig.steersTo(0.35, "healthy");
        FeedbackConfigs right = new FeedbackConfigs();
        SimulatedMotors.readBack(() -> rig.steer.getConfigurator().refresh(right, 2.0));
        FeedbackConfigs wrong = right.clone();
        wrong.FeedbackRemoteSensorID = 62; // no device has this id
        SimulatedMotors.readBack(() -> rig.steer.getConfigurator().apply(wrong, 2.0));
        assertTrue(rig.run(2.0, () -> rig.seen.turnSteeringLost), "steering lost");
        rig.run(0.1);
        rig.goodSamplesWhileLost = 0;
        for (int i = 0; i < 10; i++) {
            rig.run(0.15);
            assertTrue(rig.seen.turnSteeringLost, "still lost");
            assertFalse(rig.seen.turnOnMotorEncoder);
            assertEquals(0.0, rig.saidWrong(), CLOSE, "the log says where the wheel points");
        }
        assertEquals(0, rig.drivenWhileLost);
        assertEquals(0, rig.steeredWhileLost);
        assertEquals(0, rig.goodSamplesWhileLost);
        SimulatedMotors.readBack(() -> rig.steer.getConfigurator().apply(right, 2.0));
        assertTrue(rig.run(3.0, () -> !rig.seen.turnSteeringLost), "it hears the CANcoder again");
        rig.steersTo(0.1, "healed");
    }

    /**
     * On SyncCANcoder the simulated motor never takes the CANcoder's angle over, and says nothing of it: a
     * wrong angle with no fault at all. Only the CANcoder's own angle can tell.
     */
    @Test
    void aWrongAngleWithoutAFaultIsNotBelieved() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.SyncCANcoder);
        rig.run(0.5);
        rig.drivenWhileLost = 0;
        for (int i = 0; i < 8; i++) {
            rig.run(0.2);
            double wrong = rig.steer.getPosition().getValueAsDouble() - rig.angle;
            assertTrue(Math.abs(wrong - Math.rint(wrong)) > 0.1, "the simulation got better: " + wrong);
            assertTrue(rig.seen.turnSteeringLost, "steering lost");
        }
        assertFalse(rig.steer.getFault_RemoteSensorDataInvalid().getValue());
        assertFalse(rig.seen.turnOnMotorEncoder);
        assertEquals(0, rig.drivenWhileLost);
    }

    @Test
    void aShortDropoutHealsAndChangesNothing() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
        rig.run(1.0);
        rig.silenceCancoder(true);
        assertTrue(rig.run(2.0, () -> rig.seen.turnSteeringLost), "steering lost");
        rig.silenceCancoder(false);
        assertTrue(rig.run(2.0, () -> !rig.seen.turnSteeringLost), "steers again");
        rig.run(1.0);
        assertFalse(rig.seen.turnOnMotorEncoder);
        rig.steersTo(0.4, "after the dropout");

        // The time of a message is compared with that of an encoder change: both are on one clock
        double before = Utils.getCurrentTimeSeconds();
        var position = rig.steer.getPosition();
        for (int i = 0; i < 20; i++) {
            assertTrue(position.waitForUpdate(SimulatedMotors.CALL_TIMEOUT_SECS).getStatus().isOK());
        }
        double message = PhoenixOdometryThread.frameTime(position);
        assertTrue(message > before, message + " after " + before);
        assertTrue(message <= Utils.getCurrentTimeSeconds());
    }
}
