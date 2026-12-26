// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import java.lang.reflect.Field;
import java.util.Arrays;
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
 * A steer CANcoder or its motor goes silent on a real {@link ModuleIOTalonFX}, on the motors Phoenix
 * simulates. The wheel must roll freely as long as nothing shows where it points, and no longer.
 */
class SteeringLostSimTest {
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
        int steeredWhileLost = 0;
        int changes = 0; // how often steering was lost or found
        /** Its own: another test may have started the shared one, whose lock then stops this loop. */
        final PhoenixOdometryThread odometryThread = new PhoenixOdometryThread();

        int badSamples = 0;
        int loops = 0;
        int lostLoops = 0;
        double longestLoopSecs = 0.0;
        int goodSamples = 0;
        double steerSupplyVolts = 12.0;
        double lastSample = Double.NaN; // the newest good angle for the odometry, rotations
        final double startAngle;
        double metersPerSec = 2.0;
        double rotorOff = 0.3; // the motor's own encoder starts anywhere, module rotations
        double rotorPerTurn = STEER_RATIO;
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
                            changes += seen.turnSteeringLost != inputs.turnSteeringLost ? 1 : 0;
                            seen.turnSteeringLost = inputs.turnSteeringLost;
                            seen.turnPosition = inputs.turnPosition;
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
                            steeredWhileLost += seen.turnSteeringLost ? 1 : 0;
                        }

                        @Override
                        public void setTurnOpenLoop(double output) {
                            io.setTurnOpenLoop(output);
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
         * The wheel never rolls here, and turning the steering must not look as if it did. Meters. After a loss
         * the first good sample is a new start, and the two motors' messages in it can be a few ms apart.
         */
        double movedMeters() {
            double moved = 0.0;
            for (SwerveModulePosition position : guard.positions()) {
                moved = Math.max(moved, Math.abs(position.distance));
            }
            return moved;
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
            motor.setRawRotorPosition((angle - rotorOff) * rotorPerTurn);
            motor.setRotorVelocity(rotorSpeed / STEER_RATIO * rotorPerTurn);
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
                module.runSetpoint(new SwerveModuleVelocity(metersPerSec, Rotation2d.fromRotations(target)));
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
                        new ProLicense(steer).signal()
                    }) {
                SimulatedMotors.setRate(signal, silent ? 0.0 : 100.0);
            }
        }

        void silenceCancoder(boolean silent) {
            setCancoderRate(silent ? 0.0 : 100.0);
        }

        void setCancoderRate(double rate) {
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
                                                && movedMeters() < 0.03;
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
                            + ", moved the robot by "
                            + movedMeters()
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

    /** A healthy wheel must never be stopped, however fast it steers. A slow test machine may stall a loop. */
    @Test
    void aHealthyWheelThatSteersHardIsAlwaysDriven() throws Exception {
        enable(true);
        for (SteerFeedbackType feedback :
                new SteerFeedbackType[] {
                    SteerFeedbackType.FusedCANcoder, SteerFeedbackType.RemoteCANcoder
                }) {
            Rig rig = new Rig(false, 0.2, feedback);
            rig.steersTo(0.35, "healthy, " + feedback);
            rig.lostLoops = 0;
            rig.badSamples = 0;
            rig.longestLoopSecs = 0.0;
            for (int i = 0; i < 12; i++) {
                rig.target = i % 2 == 0 ? 0.1 : -0.12;
                rig.run(0.15);
            }
            assertTrue(
                    rig.lostLoops + rig.badSamples == 0 || rig.longestLoopSecs > 0.06,
                    feedback + ": lost in " + rig.lostLoops + " loops, bad samples " + rig.badSamples);
            rig.steersTo(0.3, "after steering hard, " + feedback);
            assertEquals(ControlModeValue.VelocityVoltageFOC, rig.driveMode());
            rig.close();
        }
        new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder); // for stop() to close
    }

    /** Also near angle 0, where the motor's made-up 0 looks right. */
    @Test
    void aWheelWhoseCancoderDiesRollsFreelyUntilItIsBack() throws Exception {
        enable(true);
        double[] angles = {0.35, 0.02, 0.35, 0.02};
        SteerFeedbackType[] feedbacks = {
            SteerFeedbackType.FusedCANcoder,
            SteerFeedbackType.FusedCANcoder,
            SteerFeedbackType.RemoteCANcoder,
            SteerFeedbackType.RemoteCANcoder
        };
        for (int i = 0; i < angles.length; i++) {
            String what = feedbacks[i] + " at " + angles[i];
            Rig rig = new Rig(false, angles[i], feedbacks[i]);
            rig.steersTo(angles[i], "healthy, " + what);
            rig.silenceCancoder(true);
            rig.longestLoopSecs = 0.0;
            double silentAt = System.nanoTime() / 1e9;
            assertTrue(rig.run(3.0, () -> rig.seen.turnSteeringLost), "lost, " + what);
            double tookSecs = System.nanoTime() / 1e9 - silentAt;
            assertTrue(tookSecs < 0.15 + 2 * rig.longestLoopSecs, what + ": noticed after " + tookSecs);
            rig.target = angles[i] + 0.15;
            rig.badSamples = 0;
            int before = rig.goodSamples;
            rig.changes = 0;
            rig.run(1.5);
            assertEquals(0, rig.changes, "it stays free, " + what);
            assertEquals(ControlModeValue.CoastOut, rig.driveMode(), what);
            assertEquals(before, rig.goodSamples, "its samples do not count, " + what);
            assertEquals(0, rig.drivenWhileLost, what);
            assertEquals(0, rig.steeredWhileLost, "it would turn by a wrong angle, " + what);

            rig.silenceCancoder(false);
            rig.steersTo(rig.target, "the CANcoder is back, " + what);
            assertEquals(1, rig.changes, "and it does not stutter, " + what);
            assertEquals(ControlModeValue.VelocityVoltageFOC, rig.driveMode(), what);
            rig.close();
        }
        new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
    }

    /**
     * On SyncCANcoder the simulated motor never takes the CANcoder's angle over, and says nothing of it: both
     * are heard, there is no fault, and the angle is wrong.
     */
    @Test
    void anAngleThatTheCancoderDeniesIsNotBelieved() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.SyncCANcoder);
        rig.run(0.5);
        for (int i = 0; i < 5; i++) {
            rig.run(0.1);
            double wrong = rig.steer.getPosition().getValueAsDouble() - rig.angle;
            assertTrue(Math.abs(wrong - Math.rint(wrong)) > 0.1, "the simulation got better: " + wrong);
            assertTrue(rig.seen.turnSteeringLost, "steering lost");
        }
        assertEquals(ControlModeValue.CoastOut, rig.driveMode());
        assertEquals(0, rig.goodSamples);
        assertEquals(0, rig.drivenWhileLost);
    }

    /**
     * The CANcoder still answers, but says that its magnet is out of range. The motor then says 0: near that
     * the two agree, and the wheel would be driven while it cannot turn away from there.
     */
    @Test
    void aBadMagnetCountsAsNoAngle() throws Exception {
        enable(true);
        for (double angle : new double[] {0.3, 0.02}) {
            Rig rig = new Rig(true, angle, SteerFeedbackType.RemoteCANcoder);
            rig.steersTo(angle, "healthy");
            rig.cancoder.getSimState().setMagnetHealth(MagnetHealthValue.Magnet_Red);
            assertTrue(rig.run(3.0, () -> rig.seen.turnSteeringLost), "steering lost at " + angle);
            rig.changes = 0;
            rig.run(0.5);
            assertEquals(0, rig.changes);
            assertEquals(ControlModeValue.CoastOut, rig.driveMode());
            rig.cancoder.getSimState().setMagnetHealth(MagnetHealthValue.Magnet_Green);
            rig.steersTo(0.1, "the magnet is back");
            assertEquals(0, rig.drivenWhileLost);
            rig.close();
        }
        new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
    }

    /**
     * The CANcoder's messages come only every 60 ms, and the wheel turns 0.3 rotations in between. A real
     * motor goes by its own encoder in between. The simulated one does that only on SyncCANcoder.
     */
    @Test
    void aFastWheelWithFewCancoderMessagesIsDriven() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.SyncCANcoder);
        // There it leaves out the gear ratio and the CANcoder's angle, so put both in here
        rig.rotorPerTurn = 1.0;
        rig.rotorOff = 0.0;
        rig.setCancoderRate(16.0);
        rig.pushedPerSec = 5.0;
        rig.run(0.3);
        rig.lostLoops = 0;
        rig.loops = 0;
        rig.longestLoopSecs = 0.0;
        rig.run(1.0);
        assertTrue(rig.loops > 10);
        assertTrue(
                rig.lostLoops == 0 || rig.longestLoopSecs > 0.04,
                "lost in " + rig.lostLoops + " of " + rig.loops + ", longest " + rig.longestLoopSecs);
    }

    /** Its last angle looks fine for a good while, but something else can turn the wheel meanwhile. */
    @Test
    void aWheelWhoseSteerMotorIsSilentRollsFreely() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
        rig.steersTo(0.3, "healthy");
        rig.silenceSteerMotor(true);
        assertTrue(rig.run(3.0, () -> rig.seen.turnSteeringLost), "steering lost");
        rig.changes = 0;
        rig.pushedPerSec = 1.0;
        rig.run(1.2);
        rig.pushedPerSec = Double.NaN;
        assertEquals(0, rig.changes);
        assertEquals(ControlModeValue.CoastOut, rig.driveMode());
        assertEquals(0, rig.goodSamplesWhileLost);
        rig.silenceSteerMotor(false);
        rig.steersTo(0.1, "the motor is back, and the turns it was pushed are no distance");
        assertEquals(1, rig.changes);
        assertEquals(0, rig.drivenWhileLost);
    }

    /**
     * A stopped wheel turns its drive motor by the coupling while it steers. The last steering speed of a
     * silent motor must not go on doing that: here it would be 1.2 wheel rotations per second.
     */
    @Test
    void aSteerMotorThatDiesWhileTurningLeavesNoCreep() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
        rig.steersTo(0.3, "healthy");
        var asked = rig.drive.getClosedLoopReference();
        SimulatedMotors.setRate(asked, 100.0);
        rig.metersPerSec = 0.0;
        rig.pushedPerSec = 2.0;
        assertTrue(
                rig.run(3.0, () -> Math.abs(asked.refresh().getValueAsDouble()) > 0.8),
                "a healthy one is compensated");

        rig.silenceSteerMotor(true);
        rig.longestLoopSecs = 0.0;
        double silentAt = System.nanoTime() / 1e9;
        assertTrue(rig.run(3.0, () -> rig.driveMode() == ControlModeValue.CoastOut), "it rolls");
        double tookSecs = System.nanoTime() / 1e9 - silentAt;
        assertTrue(tookSecs < 0.2 + 2 * rig.longestLoopSecs, "after " + tookSecs);

        // The command alone too, whoever gives it
        for (int i = 0; i < 10; i++) {
            rig.io.setDriveVelocity(0.0);
            sleep(20);
        }
        assertEquals(ControlModeValue.VelocityVoltageFOC, rig.drive.getControlMode().refresh().getValue());
        assertEquals(0.0, asked.refresh().getValueAsDouble(), 1e-3);
    }

    private static void sleep(int millis) {
        try {
            Thread.sleep(millis);
        } catch (InterruptedException e) {
            throw new IllegalStateException(e);
        }
    }

    /** Samples can wait from before the first look, when the motor said 0 for want of a CANcoder. */
    @Test
    void aCancoderThatStartsLateIsNoDistance() throws Exception {
        enable(true);
        Rig rig = new Rig(false, 0.4, SteerFeedbackType.FusedCANcoder);
        for (int i = 0; i < 3; i++) {
            rig.odometryThread.sampleOnce();
        }
        rig.module.periodic();
        assertEquals(0, rig.goodSamples, "nothing was checked yet when those were taken");

        rig.silenceCancoder(true);
        assertTrue(rig.run(3.0, () -> rig.seen.turnSteeringLost), "steering lost");
        rig.run(0.3);
        rig.silenceCancoder(false);
        rig.steersTo(0.4, "the CANcoder is here");
        assertEquals(0, rig.drivenWhileLost);
        assertEquals(0, rig.goodSamplesWhileLost);
    }

    /** One stop and one start for each gap that is too long, and none for a shorter one. */
    @Test
    void aShortGapStopsTheWheelOnceAtMost() {
        enable(true);
        Rig rig = new Rig(false, 0.2, SteerFeedbackType.FusedCANcoder);
        for (double gapSecs : new double[] {0.04, 0.2}) {
            for (int i = 0; i < 4; i++) {
                rig.steersTo(i % 2 == 0 ? 0.3 : 0.2, "before a gap");
                rig.changes = 0;
                rig.longestLoopSecs = 0.0;
                rig.silenceCancoder(true);
                rig.run(gapSecs);
                rig.silenceCancoder(false);
                rig.run(0.5);
                int wanted = gapSecs > 0.1 ? 2 : 0;
                assertTrue(
                        rig.changes == wanted || rig.longestLoopSecs > 0.04,
                        gapSecs + " s: " + rig.changes + " changes, longest loop " + rig.longestLoopSecs);
                assertFalse(rig.seen.turnSteeringLost);
            }
        }
        assertEquals(0, rig.drivenWhileLost);
    }
}
