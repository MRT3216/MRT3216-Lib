// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.drive.SimulatedModule.BATTERY_VOLTS;
import static org.mrt3216.lib.drive.SimulatedModule.COUPLING;
import static org.mrt3216.lib.drive.SimulatedModule.DRIVE_RATIO;
import static org.mrt3216.lib.drive.SimulatedModule.ODOMETRY_HZ;
import static org.mrt3216.lib.drive.SimulatedModule.await;
import static org.mrt3216.lib.drive.SimulatedModule.isOk;
import static org.mrt3216.lib.drive.SimulatedModule.read;
import static org.mrt3216.lib.drive.SimulatedModule.revive;
import static org.mrt3216.lib.drive.SimulatedModule.setEnabled;
import static org.mrt3216.lib.drive.SimulatedModule.silence;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.Arrays;
import java.util.Queue;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.drive.ModuleIO.ModuleIOInputs;

/**
 * What {@link ModuleIOTalonFX} reads from the real devices, on the motors and the CANcoder that
 * Phoenix simulates: every value from the right device in the right unit, and a device that stops
 * answering reported as disconnected.
 */
class ModuleIOTalonFXInputsTest {
    private static final CANBus BUS = new CANBus("module-inputs");
    private static final double TWO_PI = 2.0 * Math.PI;
    private static final double DEFAULT_HZ = 100.0;

    /** Wheel 2 rotations and module half a rotation from where they started, both still turning. */
    @Test
    void positionsAndSpeedsAreTheWheelsOwnInRadians() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 1)) {
            module.encoder.getSimState().setRawPosition(0.25);
            await("the encoder is at a quarter", () -> near(0.25, read(module.turn.getPosition(false)))
                    || near(0.25, read(module.encoder.getPosition(false))));
            module.start();
            ModuleIOInputs in = module.inputs;
            module.loopUntil("the module stands at a quarter", () -> near(0.25, in.turnPosition.getRotations()));
            assertEquals(0.0, in.drivePositionRad, 0.02, "the turned module counts from where it stands");

            module.drive.getSimState().setRawRotorPosition(2.0 * DRIVE_RATIO);
            module.encoder.getSimState().setRawPosition(0.75);
            module.drive.getSimState().setRotorVelocity(5.0 * DRIVE_RATIO);
            module.encoder.getSimState().setVelocity(1.0);

            // Steering half a rotation turned the drive motor by a quarter wheel rotation, and
            // steering at 1 rotation per second turns it at half a wheel rotation per second.
            double wheelRotations = 2.0 - 0.5 * COUPLING;
            double wheelSpeed = 5.0 - 1.0 * COUPLING;
            module.loopUntil(
                    "the new positions and speeds",
                    () ->
                            near(-0.25, in.turnPosition.getRotations())
                                    && Math.abs(in.turnVelocityRadPerSec - TWO_PI) < 0.1
                                    && Math.abs(in.driveVelocityRadPerSec - wheelSpeed * TWO_PI) < 0.1
                                    && Math.abs(in.drivePositionRad - wheelRotations * TWO_PI) < 0.1);
            assertEquals(-0.25, in.turnAbsolutePosition.getRotations(), 0.002);
        }
    }

    /** The turn motor and the encoder each report their own angle. */
    @Test
    void theAbsoluteAngleComesFromTheEncoderAndTheTurnAngleFromTheMotor() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 4)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            module.encoder.getSimState().setRawPosition(0.1);
            module.loopUntil(
                    "both angles",
                    () ->
                            near(0.1, in.turnPosition.getRotations())
                                    && near(0.1, in.turnAbsolutePosition.getRotations()));
            silence(module.turn);
            module.encoder.getSimState().setRawPosition(0.3);
            module.loopUntil("the encoder's angle", () -> near(0.3, in.turnAbsolutePosition.getRotations()));
            assertEquals(0.1, in.turnPosition.getRotations(), 0.002, "the silent motor's last angle");
        }
    }

    @Test
    void voltsAndCurrentsComeFromTheRightMotor() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 7)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            setEnabled(true);
            module.io.setDriveOpenLoop(1.0);
            module.io.setTurnOpenLoop(-0.6);
            module.loopUntil(
                    "both motors run",
                    () -> Math.abs(in.driveAppliedVolts - 1.0) < 0.05 && Math.abs(in.turnAppliedVolts + 0.6) < 0.05);

            // The motors stand still, so each current follows from the volts alone.
            double driveAmps = Math.abs(module.drive.getSimState().getTorqueCurrent());
            double turnAmps = Math.abs(module.turn.getSimState().getTorqueCurrent());
            assertTrue(driveAmps > turnAmps + 5.0 && turnAmps > 5.0, driveAmps + " A and " + turnAmps + " A");
            double driveSupplyAmps = driveAmps * 1.0 / BATTERY_VOLTS;
            double turnSupplyAmps = turnAmps * 0.6 / BATTERY_VOLTS;
            module.loopUntil(
                    "stator currents " + driveAmps + " and " + turnAmps + ", supply currents " + driveSupplyAmps
                            + " and " + turnSupplyAmps,
                    () ->
                            Math.abs(Math.abs(in.driveCurrentAmps) - driveAmps) < 0.5
                                    && Math.abs(Math.abs(in.turnCurrentAmps) - turnAmps) < 0.5
                                    && Math.abs(in.driveSupplyCurrentAmps - driveSupplyAmps) < 0.2
                                    && Math.abs(in.turnSupplyCurrentAmps - turnSupplyAmps) < 0.2);
        }
    }

    /** A motor held back by its limit switch reports a fault. It shows only while it lasts. */
    @Test
    void activeFaultsComeFromTheRightMotor() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 10)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            setEnabled(true);
            module.io.setDriveOpenLoop(1.0);
            module.io.setTurnOpenLoop(-0.6);
            module.loopUntil(
                    "both run without faults",
                    () ->
                            in.driveAppliedVolts > 0.9
                                    && in.turnAppliedVolts < -0.5
                                    && in.driveFaultField == 0
                                    && in.turnFaultField == 0);

            module.drive.getSimState().setForwardLimit(true);
            module.loopUntil("the drive motor's fault", () -> in.driveFaultField != 0);
            assertEquals(0, in.turnFaultField);

            module.turn.getSimState().setReverseLimit(true);
            module.loopUntil("the turn motor's fault", () -> in.turnFaultField != 0);
            assertNotEquals(in.driveFaultField, in.turnFaultField, "another switch, another fault");

            module.drive.getSimState().setForwardLimit(false);
            module.turn.getSimState().setReverseLimit(false);
            module.loopUntil("the faults are over", () -> in.driveFaultField == 0 && in.turnFaultField == 0);
        }
    }

    /**
     * All simulated motors are equally warm, so this checks which motor each temperature signal
     * belongs to, and then puts a signal with a known value in its place.
     */
    @Test
    void eachTemperatureIsItsOwnMotors() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 13)) {
            module.start();
            TalonFX ioDrive = (TalonFX) module.ioField("driveTalon");
            TalonFX ioTurn = (TalonFX) module.ioField("turnTalon");
            assertEquals(module.drive.getDeviceID(), ioDrive.getDeviceID());
            assertEquals(module.turn.getDeviceID(), ioTurn.getDeviceID());
            assertSame(ioDrive.getDeviceTemp(false), module.ioField("driveTemperature"));
            assertSame(ioTurn.getDeviceTemp(false), module.ioField("turnTemperature"));

            module.drive.getSimState().setSupplyVoltage(11.0);
            module.turn.getSimState().setSupplyVoltage(9.0);
            module.setIoField("driveTemperature", ioDrive.getSupplyVoltage(false));
            module.setIoField("turnTemperature", ioTurn.getSupplyVoltage(false));
            module.loopUntil(
                    "11 and 9",
                    () ->
                            Math.abs(module.inputs.driveTemperatureCelsius - 11.0) < 0.1
                                    && Math.abs(module.inputs.turnTemperatureCelsius - 9.0) < 0.1);
        }
    }

    @Test
    void aDeadDriveMotorIsReportedDisconnected() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 16)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            onlyThisOneDisconnects(
                    module,
                    module.drive.getPosition(false).clone(),
                    () -> silence(module.drive),
                    () -> revive(module.drive),
                    () -> in.driveConnected,
                    () -> in.turnConnected && in.turnEncoderConnected);
        }
    }

    @Test
    void aDeadTurnMotorIsReportedDisconnected() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 19)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            onlyThisOneDisconnects(
                    module,
                    module.turn.getPosition(false).clone(),
                    () -> silence(module.turn),
                    () -> revive(module.turn),
                    () -> in.turnConnected,
                    () -> in.driveConnected && in.turnEncoderConnected);
        }
    }

    @Test
    void aDeadEncoderIsReportedDisconnected() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 22)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            BaseStatusSignal angle = module.encoder.getAbsolutePosition(false);
            onlyThisOneDisconnects(
                    module,
                    module.encoder.getAbsolutePosition(false).clone(),
                    () -> SimulatedMotors.setRate(angle, 0.0),
                    () -> SimulatedMotors.setRate(angle, 50.0),
                    () -> in.turnEncoderConnected,
                    () -> in.driveConnected && in.turnConnected);
        }
    }

    /**
     * Stops one device. Its flag must hold for half a second, so that a few late frames raise no alarm,
     * then drop while the others stay up, and come back at once when the device answers again. The
     * half second runs on a hand-set clock, so a slow machine does not matter.
     */
    private static void onlyThisOneDisconnects(
            SimulatedModule module,
            BaseStatusSignal itsSignal,
            Runnable stop,
            Runnable goOn,
            BooleanSupplier connected,
            BooleanSupplier othersConnected) {
        try (FakeMathClock clock = new FakeMathClock()) {
            module.loopUntil("all connected", () -> connected.getAsBoolean() && othersConnected.getAsBoolean());
            stop.run();
            await("the device is silent", () -> !isOk(itsSignal));
            module.loop();
            assertTrue(connected.getAsBoolean(), "the first bad loop raises no alarm");
            clock.nowSecs += 0.45;
            module.loop();
            assertTrue(connected.getAsBoolean(), "nor does 0.45 s without an answer");
            clock.nowSecs += 0.1;
            module.loop();
            assertFalse(connected.getAsBoolean(), "silent for 0.55 s");
            module.loopUntil("the others stay connected", othersConnected);
            assertFalse(connected.getAsBoolean(), "still silent");
            goOn.run();
            module.loopUntil("back without a delay", connected);
        }
    }

    /** Faults come in a slow frame of their own. When only that one is late, the motor is fine. */
    @Test
    void aMissingFaultFrameDoesNotDisconnectTheMotors() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 25);
                FakeMathClock clock = new FakeMathClock()) {
            module.start();
            ModuleIOInputs in = module.inputs;
            module.loopUntil("connected", () -> in.driveConnected && in.turnConnected);
            for (TalonFX motor : new TalonFX[] {module.drive, module.turn}) {
                BaseStatusSignal faults = motor.getFaultField(false);
                SimulatedMotors.setRate(faults, 0.0);
                await("no more fault frames", () -> !isOk(faults));
            }
            for (int i = 0; i < 5; i++) {
                // Good frames in every step, as on a robot: only a motor that stays silent may drop out.
                await(
                        "both motors send",
                        () -> isOk(module.drive.getPosition(false)) && isOk(module.turn.getPosition(false)));
                module.loop();
                clock.nowSecs += 0.3;
            }
            module.loopUntil("still connected", () -> in.driveConnected && in.turnConnected);
        }
    }

    /**
     * A steering motor that answers late, with the module turned by hand meanwhile: the drive distance
     * counts from the first angle that really came in, not from the old one still in memory.
     */
    @Test
    void theDriveDistanceWaitsForAGoodSteeringAngle() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 28)) {
            module.start();
            silence(module.turn);
            await("the turn motor is silent", () -> !isOk(module.turn.getPosition(false)));
            module.loop();
            module.encoder.getSimState().setRawPosition(0.4);
            module.loopUntil(
                    "the encoder sees the turn", () -> near(0.4, module.inputs.turnAbsolutePosition.getRotations()));
            revive(module.turn);
            module.loopUntil("the angle arrives", () -> near(0.4, module.inputs.turnPosition.getRotations()));
            assertEquals(0.0, module.inputs.drivePositionRad, 0.02);
        }
    }

    /** Three samples, taken while the wheel rolls and steers, then nothing is left for the next loop. */
    @Test
    void odometrySamplesKeepTheirOwnValuesAndAreHandedOverOnce() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 31)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            module.loopUntil("the start", () -> in.driveConnected && near(0.0, in.turnPosition.getRotations()));

            double[] motorRotations = {1.0, 2.0, 4.0};
            double[] moduleRotations = {0.1, 0.2, 0.3};
            for (int i = 0; i < 3; i++) {
                double motor = motorRotations[i];
                double angle = moduleRotations[i];
                module.drive.getSimState().setRawRotorPosition(motor * DRIVE_RATIO);
                module.encoder.getSimState().setRawPosition(angle);
                await(
                        "sample " + i,
                        () ->
                                near(motor, read(module.drive.getPosition(false)))
                                        && near(angle, read(module.turn.getPosition(false))));
                module.thread.sampleOnce();
            }
            double[] sampleTimes =
                    ((Queue<?>) module.ioField("timestampQueue")).stream().mapToDouble(t -> (Double) t).toArray();
            module.loop();
            assertArrayEquals(sampleTimes, in.odometryTimestamps, "the times the thread gave them");
            assertEquals(3, in.odometryTimestamps.length);
            assertEquals(3, in.odometryDrivePositionsRad.length);
            assertEquals(3, in.odometryTurnPositions.length);
            assertEquals(3, in.odometryValid.length);
            for (int i = 0; i < 3; i++) {
                double wheelRotations = motorRotations[i] - moduleRotations[i] * COUPLING;
                assertEquals(wheelRotations * TWO_PI, in.odometryDrivePositionsRad[i], 0.03, "sample " + i);
                assertEquals(moduleRotations[i], in.odometryTurnPositions[i].getRotations(), 0.002, "sample " + i);
            }
            assertTrue(in.odometryTimestamps[0] < in.odometryTimestamps[1], "in order");
            assertTrue(in.odometryTimestamps[1] < in.odometryTimestamps[2], "in order");

            module.loop();
            assertEquals(0, in.odometryTimestamps.length);
            assertEquals(0, in.odometryDrivePositionsRad.length);
            assertEquals(0, in.odometryTurnPositions.length);
            assertEquals(0, in.odometryValid.length);

            module.drive.getSimState().setRawRotorPosition(6.0 * DRIVE_RATIO);
            module.encoder.getSimState().setRawPosition(0.4);
            await(
                    "the next sample",
                    () ->
                            near(6.0, read(module.drive.getPosition(false)))
                                    && near(0.4, read(module.turn.getPosition(false))));
            module.thread.sampleOnce();
            module.loop();
            assertEquals(1, in.odometryDrivePositionsRad.length);
            assertEquals((6.0 - 0.4 * COUPLING) * TWO_PI, in.odometryDrivePositionsRad[0], 0.03, "not an old one");
            assertEquals(0.4, in.odometryTurnPositions[0].getRotations(), 0.002, "not an old one");
        }
    }

    /** An odd sample out must cost that sample, not the robot loop. */
    @Test
    void anUnpairedDriveSampleIsLeftOut() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 34)) {
            module.start();
            module.thread.sampleOnce();
            @SuppressWarnings("unchecked")
            Queue<Double> driveSamples = (Queue<Double>) module.ioField("drivePositionQueue");
            driveSamples.add(9.0);
            module.loop();
            assertEquals(1, module.inputs.odometryDrivePositionsRad.length);
            assertEquals(1, module.inputs.odometryTurnPositions.length);
        }
    }

    /** Either motor going quiet spoils the module's samples, one by one, and only while it is quiet. */
    @Test
    void aSampleIsGoodOnlyWhileBothMotorsSend() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 37)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            sampleUntilValid(module, true);
            for (TalonFX motor : new TalonFX[] {module.drive, module.turn}) {
                String what = motor == module.drive ? "drive" : "turn";
                // A busy machine can make a good sample late, so allow a few tries.
                boolean[] seen = {};
                for (int attempt = 0; attempt < 20 && !Arrays.equals(seen, new boolean[] {false, true}); attempt++) {
                    silence(motor);
                    sampleUntilValid(module, false);
                    module.thread.sampleOnce();
                    revive(motor);
                    await(
                            "both motors send",
                            () ->
                                    PhoenixOdometryThread.isArriving(module.drive.getPosition(true))
                                            && PhoenixOdometryThread.isArriving(module.turn.getPosition(true)));
                    module.thread.sampleOnce();
                    module.loop();
                    seen = in.odometryValid;
                }
                assertArrayEquals(new boolean[] {false, true}, seen, what + " motor silent, then back");
            }
        }
    }

    private static void sampleUntilValid(SimulatedModule module, boolean valid) {
        await(
                "a sample that is " + (valid ? "good" : "bad"),
                () -> {
                    try {
                        module.thread.sampleOnce();
                    } catch (InterruptedException e) {
                        throw new IllegalStateException(e);
                    }
                    module.loop();
                    return module.inputs.odometryValid[0] == valid;
                });
    }

    /** The odometry thread runs as the robot's config says. */
    @Test
    void theOdometryThreadGetsTheRateAndTheBusType() throws Exception {
        var canFdField = PhoenixOdometryThread.class.getDeclaredField("canFd");
        canFdField.setAccessible(true);
        try (SimulatedModule module = new SimulatedModule(BUS, 40)) {
            module.start(100.0, false);
            assertEquals(100.0, module.thread.getFrequencyHz());
            assertFalse(canFdField.getBoolean(module.thread));
            module.start(ODOMETRY_HZ, true);
            assertEquals(ODOMETRY_HZ, module.thread.getFrequencyHz());
            assertTrue(canFdField.getBoolean(module.thread));
        }
    }

    /**
     * Positions at the odometry rate, faults at 10 Hz, and what the drive does not read slowed down.
     * Speed, volts and currents share a frame with the position, so their own 50 Hz shows only when the
     * odometry is slower than that.
     */
    @Test
    void signalsAreSentAtTheRatesTheDriveNeeds() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 43)) {
            module.start();
            for (TalonFX motor : new TalonFX[] {module.drive, module.turn}) {
                String what = "motor " + motor.getDeviceID();
                assertEquals(ODOMETRY_HZ, motor.getPosition(false).getAppliedUpdateFrequency(), 1.0, what);
                assertEquals(10.0, motor.getFaultField(false).getAppliedUpdateFrequency(), 0.1, what);
                double supplyHz = motor.getSupplyCurrent(false).getAppliedUpdateFrequency();
                assertTrue(supplyHz >= 9.9, what + " sends its supply current at " + supplyHz + " Hz");
                double temperatureHz = motor.getDeviceTemp(false).getAppliedUpdateFrequency();
                assertTrue(temperatureHz >= 9.9, what + " sends its temperature at " + temperatureHz + " Hz");
                double unused = motor.getDifferentialControlMode(false).getAppliedUpdateFrequency();
                assertTrue(unused <= 4.0, what + " sends an unused signal at " + unused + " Hz");
            }
            assertEquals(
                    50.0, module.encoder.getAbsolutePosition(false).getAppliedUpdateFrequency(), 1.0, "encoder");

            module.start(20.0, true);
            for (TalonFX motor : new TalonFX[] {module.drive, module.turn}) {
                String what = "motor " + motor.getDeviceID();
                assertEquals(50.0, motor.getVelocity(false).getAppliedUpdateFrequency(), 1.0, what);
                assertEquals(50.0, motor.getMotorVoltage(false).getAppliedUpdateFrequency(), 1.0, what);
                assertEquals(50.0, motor.getStatorCurrent(false).getAppliedUpdateFrequency(), 1.0, what);
            }
        }
    }

    /** Phoenix says "rebooted" on the first question after the robot program starts. That is no reboot. */
    @Test
    void aRebootIsReportedOnceForItsOwnMotorAndTheStartIsNot() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 46)) {
            module.start();
            ModuleIOInputs in = module.inputs;
            module.loopWithReboot(true, true);
            assertFalse(in.driveResetOccurred, "the first answer is the start");
            assertFalse(in.turnResetOccurred, "the first answer is the start");

            module.loopWithReboot(true, false);
            assertTrue(in.driveResetOccurred);
            assertFalse(in.turnResetOccurred);
            module.loop();
            assertFalse(in.driveResetOccurred, "one loop only");

            module.loopWithReboot(false, true);
            assertFalse(in.driveResetOccurred);
            assertTrue(in.turnResetOccurred);
            module.loop();
            assertFalse(in.turnResetOccurred, "one loop only");
        }
    }

    /** A rebooted motor sends at its default rates. Setting them blocks, so it waits for a disabled robot. */
    @Test
    void theSignalRatesComeBackAfterARebootOnceTheRobotIsDisabled() throws Exception {
        try (SimulatedModule module = new SimulatedModule(BUS, 49)) {
            module.start();
            module.loop();
            for (boolean driveReboots : new boolean[] {true, false}) {
                String what = driveReboots ? "drive motor" : "turn motor";
                TalonFX motor = driveReboots ? module.drive : module.turn;
                BaseStatusSignal position = motor.getPosition(false);
                SimulatedMotors.setRate(position, DEFAULT_HZ);
                setEnabled(true);
                module.loopWithReboot(driveReboots, !driveReboots);
                module.loop();
                assertEquals(DEFAULT_HZ, position.getAppliedUpdateFrequency(), 1.0, what + ", still enabled");
                setEnabled(false);
                module.loop();
                assertEquals(ODOMETRY_HZ, position.getAppliedUpdateFrequency(), 1.0, what + ", disabled");
            }
        }
    }

    private static boolean near(double expected, double actual) {
        return Math.abs(expected - actual) < 0.002;
    }
}
