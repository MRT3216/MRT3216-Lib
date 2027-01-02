// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import java.lang.reflect.Field;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * A steer motor or its CANcoder goes silent, on a real {@link ModuleIOTalonFX} and the motors Phoenix
 * simulates. The motor's last speed stays frozen, and must not keep driving a wheel that was told to stop.
 */
class SilentSteerMotorTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final double DRIVE_RATIO = 6.746031746031747;
    private static final double COUPLING = 3.5714285714285716;
    private static final double STEER_RATIO = 12.8;
    private static final double RATIO = ModuleIOTalonFX.couplingRatio(COUPLING, DRIVE_RATIO);
    /** How fast the steering turns, module rotations per second. */
    private static final double TURNING = 2.0;
    /** How soon after the last message the stop must hold, seconds. */
    private static final double STOP_LIMIT_SECS = 0.15;
    private static final double CALL_TIMEOUT_SECS = 2.0;
    private static final double RETRY_LIMIT_SECS = 10.0;
    // A simulated device keeps its message rates for the next test in the JVM, and this test stops the
    // steer motor's and the CANcoder's: no other test may use that number.
    private static final int DRIVE_ID = 8;
    private static final int STEER_ID = 9;
    private static final int ENCODER_ID = 9;

    private TalonFX drive; // the module's own handles
    private TalonFX steer;
    private CANcoder encoder;
    private BaseStatusSignal turnVelocity;
    private ModuleIOTalonFX io;
    private Module module;
    private double angle;
    private double lastStep;

    @BeforeEach
    void buildTheModule() throws Exception {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        // The simulated bus starts with its first device, and only then answers the configuration
        try (TalonFX first = new TalonFX(DRIVE_ID, bus);
                TalonFX second = new TalonFX(STEER_ID, bus)) {
            untilOk(() -> first.getVersion(false).waitForUpdate(0.25, false).getStatus());
            untilOk(() -> second.getVersion(false).waitForUpdate(0.25, false).getStatus());
        }

        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.WheelRadius = WHEEL_RADIUS;
        m.DriveMotorId = DRIVE_ID;
        m.SteerMotorId = STEER_ID;
        m.EncoderId = ENCODER_ID;
        m.DriveMotorGearRatio = DRIVE_RATIO;
        m.CouplingGearRatio = COUPLING;
        m.SteerMotorGearRatio = STEER_RATIO;
        m.SlipCurrent = 60.0;
        m.FeedbackSource = SteerFeedbackType.FusedCANcoder;
        m.DriveMotorClosedLoopOutput = ClosedLoopOutputType.Voltage;
        m.SteerMotorClosedLoopOutput = ClosedLoopOutputType.Voltage;
        m.SteerMotorGains = new Slot0Configs().withKP(60.0);
        m.DriveMotorGains = new Slot0Configs().withKV(0.12 * DRIVE_RATIO);
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        io =
                new ModuleIOTalonFX(
                        new SwerveConfig(
                                bus, 0, null, m, m, m, m, 4.0, 100.0, false, 50.0, 5.0, 1.5, null, null, null),
                        m);
        drive = part(io, "driveTalon");
        steer = part(io, "turnTalon");
        encoder = part(io, "cancoder");
        turnVelocity = part(io, "turnVelocity");
        module = new Module(io, 0, m);
        angle = 0.0;
        lastStep = System.nanoTime() / 1e9;
    }

    /** Stops and closes the motors: Phoenix keeps sending the last command of one left open. */
    @AfterEach
    void closeTheModule() {
        if (encoder == null) {
            return; // the setup failed, and that error is the one to show
        }
        drive.setControl(new NeutralOut().withUpdateFreqHz(0));
        steer.setControl(new NeutralOut().withUpdateFreqHz(0));
        try {
            setSteerRate(100.0); // a simulated device keeps its rates: undo a test that failed mid-outage
            setEncoderRate(100.0);
        } finally {
            drive.close();
            steer.close();
            encoder.close();
        }
    }

    @Test
    void aStoppedWheelStaysStoppedWhenItsSteerMotorGoesSilentWhileTurning() throws Exception {
        turnUntilReported(TURNING);
        loop(0.0, TURNING);
        assertEquals(TURNING * RATIO, commanded(), 0.05, "test setup: the steering is made up for");

        setSteerRate(0.0);
        // Changing the rates takes time, and the last message can come at any point in it
        double silentSince = lastMessageTime(turnVelocity);
        // One loop that reads just past a tenth of a second, so a longer limit in the IO fails here
        Unmanaged.feedEnable(1000);
        while (now() < silentSince + 0.105) {
            Thread.sleep(1);
        }
        module.periodic();
        module.runSetpoint(new SwerveModuleVelocity(0.0, Rotation2d.ZERO));
        assertTrue(rolls(), now() - silentSince + " s after the last message");
        while (now() < silentSince + STOP_LIMIT_SECS) {
            loop(0.0, 0.0);
        }
        long loops = 0;
        while (now() < silentSince + 1.5) { // well past the time Phoenix calls the frozen value OK
            loop(0.0, 0.0);
            assertEquals(TURNING, turnVelocity.getValueAsDouble(), 0.05, "test setup: it is frozen");
            assertTrue(rolls(), now() - silentSince + " s after the last message");
            loops++;
        }
        assertTrue(loops > 10, "test setup: " + loops + " loops");

        setSteerRate(100.0);
        turnUntilReported(-TURNING);
        loop(0.0, -TURNING);
        assertEquals(-TURNING * RATIO, commanded(), 0.05, "it is made up for again once it is heard");
    }

    /** One stop, then nothing more, as at the end of a command: the IO itself sends the stop again. */
    @Test
    void oneStopIsNotKeptTurningByASteerMotorThatWentSilent() throws Exception {
        turnUntilReported(TURNING);
        loop(0.0, TURNING); // the stop, with the steering made up for
        setSteerRate(0.0);
        double silentSince = lastMessageTime(turnVelocity);
        do { // at least one read, however long the rates took to change
            Unmanaged.feedEnable(1000);
            Thread.sleep(20);
            module.periodic();
        } while (now() < silentSince + STOP_LIMIT_SECS);
        assertEquals(TURNING, turnVelocity.getValueAsDouble(), 0.05, "test setup: it is frozen");
        assertEquals(0.0, commanded(), 1e-9);

        io.setDriveVelocity(0.0); // a new stop, before the next read
        assertEquals(0.0, commanded(), 1e-9);
    }

    /**
     * While the steer motor is heard the command is what it always was, readings that come late
     * included: with one message every 50 ms, most loops use one that is a loop or two old.
     */
    @Test
    void normalDrivingAndLateReadingsAreCommandedAsBefore() throws Exception {
        int late = 0;
        for (double rateHz : new double[] {100.0, 20.0}) {
            setSteerRate(rateHz);
            turnUntilReported(TURNING);
            int checked = 0;
            for (int i = 0; i < 100; i++) {
                double speed = Math.sin(i / 10.0) * 3.0;
                double wheel = loop(speed, TURNING * Math.cos(i / 15.0));
                double age = turnVelocity.getTimestamp().getLatency(); // after, so at least the age it had
                if (age < ModuleIOTalonFX.MAX_STEER_AGE_SECS) { // a stalled test machine
                    assertEquals(wheel + turnVelocity.getValueAsDouble() * RATIO, commanded(), 1e-9);
                    checked++;
                    late += age > 0.03 ? 1 : 0;
                }
            }
            assertTrue(checked > 50, "test setup: " + checked + " loops at " + rateHz + " Hz");
        }
        assertTrue(late > 10, "test setup: only " + late + " late readings");
    }

    /** Its motor still answers, so nothing else would stop the wheel. */
    @Test
    void aWheelWhoseCancoderGoesSilentRollsFreelyUntilItIsBack() throws Exception {
        for (int i = 0; i < 3; i++) {
            waitUntilDriven();
            setEncoderRate(0.0);
            double silentSince = lastMessageTime(encoder.getAbsolutePosition(false));
            while (now() < silentSince + STOP_LIMIT_SECS) {
                loop(1.0, 0.0);
            }
            int loops = 0;
            while (now() < silentSince + 1.0) {
                assertEquals(0.0, loop(1.0, 0.0), "the returned speed must say that the wheel rolls");
                assertTrue(rolls(), now() - silentSince + " s after the last message");
                loops++;
            }
            assertTrue(loops > 10, "test setup: " + loops + " loops");
            setEncoderRate(100.0);
        }
        waitUntilDriven();
    }

    /** A late robot loop, however late, reads again before it drives. Java's memory clean-up makes some. */
    @Test
    void aLateRobotLoopLetsNoHealthyWheelGo() throws Exception {
        waitUntilDriven();
        for (int millis : new int[] {50, 110, 175, 300, 50, 110, 175, 300}) {
            Unmanaged.feedEnable(1000);
            Thread.sleep(millis);
            loop(1.0, 0.0);
            assertFalse(rolls(), "a loop " + millis + " ms late");
        }
    }

    /** The check is made when the module is read, so a stall after it changes nothing in that loop. */
    @Test
    void aStallInTheMiddleOfALoopLetsNoHealthyWheelGo() throws Exception {
        waitUntilDriven();
        for (int i = 0; i < 5; i++) {
            module.periodic();
            Thread.sleep(175);
            // A new speed, so the command left from before the stall cannot pass for this one
            SwerveModuleVelocity sent =
                    module.runSetpoint(new SwerveModuleVelocity(2.0, Rotation2d.ZERO));
            assertFalse(rolls());
            assertEquals(wheelTurns(sent.velocity), commanded(), 0.05);
            loop(1.0, 0.0);
            assertFalse(rolls());
        }
    }

    /** Characterization drives by voltage. It must let the wheel go just as soon. */
    @Test
    void characterizationLetsAWheelGoWhenItsCancoderGoesSilent() throws Exception {
        waitUntilDriven();
        characterize();
        assertFalse(rolls());
        assertTrue(drive.getAppliedControl() instanceof VoltageOut, "the voltage is not sent");
        setEncoderRate(0.0);
        double silentSince = lastMessageTime(encoder.getAbsolutePosition(false));
        while (now() < silentSince + STOP_LIMIT_SECS) {
            characterize();
        }
        int loops = 0;
        while (now() < silentSince + 1.0) {
            characterize();
            assertTrue(rolls(), now() - silentSince + " s after the last message");
            loops++;
        }
        assertTrue(loops > 10, "test setup: " + loops + " loops");
        setEncoderRate(100.0);
        waitUntilDriven();
    }

    private void characterize() throws InterruptedException {
        Unmanaged.feedEnable(1000);
        moveSteering(0.0);
        Thread.sleep(20);
        module.periodic();
        module.runCharacterization(1.0);
    }

    private void waitUntilDriven() throws InterruptedException {
        double end = now() + RETRY_LIMIT_SECS;
        double asked;
        do {
            assertTrue(now() < end, "not driven: " + drive.getAppliedControl());
            asked = loop(1.0, 0.0);
        } while (rolls() || asked < 1.0 || Math.abs(commanded() - asked) > 0.05);
    }

    private boolean rolls() {
        return drive.getAppliedControl() instanceof CoastOut;
    }

    /** One robot loop. Returns the wheel speed asked of the module, rotations per second. */
    private double loop(double metersPerSec, double turning) throws InterruptedException {
        for (int i = 0; i < 4; i++) {
            Unmanaged.feedEnable(1000);
            moveSteering(turning);
            Thread.sleep(5);
        }
        module.periodic();
        SwerveModuleVelocity sent =
                module.runSetpoint(new SwerveModuleVelocity(metersPerSec, Rotation2d.ZERO));
        return wheelTurns(sent.velocity);
    }

    private static double wheelTurns(double metersPerSec) {
        return metersPerSec / WHEEL_RADIUS / (2.0 * Math.PI);
    }

    /** What the drive motor is told to do, wheel rotations per second. */
    private double commanded() {
        return ((VelocityVoltage) drive.getAppliedControl()).Velocity;
    }

    /** The steering turns at this speed, whatever its motor is told. */
    private void moveSteering(double rotPerSec) {
        double now = now();
        angle += rotPerSec * (now - lastStep);
        lastStep = now;
        steer.getSimState().setSupplyVoltage(12.0);
        steer.getSimState().setRawRotorPosition(angle * STEER_RATIO);
        steer.getSimState().setRotorVelocity(rotPerSec * STEER_RATIO);
        encoder.getSimState().setSupplyVoltage(12.0);
        encoder.getSimState().setRawPosition(angle);
        encoder.getSimState().setVelocity(rotPerSec);
    }

    private void turnUntilReported(double rotPerSec) throws InterruptedException {
        double end = now() + RETRY_LIMIT_SECS;
        do {
            assertTrue(now() < end, "the steer motor still reports " + turnVelocity);
            loop(0.0, rotPerSec);
        } while (Math.abs(turnVelocity.getValueAsDouble() - rotPerSec) > 0.02);
    }

    /** All of these come in one message, as often as any of them asks for. 0 stops it. */
    private void setSteerRate(double rateHz) {
        setRate(
                rateHz,
                steer.getPosition(false),
                steer.getVelocity(false),
                steer.getMotorVoltage(false),
                steer.getStatorCurrent(false),
                steer.getSupplyCurrent(false),
                steer.getDeviceTemp(false),
                steer.getFaultField(false));
    }

    private static void setRate(double rateHz, BaseStatusSignal... signals) {
        for (BaseStatusSignal signal : signals) {
            untilOk(() -> signal.setUpdateFrequency(rateHz, CALL_TIMEOUT_SECS));
        }
    }

    private void setEncoderRate(double rateHz) {
        setRate(
                rateHz,
                encoder.getPosition(false),
                encoder.getAbsolutePosition(false),
                encoder.getVelocity(false));
    }

    private static double lastMessageTime(BaseStatusSignal signal) {
        BaseStatusSignal.refreshAll(signal);
        return now() - signal.getTimestamp().getLatency();
    }

    /** The simulated bus can refuse or lose a message, as a real one can. */
    private static void untilOk(Supplier<StatusCode> call) {
        double end = now() + RETRY_LIMIT_SECS;
        StatusCode status;
        do {
            status = call.get();
        } while (!status.isOK() && now() < end);
        assertTrue(status.isOK(), "the simulated motor did not answer: " + status);
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }

    @SuppressWarnings("unchecked")
    private static <T> T part(ModuleIOTalonFX io, String name) throws ReflectiveOperationException {
        Field field = ModuleIOTalonFX.class.getDeclaredField(name);
        field.setAccessible(true);
        return (T) field.get(io);
    }
}
