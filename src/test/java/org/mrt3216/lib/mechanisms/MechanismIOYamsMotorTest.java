// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/**
 * What {@link MechanismIOYams} sends to a TalonFX, read back from the TalonFX itself, and which of
 * the motor's readings ends up in which input.
 */
class MechanismIOYamsMotorTest {
    /** Counts the calls that keep a YAMS mechanism going. */
    private static final class CountingMechanism extends SmartMechanism {
        int simSteps = 0;
        int telemetryUpdates = 0;

        CountingMechanism(SmartMotorController motor) {
            m_smc = motor;
        }

        @Override
        public void simIterate() {
            simSteps++;
        }

        @Override
        public void updateTelemetry() {
            telemetryUpdates++;
        }

        @Override
        public void visualizationUpdate() {}

        @Override
        public Pose3d getPose3d() {
            return Pose3d.ZERO;
        }

        @Override
        public String getName() {
            return "Counting";
        }
    }

    private TalonFX silent;
    private final List<BenchMechanism> created = new ArrayList<>();

    @BeforeEach
    void enable() {
        assertTrue(HAL.initialize());
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @AfterEach
    void disable() {
        created.forEach(CommandScheduler.getInstance()::unregisterSubsystem);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private static TalonFX motor(int canId) {
        return SimulatedMotors.awaitAnswer(new TalonFX(canId, new CANBus("")));
    }

    private static SmartMotorControllerConfig config() {
        return new SmartMotorControllerConfig(new SubsystemBase() {})
                .withGearing(10.0)
                .withClosedLoopController(4.0, 0.0, 0.0);
    }

    private static CountingMechanism mechanism(TalonFX talon) {
        return new CountingMechanism(new TalonFXWrapper(talon, DCMotor.getKrakenX60(1), config()));
    }

    @Test
    void everyCommandReachesTheTalonFXInMechanismUnits() {
        TalonFX talon = motor(24);
        MechanismIOYams io = new MechanismIOYams(mechanism(talon));

        io.setPosition(-1.5);
        PositionVoltage position = request(PositionVoltage.class, talon);
        assertEquals(-1.5, position.Position, 1e-9);

        io.setVoltage(-3.0);
        assertEquals(-3.0, request(VoltageOut.class, talon).Output, 1e-9);

        io.setVelocity(2.5);
        assertEquals(2.5, request(VelocityVoltage.class, talon).Velocity, 1e-9);

        io.stop();
        assertEquals(0.0, request(DutyCycleOut.class, talon).Output);
    }

    private static <T extends ControlRequest> T request(Class<T> type, TalonFX talon) {
        ControlRequest applied = talon.getAppliedControl();
        assertEquals(type, applied.getClass(), applied.toString());
        return type.cast(applied);
    }

    @Test
    void newGainsAreWrittenToTheTalonFX() {
        TalonFX talon = motor(25);
        MechanismIOYams io = new MechanismIOYams(mechanism(talon));
        io.setPid(7.0, 0.5, 0.25);
        Slot0Configs gains = new Slot0Configs();
        SimulatedMotors.readBack(
                () -> talon.getConfigurator().refresh(gains, SimulatedMotors.CALL_TIMEOUT_SECS));
        assertEquals(7.0, gains.kP, 1e-4);
        assertEquals(0.5, gains.kI, 1e-4);
        assertEquals(0.25, gains.kD, 1e-4);
    }

    /** Without its own step per loop YAMS's simulated mechanism would never move. */
    @Test
    void periodicStepsTheSimulationAndTheTelemetryOnce() {
        CountingMechanism mechanism = mechanism(motor(26));
        MechanismIOYams io = new MechanismIOYams(mechanism);
        for (int loop = 1; loop <= 3; loop++) {
            io.periodic();
            assertEquals(loop, mechanism.simSteps);
            assertEquals(loop, mechanism.telemetryUpdates);
        }
    }

    /** Readings that are all different, with the rotor's ten times the mechanism's. */
    private static final class ScriptedMotor extends TalonFXWrapper {
        Angle toldPosition = null;
        Optional<Current> supplyCurrent = Optional.of(Amps.of(9.0));
        /** What YAMS says the motor controller is; null for the TalonFX. */
        Object vendorMotor = null;

        ScriptedMotor(TalonFX talon) {
            super(talon, DCMotor.getKrakenX60(1), config());
        }

        @Override
        public Object getMotorController() {
            return vendorMotor != null ? vendorMotor : super.getMotorController();
        }

        @Override
        public Angle getMechanismPosition() {
            return Rotations.of(1.25);
        }

        @Override
        public Angle getRotorPosition() {
            return Rotations.of(12.5);
        }

        @Override
        public AngularVelocity getMechanismVelocity() {
            return RotationsPerSecond.of(-3.5);
        }

        @Override
        public AngularVelocity getRotorVelocity() {
            return RotationsPerSecond.of(-35.0);
        }

        @Override
        public Optional<Angle> getMechanismPositionSetpoint() {
            return Optional.of(Rotations.of(2.0));
        }

        @Override
        public Voltage getVoltage() {
            return Volts.of(6.5);
        }

        @Override
        public double getDutyCycle() {
            return 0.54;
        }

        @Override
        public Current getStatorCurrent() {
            return Amps.of(18.0);
        }

        @Override
        public Optional<Current> getSupplyCurrent() {
            return supplyCurrent;
        }

        @Override
        public Temperature getTemperature() {
            return Celsius.of(41.0);
        }

        @Override
        public void setEncoderPosition(Angle angle) {
            toldPosition = angle;
        }
    }

    @Test
    void everyReadingEndsUpInItsOwnInput() {
        ScriptedMotor motor = new ScriptedMotor(motor(27));
        motor.vendorMotor = new Object();
        MotorInputs inputs = new MotorInputs();
        new MechanismIOYams(new CountingMechanism(motor)).updateInputs(inputs);
        assertReadings(inputs);
        motor.vendorMotor = null;

        // Of a TalonFX, position and speed come from its own signals, which know nothing of the script.
        MotorInputs ofTalon = new MotorInputs();
        new MechanismIOYams(new CountingMechanism(motor)).updateInputs(ofTalon);
        assertEquals(0.0, ofTalon.positionRotations, 0.02);
        assertEquals(0.0, ofTalon.velocityRotationsPerSec, 0.02);
        assertOtherReadings(ofTalon);

        MotorInputs direct = new MotorInputs();
        direct.resetOccurred = true; // left from an earlier loop
        MotorInputs.update(direct, motor);
        assertReadings(direct);
        assertFalse(direct.resetOccurred);
    }

    /** Not every motor controller measures it. NaN would spoil every sum it goes into. */
    @Test
    void aMotorThatDoesNotMeasureItsSupplyCurrentShowsNone() {
        ScriptedMotor motor = new ScriptedMotor(motor(27));
        motor.supplyCurrent = Optional.empty();
        MotorInputs inputs = new MotorInputs();
        inputs.supplyCurrentAmps = 5.0;
        MotorInputs.update(inputs, motor);
        assertEquals(0.0, inputs.supplyCurrentAmps);
    }

    private static void assertReadings(MotorInputs inputs) {
        assertEquals(1.25, inputs.positionRotations, 1e-9);
        assertEquals(-3.5, inputs.velocityRotationsPerSec, 1e-9);
        assertOtherReadings(inputs);
    }

    private static void assertOtherReadings(MotorInputs inputs) {
        assertEquals(2.0, inputs.setpointRotations, 1e-9);
        assertEquals(6.5, inputs.appliedVolts, 1e-9);
        assertEquals(18.0, inputs.statorCurrentAmps, 1e-9);
        assertEquals(9.0, inputs.supplyCurrentAmps, 1e-9);
        assertEquals(41.0, inputs.temperatureCelsius, 1e-9);
    }

    @Test
    void aMotorThatNeverHadAPositionGoalShowsNone() {
        MechanismIOYams io = new MechanismIOYams(mechanism(motor(28)));
        MotorInputs inputs = new MotorInputs();
        inputs.setpointRotations = 1.0;
        io.updateInputs(inputs);
        assertTrue(Double.isNaN(inputs.setpointRotations), "got " + inputs.setpointRotations);
    }

    /** YAMS has more to move than the TalonFX: its simulation, and a CANcoder when there is one. */
    @Test
    void yamsIsToldTheHomePositionToo() {
        ScriptedMotor motor = new ScriptedMotor(motor(29));
        new MechanismIOYams(new CountingMechanism(motor)).resetPosition(-2.5);
        assertEquals(-2.5, motor.toldPosition.in(Rotations), 1e-9);
    }

    @Test
    void aRebootIsReportedForOneLoopOnly() {
        boolean[] reset = {false};
        MechanismIOYams io =
                new MechanismIOYams(
                        mechanism(motor(30)), () -> true, () -> reset[0], rotations -> true);
        MotorInputs inputs = new MotorInputs();
        for (boolean rebooted : new boolean[] {false, true, false, false, true, true, false}) {
            reset[0] = rebooted;
            io.updateInputs(inputs);
            assertEquals(rebooted, inputs.resetOccurred);
        }
    }

    /** The first position from after a reboot could look like an arrival. */
    @Test
    void aRebootThatShowsUpWithThePositionIsReportedWithIt() {
        boolean[] rebooted = {false};
        TalonFXWrapper motor =
                new TalonFXWrapper(motor(30), DCMotor.getKrakenX60(1), config()) {
                    @Override
                    public Angle getMechanismPosition() {
                        rebooted[0] = true;
                        return super.getMechanismPosition();
                    }
                };
        MechanismIOYams io =
                new MechanismIOYams(
                        new CountingMechanism(motor), () -> true, () -> rebooted[0], rotations -> true);
        MotorInputs inputs = new MotorInputs();
        io.updateInputs(inputs);
        assertFalse(inputs.resetOccurred, "the boot itself");
        rebooted[0] = false;
        io.updateInputs(inputs);
        assertTrue(inputs.resetOccurred);
    }

    /** The position that counts is the TalonFX's own, which is read after the one from YAMS. */
    @Test
    void theRebootReportIsReadAfterTheTalonFXsOwnPosition() {
        TalonFXWrapper motor =
                new TalonFXWrapper(motor(30), DCMotor.getKrakenX60(1), config()) {
                    @Override
                    public Angle getMechanismPosition() {
                        return Rotations.of(99.0);
                    }
                };
        MotorInputs inputs = new MotorInputs();
        inputs.positionRotations = 77.0;
        double[] atTheReport = {77.0};
        MechanismIOYams io =
                new MechanismIOYams(
                        new CountingMechanism(motor),
                        () -> true,
                        () -> {
                            atTheReport[0] = inputs.positionRotations;
                            return false;
                        },
                        rotations -> true);
        io.updateInputs(inputs);
        assertEquals(inputs.positionRotations, atTheReport[0], "the TalonFX's was not in yet");
        assertTrue(atTheReport[0] < 50.0, "not from the TalonFX: " + atTheReport[0]);
    }

    /** Robot code may ask the TalonFX for its position too, at any moment. */
    @Test
    void aReaderElsewhereDoesNotChangeTheTimedPosition() throws InterruptedException {
        TalonFX talon = motor(30);
        mechanism(talon); // sets the gearing
        MechanismIOYams.TalonPosition position = new MechanismIOYams.TalonPosition(talon);
        turnTo(1.0, talon);
        MotorInputs inputs = new MotorInputs();
        position.read(inputs);
        assertEquals(1.0, inputs.positionRotations, 0.01);
        Thread.sleep(100);
        turnTo(2.0, talon);
        assertFalse(position.isRecent(), "still the age of the one that was read");
    }

    /** Turns the simulated motor, and waits until the TalonFX says the mechanism is there. */
    private static void turnTo(double rotations, TalonFX talon) throws InterruptedException {
        talon.getSimState().setRawRotorPosition(rotations * 10.0);
        long end = System.nanoTime() + 10_000_000_000L;
        while (Math.abs(talon.getPosition().getValueAsDouble() - rotations) > 0.01) {
            assertTrue(System.nanoTime() < end, "the position never arrived");
            Thread.sleep(5);
        }
    }

    /** Whatever kind it is: nobody measured how long any of them can hide that it is dead. */
    @Test
    void anyKindOfEncoderOutsideTheMotorCounts() {
        SmartMotorControllerConfig config = config();
        config.withExternalEncoder(new Object());
        config.withUseExternalFeedbackEncoder(true);
        TalonFXWrapper motor =
                new TalonFXWrapper(motor(30), DCMotor.getKrakenX60(1), config()) {
                    @Override
                    public SmartMotorControllerConfig getConfig() {
                        return config;
                    }
                };
        assertTrue(MechanismIOYams.usesExternalEncoder(motor));
    }

    /** The boot is reported to whoever asks first, so the first loop has to ask even though it ignores it. */
    @Test
    void theBootDoesNotShowUpAsARebootInALaterLoop() {
        boolean[] pending = {true};
        MechanismIOYams io =
                new MechanismIOYams(
                        mechanism(motor(33)),
                        () -> true,
                        () -> {
                            boolean answer = pending[0];
                            pending[0] = false;
                            return answer;
                        },
                        rotations -> true);
        MotorInputs inputs = new MotorInputs();
        for (int loop = 0; loop < 5; loop++) {
            io.updateInputs(inputs);
            assertFalse(inputs.resetOccurred, "loop " + loop);
        }
        pending[0] = true;
        io.updateInputs(inputs);
        assertTrue(inputs.resetOccurred, "a real one");
    }

    /** Not sure is not a yes: homing on a position the motor may not have taken is what goes wrong. */
    @Test
    void aWarningInsteadOfAYesDoesNotCountAsTaken() {
        int warnings = 0;
        for (StatusCode answer : StatusCode.values()) {
            if (answer.isWarning()) {
                warnings++;
                assertFalse(MechanismIOYams.tookIt(answer), answer.toString());
            }
        }
        assertTrue(warnings > 0);
    }

    /**
     * A TalonFX nobody has heard from yet is the one the simulation can show as disconnected: its
     * first message takes about a quarter of a second.
     */
    @Test
    void aTalonFXThatHasNotAnsweredIsDisconnected() throws InterruptedException {
        SmartMotorController yams =
                new TalonFXWrapper(motor(31), DCMotor.getKrakenX60(1), config()) {
                    @Override
                    public Object getMotorController() {
                        return silent;
                    }
                };
        for (int canId : new int[] {17, 18, 19, 20, 21, 22, 23}) { // a busy machine can miss some
            silent = new TalonFX(canId, new CANBus("silent-motors"));
            MechanismIOYams io = new MechanismIOYams(new CountingMechanism(yams));
            MotorInputs inputs = new MotorInputs();
            io.updateInputs(inputs);
            if (silent.isConnected() || inputs.positionRecent) {
                continue; // it may have been heard before the reading, or its first position was
            }
            assertFalse(inputs.connected);

            long end = System.nanoTime() + 10_000_000_000L;
            while (!silent.isConnected() && System.nanoTime() < end) {
                Thread.sleep(5);
            }
            io.updateInputs(inputs);
            assertTrue(inputs.connected, "heard from since");
            return;
        }
        throw new AssertionError("every motor answered before it could be asked");
    }

    /** The mechanism, YAMS and the TalonFX together: a goal, a hold, a reboot. */
    @Test
    void theTalonFXHoldsAGoalUntilItReboots() throws InterruptedException {
        TalonFX talon = motor(32);
        boolean[] reset = {false};
        MechanismIOYams io =
                new MechanismIOYams(
                        mechanism(talon), () -> true, () -> reset[0], rotations -> true);
        BenchMechanism bench = new BenchMechanism("Test/YamsHold", owner -> io, 0.02);
        created.add(bench);
        Command goTo = bench.goToCommand(0.0); // where it is already
        bench.periodic();
        goTo.initialize();
        for (int i = 0; i < 200 && !goTo.isFinished(); i++) {
            goTo.execute();
            Thread.sleep(20);
            bench.periodic();
        }
        assertTrue(goTo.isFinished());
        goTo.end(false);
        bench.periodic();
        assertEquals(0.0, request(PositionVoltage.class, talon).Position);

        reset[0] = true;
        bench.periodic();
        assertEquals(0.0, request(DutyCycleOut.class, talon).Output, "stopped in that very loop");
        reset[0] = false;
        goTo.initialize();
        goTo.execute();
        request(DutyCycleOut.class, talon);
        assertTrue(bench.positionLost());
    }
}
