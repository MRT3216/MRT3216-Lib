// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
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
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.mechanisms.SmartMechanism;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

/** {@link MechanismIOYams} passes on what the motor itself says about its state (issue #120). */
class MechanismIOYamsTest {
    /** The least a YAMS mechanism can be: a motor controller. */
    private static final class BareMechanism extends SmartMechanism {
        BareMechanism(SmartMotorController motor) {
            m_smc = motor;
        }

        @Override
        public void simIterate() {}

        @Override
        public void updateTelemetry() {}

        @Override
        public void visualizationUpdate() {}

        @Override
        public Pose3d getPose3d() {
            return Pose3d.ZERO;
        }

        @Override
        public String getName() {
            return "Bare";
        }
    }

    private static SmartMechanism mechanism(int canId) {
        return mechanism(canId, null);
    }

    /** With {@code vendorMotor}, YAMS says that this is the motor controller, not the TalonFX. */
    private static SmartMechanism mechanism(int canId, Object vendorMotor) {
        assertTrue(HAL.initialize());
        var config = new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0);
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(canId, new CANBus("")));
        return new BareMechanism(
                new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config) {
                    @Override
                    public Object getMotorController() {
                        return vendorMotor != null ? vendorMotor : super.getMotorController();
                    }
                });
    }

    @Test
    void aRebootIsReportedOnceAndTheBootItselfIsNot() {
        boolean[] reset = {true};
        MechanismIOYams io = new MechanismIOYams(mechanism(50), () -> true, () -> reset[0], r -> true, () -> 0.0);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        assertFalse(inputs.resetOccurred, "the first answer is the boot");

        reset[0] = false;
        io.updateInputs(inputs);
        assertFalse(inputs.resetOccurred);
        reset[0] = true;
        io.updateInputs(inputs);
        assertTrue(inputs.resetOccurred);
    }

    @Test
    void aMotorThatDoesNotAnswerIsDisconnectedInThatVeryLoop() {
        boolean[] answers = {true};
        MechanismIOYams io = new MechanismIOYams(mechanism(51), () -> answers[0], () -> false, r -> true, () -> 0.0);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (boolean answer : new boolean[] {true, false, true, false, false, true}) {
            answers[0] = answer;
            io.updateInputs(inputs);
            assertEquals(answer, inputs.connected);
        }
    }

    /** The goal is where the motor last said it is, and it goes silent before it can take the goal. */
    @Test
    void aGoalThatMatchesTheLastPositionOfASilentMotorIsNotReached() {
        DriverStationSim.setEnabled(true); // a disabled mechanism has no goal
        DriverStationSim.notifyNewData();
        for (boolean saysItIsConnected : new boolean[] {false, true}) { // true: not noticed yet
            try (ScriptedTimes motor = new ScriptedTimes(saysItIsConnected ? 45 : 46)) {
                motor.see(5.0, 5.02, 5.04);
                Command goTo = motor.mechanism.goToCommand(0.0);
                goTo.initialize();
                goTo.execute();
                motor.answers = saysItIsConnected;
                motor.time = 5.05; // one more had arrived before the goal was set
                for (int i = 0; i < 40; i++) {
                    motor.mechanism.periodic();
                    goTo.execute();
                    assertFalse(motor.mechanism.atSetpoint(), "loop " + i);
                    assertFalse(goTo.isFinished(), "loop " + i);
                }
                // It answers again, still where it was.
                motor.answers = true;
                motor.see(5.9);
                goTo.execute();
                motor.see(5.92, 5.94);
                assertTrue(goTo.isFinished());
            }
        }
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
    }

    /** The whole way to a TalonFX and back: homing is confirmed by what the motor itself reports. */
    @Test
    void homingIsConfirmedByTheTalonFX() throws InterruptedException {
        MechanismIOYams io = new MechanismIOYams(mechanism(54));
        BenchMechanism mechanism = new BenchMechanism("Test/YamsHoming", owner -> io, 0.02);
        try {
            mechanism.periodic();
            mechanism.setHome(3.0);
            for (int i = 0; i < BenchMechanism.HOME_CONFIRM_LOOPS && mechanism.positionLost(); i++) {
                Thread.sleep(20);
                mechanism.periodic();
            }
            assertFalse(mechanism.positionLost(), "still at " + mechanism.getPositionRotations());
            assertEquals(3.0, mechanism.getPositionRotations(), 0.02);
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(mechanism);
        }
    }

    @Test
    void aResetCountsOnlyOnceTheMotorSaysItTookThatOne() {
        boolean[] reset = {false};
        boolean[] takes = {true};
        double[] written = {Double.NaN};
        MechanismIOYams io =
                new MechanismIOYams(
                        mechanism(55),
                        () -> true,
                        () -> reset[0],
                        rotations -> {
                            written[0] = rotations;
                            return takes[0];
                        },
                        () -> 0.0);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        assertTrue(Double.isNaN(inputs.confirmedResetRotations), "nothing was reset yet");

        for (double home : new double[] {3.0, -1.5}) {
            takes[0] = true;
            io.resetPosition(home);
            assertEquals(home, written[0]);
            io.updateInputs(inputs);
            assertEquals(home, inputs.confirmedResetRotations);

            // The same position again, refused: the yes to the earlier one is not a yes to this one.
            takes[0] = false;
            io.resetPosition(home);
            io.updateInputs(inputs);
            assertTrue(Double.isNaN(inputs.confirmedResetRotations));
        }

        takes[0] = true;
        io.resetPosition(3.0);
        reset[0] = true;
        io.updateInputs(inputs);
        assertTrue(inputs.resetOccurred);
        assertTrue(Double.isNaN(inputs.confirmedResetRotations), "a rebooted motor has forgotten it");
        reset[0] = false;
        io.updateInputs(inputs);
        assertTrue(Double.isNaN(inputs.confirmedResetRotations));
    }

    @Test
    void aPositionIsNewOnlyWhenItIsLaterThanEveryOneBefore() {
        double[] time = {5.0};
        MechanismIOYams io =
                new MechanismIOYams(mechanism(56), () -> true, () -> false, r -> true, () -> time[0]);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        assertFalse(inputs.positionFresh, "the first one could be of any age");
        double[] times = {
            5.02, 5.02, 5.0, 5.01, 5.02, 5.03, Double.NaN, 5.03, 5.04,
            Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, 0.0, 5.04, 5.05
        };
        boolean[] fresh = {
            true, false, false, false, false, true, false, false, true, false, false, false, false, true
        };
        for (int i = 0; i < times.length; i++) {
            time[0] = times[i];
            io.updateInputs(inputs);
            assertEquals(fresh[i], inputs.positionFresh, "loop " + i);
        }
    }

    /**
     * Homing at 0 with a motor that reads 0 all along and says yes to every reset, so that only the
     * times of its positions decide.
     */
    private static final class ScriptedTimes implements AutoCloseable {
        double time = Double.NaN;
        boolean reset = false;
        boolean answers = true;
        final BenchMechanism mechanism;

        ScriptedTimes(int canId) {
            MechanismIOYams io =
                    new MechanismIOYams(mechanism(canId), () -> answers, this::resetSinceLastAsked, r -> true, () -> time);
            mechanism = new BenchMechanism("Test/YamsTimes", owner -> io, 0.02);
        }

        /** Like the TalonFX: each reboot is reported to one call, whenever that comes. */
        private boolean resetSinceLastAsked() {
            boolean answer = reset;
            reset = false;
            return answer;
        }

        /** One loop per time; true as soon as the mechanism counts as homed. */
        boolean homesOn(double... times) {
            for (double t : times) {
                time = t;
                mechanism.periodic();
                assertEquals(0.0, mechanism.getPositionRotations(), 0.02, "it reads home");
                if (!mechanism.positionLost()) {
                    return true;
                }
            }
            return false;
        }

        /** One loop per time, homed or not. */
        void see(double... times) {
            for (double t : times) {
                time = t;
                mechanism.periodic();
            }
        }

        @Override
        public void close() {
            CommandScheduler.getInstance().unregisterSubsystem(mechanism);
        }
    }

    @Test
    void homingTakesFivePositionsEachLaterThanAllBefore() {
        try (ScriptedTimes motor = new ScriptedTimes(58)) {
            motor.see(5.0);
            motor.mechanism.setHome(0.0);
            assertFalse(motor.homesOn(5.01, 5.02, 5.03, 5.04));
            assertTrue(motor.homesOn(5.05));
        }
    }

    /** The same few old positions over and over, for longer than homing waits. */
    @Test
    void oldPositionsComingBackNeverHome() {
        double nan = Double.NaN;
        double[][] patterns = {
            {5.04},
            {5.03, 5.04},
            {5.04, 5.03, 5.02, 5.01},
            {5.01, 5.02, 5.03, 5.04}, // counting up, but all seen before
            {nan},
            {nan, 5.04},
            {nan, 5.03, nan, 5.04},
            {0.0, 5.04},
            {Double.NEGATIVE_INFINITY, 5.04, Double.POSITIVE_INFINITY, 5.04}
        };
        try (ScriptedTimes motor = new ScriptedTimes(59)) {
            motor.see(5.0, 5.04);
            for (double[] pattern : patterns) {
                // Seen before homing began.
                motor.mechanism.setHome(0.0);
                for (int i = 0; i < 40; i++) {
                    assertFalse(motor.homesOn(pattern), Arrays.toString(pattern));
                }
            }
            // Seen while homing: four count, and none of them counts again.
            for (int p = 0; p < patterns.length; p++) {
                double base = 10.0 + p;
                motor.see(base);
                motor.mechanism.setHome(0.0);
                assertFalse(motor.homesOn(base + 0.01, base + 0.02, base + 0.03, base + 0.04));
                for (int i = 0; i < 40; i++) {
                    for (double t : patterns[p]) {
                        assertFalse(motor.homesOn(t + base - 5.0), Arrays.toString(patterns[p]));
                    }
                }
            }
        }
    }

    /** An old one is back at the very moment of the reset, and the rest follow it once more. */
    @Test
    void oldPositionsPlayedBackFromTheResetOnDoNotHome() {
        try (ScriptedTimes motor = new ScriptedTimes(47)) {
            motor.see(5.0, 5.01, 5.02, 5.03, 5.04, 5.05, 5.06);
            motor.time = 5.0;
            motor.mechanism.setHome(0.0);
            assertFalse(motor.homesOn(5.01, 5.02, 5.03, 5.04, 5.05, 5.06));
        }
    }

    /** Old and missing ones in between neither count nor start it over. */
    @Test
    void newPositionsCountAroundOldOnes() {
        try (ScriptedTimes motor = new ScriptedTimes(60)) {
            motor.see(5.0);
            motor.mechanism.setHome(0.0);
            assertFalse(
                    motor.homesOn(5.01, 5.01, 5.02, Double.NaN, 5.02, 5.03, 5.01, 5.03, 5.04, 4.0, 5.04));
            assertTrue(motor.homesOn(5.05));
        }
    }

    @Test
    void aNewAttemptMidCountStartsOverAndKeepsWhatWasSeen() {
        try (ScriptedTimes motor = new ScriptedTimes(61)) {
            motor.see(5.0);
            motor.mechanism.setHome(0.0);
            assertFalse(motor.homesOn(5.01, 5.02, 5.03, 5.04));
            motor.mechanism.setHome(0.0);
            assertFalse(motor.homesOn(5.01, 5.02, 5.03, 5.04), "all from before this attempt");
            assertFalse(motor.homesOn(5.05, 5.06, 5.07, 5.08));
            assertTrue(motor.homesOn(5.09));
        }
    }

    /** What had already arrived when the reset was sent is no answer to it. */
    @Test
    void aPositionThatWasThereBeforeTheResetDoesNotCount() {
        try (ScriptedTimes motor = new ScriptedTimes(62)) {
            motor.see(5.0);
            motor.time = 5.01; // arrived since the last loop
            motor.mechanism.setHome(0.0);
            assertFalse(motor.homesOn(5.01, 5.02, 5.03, 5.04, 5.05));
            assertTrue(motor.homesOn(5.06));
        }
    }

    /** A reboot does not restart the robot controller's clock, so what was seen before stays old. */
    @Test
    void oldPositionsPlayedBackAfterARebootDoNotHome() {
        for (double withTheReboot : new double[] {100.05, 100.0}) { // new, or an old one already
            try (ScriptedTimes motor = new ScriptedTimes(withTheReboot == 100.0 ? 43 : 48)) {
                motor.see(100.0, 100.01, 100.02, 100.03, 100.04, 100.05);
                motor.reset = true;
                motor.see(withTheReboot);
                motor.reset = false;
                motor.time = 100.0; // an old one is back at the very moment of the reset
                motor.mechanism.setHome(0.0);
                assertFalse(motor.homesOn(100.01, 100.02, 100.03, 100.04, 100.05));
                assertFalse(motor.homesOn(100.06, 100.07, 100.08, 100.09));
                assertTrue(motor.homesOn(100.10));
            }
        }
    }

    /** A clock that jumps back proves nothing, so it stays locked, with a reboot or without. */
    @Test
    void aClockThatStartsOverDoesNotHome() {
        for (boolean reboot : new boolean[] {false, true}) {
            try (ScriptedTimes motor = new ScriptedTimes(reboot ? 44 : 49)) {
                motor.see(100.0, 100.01);
                motor.reset = reboot;
                motor.see(100.02);
                motor.reset = false;
                motor.time = 0.0;
                motor.mechanism.setHome(0.0);
                for (int i = 1; i < 40; i++) {
                    assertFalse(motor.homesOn(0.01 * i));
                }
            }
        }
    }

    /** Homed before the first loop; the motor said yes, and then it reboots at zero. */
    @Test
    void aRebootBetweenAnEarlyHomingAndTheFirstLoopIsNoticed() {
        for (boolean reboots : new boolean[] {true, false}) {
            try (ScriptedTimes motor = new ScriptedTimes(reboots ? 41 : 42)) {
                motor.time = 5.0;
                motor.reset = true; // the boot itself, which means nothing
                motor.mechanism.setHome(0.0);
                if (reboots) {
                    motor.reset = true;
                }
                motor.see(5.01);
                assertEquals(!reboots, motor.homesOn(5.02, 5.03, 5.04, 5.05, 5.06, 5.07));
            }
        }
    }

    /** No time yet must not look like a motor whose times can't be known. */
    @Test
    void aMotorWithTimesIsKnownToHaveThemBeforeTheFirstOne() {
        double[] time = {Double.NaN};
        for (boolean known : new boolean[] {true, false}) {
            time[0] = Double.NaN;
            MechanismIOYams io =
                    known
                            ? new MechanismIOYams(
                                    mechanism(39), () -> true, () -> false, r -> true, () -> time[0], true)
                            : new MechanismIOYams(
                                    mechanism(40), () -> true, () -> false, r -> true, () -> time[0]);
            MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
            io.updateInputs(inputs);
            assertEquals(known, inputs.positionTimed);
            assertFalse(inputs.positionFresh);
            time[0] = 5.0;
            io.updateInputs(inputs);
            assertTrue(inputs.positionTimed);
            time[0] = Double.NaN;
            io.updateInputs(inputs);
            assertTrue(inputs.positionTimed, "for good");
        }
    }

    /** A TalonFX that no longer sends its position: the last one is still there to read. */
    @Test
    void aTalonFXsPositionIsNewOnlyWhileItSendsIt() throws InterruptedException {
        SmartMechanism mechanism = mechanism(57);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MechanismIOYams io = new MechanismIOYams(mechanism);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        for (int i = 0; i < 5; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertTrue(inputs.positionFresh, "loop " + i);
        }

        SimulatedMotors.setRate(talon.getPosition(), 0.0);
        Thread.sleep(200);
        io.updateInputs(inputs); // what was still on its way
        for (int i = 0; i < 5; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertFalse(inputs.positionFresh, "loop " + i);
            assertTrue(inputs.positionTimed);
        }
    }

    /**
     * On a CAN 2.0 bus the rotor's position and speed, which YAMS reads, come 4 times a second.
     * Phoenix's simulation sends them with the others, so YAMS is made to answer with old ones here: a
     * position marked new must be where the mechanism is now.
     */
    @Test
    void theLoggedPositionIsTheOneThatIsTimed() throws InterruptedException {
        assertTrue(HAL.initialize());
        var config = new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0);
        TalonFX talon = SimulatedMotors.awaitAnswer(new TalonFX(35, new CANBus("")));
        MechanismIOYams io =
                new MechanismIOYams(
                        new BareMechanism(
                                new TalonFXWrapper(talon, DCMotor.getKrakenX60(1), config) {
                                    @Override
                                    public Angle getRotorPosition() {
                                        return Rotations.of(0.0);
                                    }

                                    @Override
                                    public AngularVelocity getRotorVelocity() {
                                        return RotationsPerSecond.of(0.0);
                                    }
                                }));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        for (double rotations : new double[] {0.5, -0.25, 1.75}) {
            talon.getSimState().setRawRotorPosition(rotations * 10.0);
            talon.getSimState().setRotorVelocity(rotations * 10.0);
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertTrue(inputs.positionFresh);
            assertEquals(rotations, inputs.positionRotations, 0.005, "in mechanism rotations");
            assertEquals(rotations, inputs.velocityRotationsPerSec, 0.005);
        }
    }

    /** What is read is as new as its time says, even if a newer one arrives in between. */
    @Test
    void theTimeAndThePositionAreOfOneReading() throws InterruptedException {
        SmartMechanism mechanism = mechanism(33);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MechanismIOYams.TalonPosition position = new MechanismIOYams.TalonPosition(talon);
        talon.getSimState().setRawRotorPosition(5.0);
        Thread.sleep(100);
        position.time();
        talon.getSimState().setRawRotorPosition(20.0);
        Thread.sleep(100);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        position.read(inputs);
        assertEquals(0.5, inputs.positionRotations, 0.005);
        position.time();
        position.read(inputs);
        assertEquals(2.0, inputs.positionRotations, 0.005);
    }

    /** YAMS reads the position a little later than its time is read; {@code meanwhile} runs in between. */
    private static SmartMechanism slowlyRead(int canId, CANcoder encoder, Runnable meanwhile) {
        var config =
                new SmartMotorControllerConfig(new SubsystemBase() {})
                        .withGearing(10.0)
                        .withExternalEncoder(encoder)
                        .withUseExternalFeedbackEncoder(true);
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(canId, new CANBus("")));
        return new BareMechanism(
                new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config) {
                    @Override
                    public Angle getMechanismPosition() {
                        meanwhile.run();
                        return super.getMechanismPosition();
                    }
                });
    }

    /** One that lands between the time and the value is logged now. It is not new in the next loop. */
    @Test
    void anEncoderReadingThatArrivesInBetweenCountsOnce() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(58, new CANBus(""));
        Runnable[] meanwhile = {() -> {}};
        MechanismIOYams io = new MechanismIOYams(slowlyRead(58, encoder, () -> meanwhile[0].run()));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        encoder.getSimState().setRawPosition(0.25);
        for (int i = 0; i < 4; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
        }
        assertTrue(inputs.positionFresh);
        assertTrue(inputs.externalEncoder);
        assertEquals(0.25, inputs.positionRotations, 0.005);

        meanwhile[0] =
                () -> {
                    meanwhile[0] = () -> {}; // only once: it is read again after this
                    encoder.getSimState().setRawPosition(0.375);
                    sleep(100);
                    SimulatedMotors.setRate(encoder.getPosition(), 0.0); // that was the last one
                    sleep(50);
                };
        Thread.sleep(100);
        io.updateInputs(inputs);
        assertTrue(inputs.positionFresh);
        assertEquals(0.375, inputs.positionRotations, 0.005, "the later one is what is logged");
        Thread.sleep(50);
        io.updateInputs(inputs);
        assertFalse(inputs.positionFresh, "the same reading again");
    }

    /** A position from before a reset proves nothing about it, even if the motor vouches only later. */
    @Test
    void anEncoderReadingFromBeforeAResetIsNotNewAfterIt() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(62, new CANBus(""));
        SmartMechanism mechanism = mechanismWithEncoder(62, encoder, true);
        MechanismIOYams io = new MechanismIOYams(mechanism);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        List<StatusSignal<Boolean>> words =
                List.of(
                        talon.getFault_RemoteSensorDataInvalid(),
                        talon.getStickyFault_RemoteSensorDataInvalid());
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (int i = 0; i < 4; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
        }
        assertTrue(inputs.positionFresh);
        setRates(words, 0.0);
        Thread.sleep(50);
        io.updateInputs(inputs); // uses the motor's last word
        SimulatedMotors.setRate(encoder.getPosition(), 100.0);
        Thread.sleep(50);
        SimulatedMotors.setRate(encoder.getPosition(), 0.0);
        Thread.sleep(50);
        io.resetPosition(0.0);
        SimulatedMotors.setRate(encoder.getPosition(), 0.0);
        setRates(words, 100.0);
        Thread.sleep(50);
        io.updateInputs(inputs);
        assertFalse(inputs.positionFresh);
    }

    @Test
    void aMotorReadingFromBeforeAResetIsNotNewAfterIt() throws InterruptedException {
        SmartMechanism mechanism = mechanism(18);
        MechanismIOYams io = new MechanismIOYams(mechanism);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (int i = 0; i < 3; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
        }
        assertTrue(inputs.positionFresh);
        assertFalse(inputs.externalEncoder);
        Thread.sleep(100);
        SimulatedMotors.setRate(talon.getPosition(), 0.0); // one more came, and that is all
        Thread.sleep(50);
        io.resetPosition(0.0);
        io.updateInputs(inputs);
        assertFalse(inputs.positionFresh);
    }

    /** The same for a time that the robot code supplies. */
    @Test
    void aSuppliedTimeThatMovesOnInBetweenCountsOnce() {
        double[] time = {1.0};
        double[] step = {0.0};
        assertTrue(HAL.initialize());
        SmartMechanism mechanism =
                slowlyRead(59, new CANcoder(59, new CANBus("")), () -> time[0] += step[0]);
        MechanismIOYams io =
                new MechanismIOYams(mechanism, () -> true, () -> false, r -> true, () -> time[0]);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        time[0] = 2.0;
        step[0] = 1.0;
        io.updateInputs(inputs);
        assertTrue(inputs.positionFresh);
        step[0] = 0.0;
        io.updateInputs(inputs);
        assertFalse(inputs.positionFresh);
        time[0] = 10.0; // later than all that arrived in that loop
        io.updateInputs(inputs);
        assertTrue(inputs.positionFresh);
    }

    /**
     * An encoder that keeps step with the loop: each reading arrives while the position is read, just
     * before or just after YAMS takes the value. All of them count, each with its own value.
     */
    @Test
    void anEncoderInStepWithTheLoopStillCounts() {
        assertTrue(HAL.initialize());
        double[] reading = {1.0}; // the time of the newest one, and its value
        boolean[] arrives = {false};
        boolean[] beforeTheValue = {false};
        Runnable arrival =
                () -> {
                    if (arrives[0]) {
                        reading[0] += 1.0;
                        arrives[0] = false;
                    }
                };
        var config = new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0);
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(17, new CANBus("")));
        SmartMechanism mechanism =
                new BareMechanism(
                        new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config) {
                            @Override
                            public Angle getMechanismPosition() {
                                if (beforeTheValue[0]) {
                                    arrival.run();
                                }
                                Angle value = Rotations.of(reading[0]);
                                arrival.run();
                                return value;
                            }
                        });
        MechanismIOYams io =
                new MechanismIOYams(mechanism, () -> true, () -> false, r -> true, () -> reading[0]);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        for (int i = 0; i < 20; i++) {
            arrives[0] = true;
            beforeTheValue[0] = i % 4 < 2;
            io.updateInputs(inputs);
            assertTrue(inputs.positionFresh, "loop " + i);
            assertEquals(reading[0], inputs.positionRotations, 1e-9, "the newest one, loop " + i);
        }
        io.updateInputs(inputs);
        assertFalse(inputs.positionFresh, "none arrived");
    }

    private static void setRates(List<StatusSignal<Boolean>> signals, double hz) {
        for (var signal : signals) {
            SimulatedMotors.setRate(signal, hz);
        }
    }

    private static void sleep(long millis) {
        try {
            Thread.sleep(millis);
        } catch (InterruptedException e) {
            throw new IllegalStateException(e);
        }
    }

    private static SmartMechanism mechanismWithEncoder(int canId, Object encoder, boolean used) {
        return mechanismWithEncoder(canId, encoder, used, new TalonFXConfiguration());
    }

    private static SmartMechanism mechanismWithEncoder(
            int canId, Object encoder, boolean used, TalonFXConfiguration talonConfig) {
        var config =
                new SmartMotorControllerConfig(new SubsystemBase() {})
                        .withGearing(10.0)
                        .withVendorConfig(talonConfig)
                        .withExternalEncoder(encoder)
                        .withUseExternalFeedbackEncoder(used);
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(canId, new CANBus("")));
        return new BareMechanism(new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config));
    }

    /** The motor still answers and sends its position, but the logged one is the CANcoder's. */
    @Test
    void aDeadCANcodersLastPositionIsNotNew() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(34, new CANBus(""));
        MechanismIOYams io = new MechanismIOYams(mechanismWithEncoder(34, encoder, true));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        encoder.getSimState().setRawPosition(0.25);
        Thread.sleep(200);
        io.updateInputs(inputs);
        for (int i = 0; i < 5; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertTrue(inputs.positionFresh, "loop " + i);
            assertEquals(0.25, inputs.positionRotations, 0.005);
        }

        SimulatedMotors.setRate(encoder.getPosition(), 0.0);
        Thread.sleep(200);
        io.updateInputs(inputs); // what was still on its way
        for (int i = 0; i < 5; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertFalse(inputs.positionFresh, "loop " + i);
            assertTrue(inputs.positionTimed);
            assertTrue(inputs.connected, "the motor itself still answers");
        }
        var position = encoder.getPosition();
        assertFalse(position.getStatus().isOK(), "by now Phoenix calls it stale");
        assertTrue(Double.isNaN(MechanismIOYams.arrivalTime(position)));
    }

    /** It still answers and sends a position, but the motor says that it is worth nothing. */
    @Test
    void aPositionTheMotorDoesNotTrustIsNotNew() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(31, new CANBus(""));
        SmartMechanism mechanism = mechanismWithEncoder(31, encoder, true);
        MechanismIOYams io = new MechanismIOYams(mechanism);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        assertTrue(talon.getFault_RemoteSensorDataInvalid().getAppliedUpdateFrequency() >= 50.0);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        encoder.getSimState().setRawPosition(0.25);
        for (boolean good : new boolean[] {true, false, true}) {
            encoder.getSimState()
                    .setMagnetHealth(good ? MagnetHealthValue.Magnet_Green : MagnetHealthValue.Magnet_Red);
            Thread.sleep(400);
            io.updateInputs(inputs);
            var position = encoder.getPosition();
            for (int i = 0; i < 4; i++) {
                double was = position.refresh().getAllTimestamps().getSystemTimestamp().getTime();
                Thread.sleep(100);
                double is = position.refresh().getAllTimestamps().getSystemTimestamp().getTime();
                assertTrue(is > was, "the CANcoder still sends its position");
                io.updateInputs(inputs);
                assertEquals(good, inputs.positionFresh, "loop " + i);
                assertTrue(inputs.positionTimed);
                assertTrue(inputs.connected);
            }
        }
    }

    /**
     * A fault that comes and goes between two loops: no read of the fault itself ever shows it. The
     * loop after it must know all the same, and a while later everything counts again.
     */
    @Test
    void aFaultThatIsOverBeforeTheNextLoopIsStillSeen() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(16, new CANBus(""));
        SmartMechanism mechanism = mechanismWithEncoder(16, encoder, true);
        MechanismIOYams io = new MechanismIOYams(mechanism);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        encoder.getSimState().setRawPosition(0.25);
        for (int round = 0; round < 3; round++) {
            boolean counts = false;
            for (int i = 0; i < 25; i++) {
                Thread.sleep(20);
                io.updateInputs(inputs);
                counts = inputs.positionFresh;
            }
            assertTrue(counts, "round " + round);
            assertFalse(inputs.encoderFault, "an old fault is over at last");

            encoder.getSimState().setMagnetHealth(MagnetHealthValue.Magnet_Red);
            Thread.sleep(60);
            encoder.getSimState().setMagnetHealth(MagnetHealthValue.Magnet_Green);
            Thread.sleep(60);
            assertFalse(talon.getFault_RemoteSensorDataInvalid().getValue(), "over again");
            io.updateInputs(inputs);
            assertTrue(inputs.encoderFault, "round " + round);
            assertFalse(inputs.positionFresh);
        }
    }

    /** The same position and speed as YAMS works out from the rotor, for each gearing and direction. */
    @Test
    void theLoggedPositionAndSpeedAreThoseOfYams() throws InterruptedException {
        assertTrue(HAL.initialize());
        TalonFX talon = SimulatedMotors.awaitAnswer(new TalonFX(15, new CANBus("")));
        for (double gearing : new double[] {1.0, 4.0, 27.5}) {
            for (boolean inverted : new boolean[] {false, true}) {
                String what = gearing + " to 1, inverted " + inverted;
                var config =
                        new SmartMotorControllerConfig(new SubsystemBase() {})
                                .withGearing(gearing)
                                .withMotorInverted(inverted);
                var motor = new TalonFXWrapper(talon, DCMotor.getKrakenX60(1), config);
                MechanismIOYams io = new MechanismIOYams(new BareMechanism(motor));
                MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
                talon.getSimState().setRawRotorPosition(5.0);
                talon.getSimState().setRotorVelocity(12.0);
                Thread.sleep(400); // the rotor's own signals are slow
                io.updateInputs(inputs);
                assertEquals(12.0 / gearing, Math.abs(inputs.velocityRotationsPerSec), 0.01, what);
                assertEquals(
                        motor.getMechanismVelocity().in(RotationsPerSecond),
                        inputs.velocityRotationsPerSec,
                        0.01,
                        what);
                assertEquals(
                        motor.getMechanismPosition().in(Rotations), inputs.positionRotations, 0.01, what);
            }
        }
    }

    @Test
    void eitherFaultCountsAndOnlyOneThatIsOverIsCleared() {
        assertFalse(MechanismIOYams.Voucher.isReported(false, false));
        assertTrue(MechanismIOYams.Voucher.isReported(true, false));
        assertTrue(MechanismIOYams.Voucher.isReported(false, true));
        assertTrue(MechanismIOYams.Voucher.isReported(true, true));
        assertFalse(MechanismIOYams.Voucher.isOver(false, false));
        assertFalse(MechanismIOYams.Voucher.isOver(true, false));
        assertTrue(MechanismIOYams.Voucher.isOver(false, true));
        assertFalse(MechanismIOYams.Voucher.isOver(true, true));
    }

    /** What can come from an external encoder and from the motor that judges it, in one loop. */
    private enum Reading {
        FRESH,
        POSITION_OLD,
        POSITION_FAILED,
        WORD_OLD,
        WORD_FAILED,
        STICKY_OLD,
        STICKY_FAILED,
        BOTH_OLD,
        /** The motor says that the data is invalid; new positions keep coming. */
        FAULTED,
        /** The same, but the motor needs two loops to say so. */
        UNPLUGGED,
        /** The fault came and went since the last loop: only the sticky one still shows it. */
        MISSED_FAULT
    }

    /**
     * Every kind of reading, in every order, four in a row. The rules say what may count as new
     * without repeating how the code works it out.
     */
    @Test
    void noOrderOfReadingsMakesAnUnvouchedPositionNew() {
        double[] vouched = {0.0};
        MechanismIOYams.Voucher voucher = new MechanismIOYams.Voucher();
        MechanismIOYams io =
                new MechanismIOYams(
                        mechanism(29), () -> true, () -> false, r -> true, () -> vouched[0], true);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        Reading[] kinds = Reading.values();
        int length = 4;
        double now = 1.0;
        double position = 1.0; // when each last arrived
        double word = 1.0;
        double sticky = 1.0;
        for (int order = 0; order < Math.pow(kinds.length, length); order++) {
            Reading[] sequence = new Reading[length + 3];
            sequence[0] = sequence[1] = sequence[2] = Reading.FRESH;
            for (int i = 0, rest = order; i < length; i++, rest /= kinds.length) {
                sequence[i + 3] = kinds[rest % kinds.length];
            }
            boolean invalid = false; // the word last arrived
            boolean stickyInvalid = false;
            int newSinceFineWord = 0;
            int newSinceFineSticky = 0;
            int newSincePosition = 0;
            int unplugged = 0;
            int newWhileUnplugged = 0;
            for (int i = 0; i < sequence.length; i++) {
                Reading kind = sequence[i];
                String what = Arrays.toString(sequence) + " at " + i;
                now += 0.02;
                boolean positionArrives =
                        kind != Reading.POSITION_OLD
                                && kind != Reading.POSITION_FAILED
                                && kind != Reading.BOTH_OLD;
                boolean wordArrives =
                        kind != Reading.WORD_OLD && kind != Reading.WORD_FAILED && kind != Reading.BOTH_OLD;
                boolean stickyArrives =
                        kind != Reading.STICKY_OLD
                                && kind != Reading.STICKY_FAILED
                                && kind != Reading.BOTH_OLD;
                unplugged = kind == Reading.UNPLUGGED ? unplugged + 1 : 0;
                if (positionArrives) {
                    position = now;
                    newSincePosition = 0;
                }
                if (wordArrives) {
                    word = now - 0.005; // the two messages come at different moments
                    invalid = kind == Reading.FAULTED || unplugged > 2;
                    newSinceFineWord = 0;
                }
                if (stickyArrives) {
                    sticky = now - 0.004;
                    // It is cleared as soon as the fault is over.
                    stickyInvalid =
                            kind == Reading.FAULTED || unplugged > 2 || kind == Reading.MISSED_FAULT;
                    newSinceFineSticky = 0;
                }
                vouched[0] =
                        voucher.vouch(
                                kind == Reading.POSITION_FAILED ? Double.NaN : position,
                                kind == Reading.WORD_FAILED ? Double.NaN : word,
                                kind == Reading.STICKY_FAILED ? Double.NaN : sticky,
                                invalid || stickyInvalid);
                io.updateInputs(inputs);
                newWhileUnplugged =
                        kind != Reading.UNPLUGGED ? 0 : newWhileUnplugged + (inputs.positionFresh ? 1 : 0);
                assertTrue(newWhileUnplugged <= 2, "only until the motor says so: " + what);

                if (inputs.positionFresh) {
                    assertFalse(
                            invalid || stickyInvalid, "the motor's last word is that it is worth nothing: " + what);
                    assertTrue(kind != Reading.POSITION_FAILED && kind != Reading.WORD_FAILED, what);
                    assertTrue(kind != Reading.STICKY_FAILED, what);
                    assertTrue(++newSinceFineSticky <= 1, "one word vouches once: " + what);
                    assertTrue(kind != Reading.BOTH_OLD || i > 0 && sequence[i - 1] != kind, what);
                    // One may still count after the last message; a goal needs two
                    assertTrue(++newSinceFineWord <= 1, "one word vouches once: " + what);
                    assertTrue(++newSincePosition <= 1, "one position counts once: " + what);
                } else if (i > 0) {
                    assertFalse(
                            kind == Reading.FRESH && sequence[i - 1] == Reading.FRESH,
                            "good again, but it never counts: " + what);
                }
            }
        }
    }

    /**
     * The same on the devices that Phoenix simulates, from each state to each other one, for every
     * kind of sensor. Phoenix cannot simulate an unplugged CANdi, so its motor never reports a fault.
     */
    @Test
    void everySensorCountsAgainAfterEveryKindOfLoss() throws InterruptedException {
        assertTrue(HAL.initialize());
        for (int sensor = 0; sensor < 4; sensor++) { // the motor itself, CANcoder, CANdi 1, CANdi 2
            int canId = 25 + sensor;
            var talonConfig = new TalonFXConfiguration();
            CANcoder cancoder = new CANcoder(canId, new CANBus(""));
            CANdi candi = new CANdi(canId, new CANBus(""));
            if (sensor >= 2) {
                talonConfig.Feedback.FeedbackSensorSource =
                        sensor == 2
                                ? FeedbackSensorSourceValue.FusedCANdiPWM1
                                : FeedbackSensorSourceValue.FusedCANdiPWM2;
            }
            SmartMechanism mechanism =
                    sensor == 0
                            ? mechanism(canId)
                            : mechanismWithEncoder(
                                    canId, sensor == 1 ? cancoder : candi, true, talonConfig);
            MechanismIOYams io = new MechanismIOYams(mechanism);
            TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
            var position =
                    sensor == 0
                            ? talon.getPosition()
                            : sensor == 1 ? cancoder.getPosition() : candi.getPWM1Position();
            var otherInput = candi.getPWM2Position(); // in the same message
            List<StatusSignal<Boolean>> words =
                    List.of(
                            talon.getFault_RemoteSensorDataInvalid(),
                            talon.getStickyFault_RemoteSensorDataInvalid());
            MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
            // 0 good, 1 position silent, 2 word silent, 3 both silent, 4 worth nothing
            int states = sensor == 1 ? 5 : 4;
            for (int a = 0; a < states; a++) {
                for (int b = a + 1; b < states; b++) {
                    for (int state : new int[] {a, b, a}) {
                        double positionHz = state == 1 || state == 3 ? 0.0 : 100.0;
                        double wordHz = state == 2 || state == 3 ? 0.0 : 100.0;
                        SimulatedMotors.setRate(position, positionHz);
                        SimulatedMotors.setRate(otherInput, positionHz);
                        cancoder.getSimState()
                                .setMagnetHealth(
                                        state == 4 ? MagnetHealthValue.Magnet_Red : MagnetHealthValue.Magnet_Green);
                        setRates(words, wordHz);
                        Thread.sleep(sensor == 1 ? 150 : 50);
                        io.updateInputs(inputs); // what was still on its way
                        // The motor vouches for its own position by sending it
                        boolean good = state == 0 || sensor == 0 && state == 2;
                        int counted = 0;
                        for (int i = 0; i < 3; i++) {
                            setRates(words, wordHz);
                            Thread.sleep(40);
                            io.updateInputs(inputs);
                            counted += inputs.positionFresh ? 1 : 0;
                        }
                        String what =
                                "sensor " + sensor + ", between " + a + " and " + b + ", now " + state;
                        if (state == 2 && !good) {
                            // The IO asks for the word again, and one can come before it is silent again
                            assertTrue(counted <= 1, what + ": " + counted);
                        } else {
                            assertEquals(good ? 3 : 0, counted, what);
                        }
                    }
                }
            }
        }
    }

    /** A motor that reboots forgets how often to send its fault. No position is new until it does. */
    @Test
    void aFaultThatStopsArrivingVouchesForNothingAndIsAskedForAgain() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(30, new CANBus(""));
        SmartMechanism mechanism = mechanismWithEncoder(30, encoder, true);
        MechanismIOYams io = new MechanismIOYams(mechanism);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        List<StatusSignal<Boolean>> words =
                List.of(
                        talon.getFault_RemoteSensorDataInvalid(),
                        talon.getStickyFault_RemoteSensorDataInvalid());
        for (int round = 0; round < 2; round++) {
            Thread.sleep(700); // it may ask again
            io.updateInputs(inputs);
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertTrue(inputs.positionFresh, "round " + round);

            setRates(words, 0.0); // Phoenix's simulation sends both in one message
            Thread.sleep(150);
            io.updateInputs(inputs); // what was still on its way; and it asks again
            var position = encoder.getPosition();
            double was = position.getAllTimestamps().getSystemTimestamp().getTime();
            setRates(words, 0.0); // Phoenix's simulation sends both in one message
            Thread.sleep(50);
            io.updateInputs(inputs); // the last of those
            for (int i = 0; i < 3; i++) {
                Thread.sleep(100);
                io.updateInputs(inputs);
                assertFalse(inputs.positionFresh, "round " + round + ", loop " + i);
            }
            double is = position.refresh().getAllTimestamps().getSystemTimestamp().getTime();
            assertTrue(is > was, "the CANcoder still sends its position");

            Thread.sleep(300);
            io.updateInputs(inputs); // asks again
        }
        Thread.sleep(200);
        for (var fault : words) {
            assertTrue(fault.getAppliedUpdateFrequency() >= 50.0);
        }
        io.updateInputs(inputs);
        assertTrue(inputs.positionFresh);
    }

    /**
     * A CANdi has two inputs. The one that is not used must not say how new the position is.
     * Phoenix's simulated CANdi sends both in one message, so which one is timed is checked by name.
     */
    @Test
    void aCANdiIsTimedByTheInputThePositionComesFrom() throws InterruptedException {
        assertTrue(HAL.initialize());
        for (int input : new int[] {1, 2}) {
            int canId = 35 + input;
            CANdi candi = new CANdi(canId, new CANBus(""));
            var talonConfig = new TalonFXConfiguration();
            talonConfig.Feedback.FeedbackSensorSource =
                    input == 1
                            ? FeedbackSensorSourceValue.FusedCANdiPWM1
                            : FeedbackSensorSourceValue.FusedCANdiPWM2;
            SmartMechanism mechanism = mechanismWithEncoder(canId, candi, true, talonConfig);
            var timed = MechanismIOYams.externalPosition(mechanism.getMotorController(), candi);
            assertEquals("PWM" + input + "Position", timed.orElseThrow().getName());

            MechanismIOYams io = new MechanismIOYams(mechanism);
            candi.getSimState().setPwm1Connected(true);
            candi.getSimState().setPwm2Connected(true);
            candi.getSimState().setPwm1Position(0.25);
            candi.getSimState().setPwm2Position(0.125);
            Thread.sleep(200);
            MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
            io.updateInputs(inputs);
            for (int i = 0; i < 3; i++) {
                Thread.sleep(100);
                io.updateInputs(inputs);
                assertTrue(inputs.positionFresh, "input " + input + ", loop " + i);
                assertEquals(input == 1 ? 0.25 : 0.125, inputs.positionRotations, 0.005);
            }

            SimulatedMotors.setRate(candi.getPWM1Position(), 0.0);
            SimulatedMotors.setRate(candi.getPWM2Position(), 0.0);
            Thread.sleep(200);
            io.updateInputs(inputs); // what was still on its way
            for (int i = 0; i < 3; i++) {
                Thread.sleep(100);
                io.updateInputs(inputs);
                assertFalse(inputs.positionFresh, "input " + input + ", loop " + i);
                assertTrue(inputs.positionTimed, "so the no-position alert can come on");
            }
        }
    }

    /** An encoder nobody can time must not borrow the motor's time. */
    @Test
    void anEncoderWithoutAKnownInputIsNotTimed() {
        assertTrue(HAL.initialize());
        SmartMechanism plain = mechanism(38);
        CANdi candi = new CANdi(38, new CANBus(""));
        assertTrue(
                MechanismIOYams.externalPosition(plain.getMotorController(), candi).isEmpty(),
                "no input is chosen");
        assertTrue(
                MechanismIOYams.externalPosition(plain.getMotorController(), new Object()).isEmpty());
        assertTrue(Double.isNaN(MechanismIOYams.timeOf(Optional.empty())), "so it is never new");
    }

    /** A CANcoder that is there but not used for the position says nothing about how new that is. */
    @Test
    void aCANcoderThatYamsDoesNotReadDoesNotTimeThePosition() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(32, new CANBus(""));
        MechanismIOYams io = new MechanismIOYams(mechanismWithEncoder(32, encoder, false));
        SimulatedMotors.setRate(encoder.getPosition(), 0.0);
        Thread.sleep(200);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        for (int i = 0; i < 3; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertTrue(inputs.positionFresh, "loop " + i);
        }
    }

    /** The simulated TalonFX always answers, so what counts as a yes is checked by itself. */
    @Test
    void onlyAnAnswerWithoutAnErrorMeansTheTalonFXTookTheReset() {
        assertTrue(MechanismIOYams.tookIt(StatusCode.OK));
        for (StatusCode bad :
                new StatusCode[] {StatusCode.RxTimeout, StatusCode.TxFailed, StatusCode.StatusCodeNotInitialized}) {
            assertFalse(MechanismIOYams.tookIt(bad), bad.toString());
        }
    }

    /** Nothing is known about it, so it must not look unplugged or rebooted, or it could never move. */
    @Test
    void aMotorThatIsNotATalonFXCountsAsConnected() throws InterruptedException {
        MechanismIOYams io = new MechanismIOYams(mechanism(53, new Object()));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (int i = 0; i < 3; i++) {
            io.updateInputs(inputs);
            assertTrue(inputs.connected);
            assertFalse(inputs.resetOccurred);
            assertFalse(inputs.positionFresh);
            assertFalse(inputs.positionTimed);
            io.resetPosition(3.0); // nobody can say whether it took this
            assertTrue(Double.isNaN(inputs.confirmedResetRotations));
            Thread.sleep(300); // three loops outlast the half second that hides a hiccup
        }
    }

    /** With no suppliers, the connection comes from the TalonFX inside the YAMS mechanism. */
    @Test
    void aTalonFXIsFoundInsideTheMechanism() throws InterruptedException {
        SmartMechanism mechanism = mechanism(52);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        assertTrue(talon.getVersion().waitForUpdate(1.0).getStatus().isOK());
        MechanismIOYams io = new MechanismIOYams(mechanism);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (int i = 0; i < 5; i++) {
            io.updateInputs(inputs);
            assertTrue(inputs.connected);
            assertFalse(inputs.resetOccurred);
            Thread.sleep(20);
        }
    }
}
