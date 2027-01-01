// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.SimulatedMotors.await;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import java.util.Arrays;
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

    private static TalonFXWrapper wrappingMotor(int canId, boolean continuous) {
        assertTrue(HAL.initialize());
        var config =
                new SmartMotorControllerConfig(new SubsystemBase() {})
                        .withGearing(10.0)
                        .withClosedLoopController(20.0, 0.0, 0.0);
        if (continuous) {
            config.withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5));
        } else {
            config.withWrapping(Rotations.of(-0.5), Rotations.of(0.5));
        }
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(canId, new CANBus("")));
        return new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config);
    }

    @Test
    void aMechanismThatWrapsSaysSo() {
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        new MechanismIOYams(new BareMechanism(wrappingMotor(37, true))).updateInputs(inputs);
        assertTrue(inputs.continuousWrap);
        new MechanismIOYams(new BareMechanism(wrappingMotor(14, false))).updateInputs(inputs);
        assertFalse(inputs.continuousWrap, "a range alone does not make it go the short way");
        inputs.continuousWrap = true;
        new MechanismIOYams(mechanism(36)).updateInputs(inputs);
        assertFalse(inputs.continuousWrap);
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
            // Homing gives up after half a second; then home again, as a driver would.
            await(
                    "homing to be confirmed",
                    () -> {
                        mechanism.setHome(3.0);
                        for (int i = 0; i < BenchMechanism.HOME_CONFIRM_LOOPS && mechanism.positionLost(); i++) {
                            pause(20);
                            mechanism.periodic();
                        }
                        return !mechanism.positionLost();
                    });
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
            awaitNewPosition(io, inputs);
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
            await("the motor to say " + rotations, () -> says(talon, rotations, rotations));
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
        await("the first position", () -> near(0.5, talon.getPosition().getValueAsDouble()));
        position.time();
        talon.getSimState().setRawRotorPosition(20.0);
        await("a newer position", () -> near(2.0, talon.getPosition().getValueAsDouble()));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        position.read(inputs);
        assertEquals(0.5, inputs.positionRotations, 0.005);
        position.time();
        position.read(inputs);
        assertEquals(2.0, inputs.positionRotations, 0.005);
    }

    @Test
    void aMotorReadingFromBeforeAResetIsNotNewAfterIt() throws InterruptedException {
        SmartMechanism mechanism = mechanism(18);
        MechanismIOYams io = new MechanismIOYams(mechanism);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (int i = 0; i < 3; i++) {
            awaitNewPosition(io, inputs);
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

    /** A reading that lands between the time and the value is logged now. It is not new once more. */
    @Test
    void aSuppliedTimeThatMovesOnInBetweenCountsOnce() {
        double[] time = {1.0};
        double[] step = {0.0};
        assertTrue(HAL.initialize());
        var config = new SmartMotorControllerConfig(new SubsystemBase() {}).withGearing(10.0);
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(59, new CANBus("")));
        // The position is the time it is read at, so the log says which reading it holds.
        SmartMechanism mechanism =
                new BareMechanism(
                        new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config) {
                            @Override
                            public Angle getMechanismPosition() {
                                Angle value = Rotations.of(time[0]);
                                time[0] += step[0];
                                return value;
                            }
                        });
        MechanismIOYams io =
                new MechanismIOYams(mechanism, () -> true, () -> false, r -> true, () -> time[0]);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        time[0] = 2.0;
        step[0] = 1.0;
        io.updateInputs(inputs);
        assertTrue(inputs.positionFresh);
        // Read at 2, which moved on to 3: read again there, and no third time.
        assertEquals(3.0, inputs.positionRotations, 1e-9, "the second reading");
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

    private static SmartMechanism withPhoenixConfig(int canId, TalonFXConfiguration talonConfig) {
        var config =
                new SmartMotorControllerConfig(new SubsystemBase() {})
                        .withGearing(10.0)
                        .withVendorConfig(talonConfig);
        TalonFX motor = SimulatedMotors.awaitAnswer(new TalonFX(canId, new CANBus("")));
        return new BareMechanism(new TalonFXWrapper(motor, DCMotor.getKrakenX60(1), config));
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
                await(
                        "the motor to turn, " + what,
                        () ->
                                says(talon, 5.0 / gearing, 12.0 / gearing)
                                        && near(5.0, talon.getRotorPosition().getValueAsDouble())
                                        && near(12.0, talon.getRotorVelocity().getValueAsDouble()));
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
            awaitNewPosition(io, inputs);
            assertFalse(inputs.externalEncoder);
        }
    }

    /**
     * An encoder outside the motor: no move to a position, no home position, and no reading that counts
     * as new. The motor must not even hear of it, so a mechanism that asks anyway stays where it is.
     */
    @Test
    void aMotorWithAnEncoderOutsideItRefusesPositions() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANBus bus = new CANBus("");
        CANcoder cancoder = new CANcoder(34, bus);
        CANdi candi = new CANdi(36, bus);
        SmartMechanism[] mechanisms = {
            mechanismWithEncoder(34, cancoder, true),
            mechanismWithEncoder(36, candi, true, feedbackFrom(FeedbackSensorSourceValue.FusedCANdiPWM1))
        };
        cancoder.getSimState().setRawPosition(0.25);
        candi.getSimState().setPwm1Connected(true);
        candi.getSimState().setPwm1Position(0.25);
        Thread.sleep(200);
        for (int kind = 0; kind < mechanisms.length; kind++) {
            for (boolean supplied : new boolean[] {false, true}) {
                String what = "kind " + kind + ", times supplied " + supplied;
                SmartMechanism mechanism = mechanisms[kind];
                TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
                int[] writes = {0};
                MechanismIOYams io =
                        supplied
                                ? new MechanismIOYams(
                                        mechanism,
                                        () -> true,
                                        () -> false,
                                        r -> ++writes[0] > 0,
                                        () -> Double.NaN)
                                : new MechanismIOYams(mechanism);
                MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
                await(
                        "the voltage to be sent, " + what,
                        () -> {
                            io.setVoltage(2.0);
                            return talon.getAppliedControl() instanceof VoltageOut;
                        });
                await(
                        "the motor to be stopped, " + what,
                        () -> {
                            io.setPosition(3.0);
                            assertFalse(asksForAPosition(talon), what);
                            return !(talon.getAppliedControl() instanceof VoltageOut);
                        });
                var refused = talon.getAppliedControl();
                assertTrue(
                        refused instanceof DutyCycleOut stop && stop.Output == 0.0,
                        "asks for no output, not " + refused.getName() + " " + refused.getControlInfo() + ", " + what);
                // The encoder is the sensor the motor really has.
                var applied = new FeedbackConfigs();
                SimulatedMotors.readBack(() -> talon.getConfigurator().refresh(applied));
                assertEquals(
                        kind == 0
                                ? FeedbackSensorSourceValue.FusedCANcoder
                                : FeedbackSensorSourceValue.FusedCANdiPWM1,
                        applied.FeedbackSensorSource,
                        what);
                // Speed control needs no position to be right, so it is not refused.
                await(
                        "a speed to be asked for, " + what,
                        () -> {
                            io.setVelocity(2.0);
                            return talon.getAppliedControl().getName().contains("Velocity");
                        });
                await(
                        "the encoder's position, " + what,
                        () -> near(0.25, talon.getPosition().getValueAsDouble()));
                double before = talon.getPosition().getValueAsDouble();
                io.resetPosition(before + 5.0);
                assertEquals(0.25, before, 0.005, what);
                assertEquals(0, writes[0], what);
                double atRest = before;
                await(
                        "readings with the encoder heard throughout, " + what,
                        () -> {
                            SimulatedMotors.write(talon::clearStickyFault_RemoteSensorDataInvalid);
                            boolean stayed = true;
                            for (int i = 0; i < 4; i++) {
                                pause(50);
                                io.updateInputs(inputs);
                                assertTrue(inputs.externalEncoder, what);
                                assertFalse(inputs.positionFresh, what);
                                assertTrue(inputs.positionTimed, "or an old one would do, " + what);
                                assertTrue(Double.isNaN(inputs.confirmedResetRotations), what);
                                stayed &= Math.abs(inputs.positionRotations - atRest) <= 0.05;
                            }
                            if (!stayed) {
                                // A busy machine can make the encoder's messages late. The TalonFX then
                                // shows its rotor for a moment and records that: read again, only then.
                                var lost = talon.getStickyFault_RemoteSensorDataInvalid().waitForUpdate(1.0);
                                assertTrue(
                                        !lost.getStatus().isOK() || lost.getValue(),
                                        "moved, with the encoder heard all along, " + what);
                            }
                            return stayed;
                        });
            }
        }
    }

    /** An encoder set in Phoenix's configuration only: YAMS puts the motor back on its own sensor. */
    @Test
    void anEncoderThatYamsDoesNotKnowIsNotUsed() {
        assertTrue(HAL.initialize());
        SmartMechanism mechanism =
                withPhoenixConfig(37, feedbackFrom(FeedbackSensorSourceValue.RemoteCANcoder));
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        var applied = new FeedbackConfigs();
        SimulatedMotors.readBack(() -> talon.getConfigurator().refresh(applied));
        assertEquals(FeedbackSensorSourceValue.RotorSensor, applied.FeedbackSensorSource);
        assertFalse(MechanismIOYams.usesExternalEncoder(mechanism.getMotorController()));
    }

    /** The motor's own sensor: nothing is refused. */
    @Test
    void aMotorOnItsOwnSensorTakesPositions() throws InterruptedException {
        SmartMechanism mechanism = mechanism(38);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MechanismIOYams io = new MechanismIOYams(mechanism);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        await(
                "a position to be asked for",
                () -> {
                    io.setPosition(3.0);
                    return asksForAPosition(talon);
                });
        await(
                "the motor to take the home position",
                () -> {
                    io.resetPosition(5.0);
                    io.updateInputs(inputs);
                    return inputs.confirmedResetRotations == 5.0;
                });
        await(
                "the home position to be read",
                () -> {
                    io.updateInputs(inputs);
                    return Math.abs(inputs.positionRotations - 5.0) < 0.05;
                });
        assertFalse(inputs.externalEncoder);
        assertEquals(5.0, inputs.confirmedResetRotations);
        assertEquals(5.0, inputs.positionRotations, 0.05);
    }

    private static boolean near(double expected, double actual) {
        return Math.abs(actual - expected) < 0.005;
    }

    /** Whether the TalonFX's newest position and speed, as it sends them, are these. */
    private static boolean says(TalonFX talon, double rotations, double rotationsPerSec) {
        return near(rotations, talon.getPosition().getValueAsDouble())
                && near(rotationsPerSec, talon.getVelocity().getValueAsDouble());
    }

    /** Loops until one reads a position that is new; fails if none does. */
    private static void awaitNewPosition(MechanismIOYams io, MotorInputsAutoLogged inputs)
            throws InterruptedException {
        await(
                "a new position",
                () -> {
                    io.updateInputs(inputs);
                    return inputs.positionFresh;
                });
    }

    private static void pause(long millis) {
        try {
            Thread.sleep(millis);
        } catch (InterruptedException e) {
            throw new AssertionError("interrupted", e);
        }
    }

    private static boolean asksForAPosition(TalonFX talon) {
        String name = talon.getAppliedControl().getName();
        return name.contains("Position") || name.contains("MotionMagic");
    }

    private static TalonFXConfiguration feedbackFrom(FeedbackSensorSourceValue source) {
        var config = new TalonFXConfiguration();
        config.Feedback.FeedbackSensorSource = source;
        return config;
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
