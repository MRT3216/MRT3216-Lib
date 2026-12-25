// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.SimulatedMotors;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.system.DCMotor;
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
    void aMotorThatStaysSilentIsDisconnectedAndAShortHiccupIsNot() throws InterruptedException {
        boolean[] answers = {true};
        MechanismIOYams io = new MechanismIOYams(mechanism(51), () -> answers[0], () -> false, r -> true, () -> 0.0);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        assertTrue(inputs.connected);

        answers[0] = false;
        io.updateInputs(inputs);
        assertTrue(inputs.connected, "one missed loop is not an outage");
        Thread.sleep(600);
        io.updateInputs(inputs);
        assertFalse(inputs.connected);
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
        final BenchMechanism mechanism;

        ScriptedTimes(int canId) {
            MechanismIOYams io =
                    new MechanismIOYams(mechanism(canId), () -> true, () -> reset, r -> true, () -> time);
            mechanism = new BenchMechanism("Test/YamsTimes", owner -> io, 0.02);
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

    /** A clock that starts over with the motor must not lock the mechanism for good. */
    @Test
    void aClockThatStartsOverWithARebootCanStillBeHomed() {
        for (int seenSince : new int[] {0, 3}) { // loops between the reboot and homing again
            try (ScriptedTimes motor = new ScriptedTimes(48 + seenSince)) {
                motor.see(100.0, 100.01);
                motor.mechanism.setHome(0.0);
                assertFalse(motor.homesOn(100.02, 100.03, 100.04));
                motor.reset = true;
                assertFalse(motor.homesOn(100.05)); // this loop still shows a time from before
                motor.reset = false;
                assertFalse(motor.homesOn(0.01, 0.02, 0.03, 0.04, 0.05, 0.06), "the reboot ended homing");
                for (int i = 0; i < seenSince; i++) {
                    motor.see(0.07 + 0.01 * i);
                }

                motor.mechanism.setHome(0.0);
                assertFalse(motor.homesOn(0.11, 0.12, 0.13, 0.14));
                assertFalse(motor.homesOn(0.11, 0.12, 0.13, 0.14), "old ones do not count here either");
                assertTrue(motor.homesOn(0.15));

                // Only for the first homing after a reboot: from then on nothing goes back.
                motor.time = 0.09; // an old one is back at the very moment of the reset
                motor.mechanism.setHome(0.0);
                assertFalse(motor.homesOn(0.10, 0.11, 0.12, 0.13, 0.14, 0.15));
            }
        }
    }

    /** With no reboot reported a clock that jumps back proves nothing, so it stays locked. */
    @Test
    void aClockThatStartsOverWithoutARebootDoesNotHome() {
        try (ScriptedTimes motor = new ScriptedTimes(49)) {
            motor.see(100.0);
            motor.mechanism.setHome(0.0);
            assertFalse(motor.homesOn(100.01, 100.02, 100.03, 100.04));
            for (int i = 0; i < 40; i++) {
                assertFalse(motor.homesOn(0.01 * i));
            }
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
