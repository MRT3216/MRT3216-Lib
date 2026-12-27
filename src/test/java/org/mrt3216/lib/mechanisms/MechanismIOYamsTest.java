// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import java.util.function.BooleanSupplier;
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
        MechanismIOYams io = new MechanismIOYams(mechanism(50), () -> true, () -> reset[0], r -> true);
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
        MechanismIOYams io = new MechanismIOYams(mechanism(51), () -> answers[0], () -> false, r -> true);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (boolean answer : new boolean[] {true, false, true, false, false, true}) {
            answers[0] = answer;
            io.updateInputs(inputs);
            assertEquals(answer, inputs.connected);
        }
    }

    /** The goal is where the motor last said it is, and it went silent before it could take the goal. */
    @Test
    void aGoalThatMatchesTheLastPositionOfASilentMotorIsNotReached() throws InterruptedException {
        SmartMechanism yams = mechanism(45);
        TalonFX talon = (TalonFX) yams.getMotorController().getMotorController();
        boolean[] answers = {true};
        MechanismIOYams io = new MechanismIOYams(yams, () -> answers[0], () -> false, r -> true);
        BenchMechanism mechanism = new BenchMechanism("Test/YamsSilent", owner -> io, 0.02);
        DriverStationSim.setEnabled(true); // a disabled mechanism has no goal
        DriverStationSim.notifyNewData();
        try {
            for (boolean saysItIsConnected : new boolean[] {false, true}) { // true: not noticed yet
                mechanism.periodic();
                SimulatedMotors.setRate(talon.getPosition(), 0.0);
                Thread.sleep(200);
                answers[0] = saysItIsConnected;
                Command goTo = mechanism.goToCommand(0.0);
                goTo.initialize();
                for (int i = 0; i < 40; i++) {
                    goTo.execute();
                    mechanism.periodic();
                    assertEquals(0.0, mechanism.getPositionRotations(), 0.02, "it reads the goal");
                    assertFalse(mechanism.atSetpoint(), "loop " + i);
                    assertFalse(goTo.isFinished(), "loop " + i);
                }
                // It answers again, still where it was.
                answers[0] = true;
                SimulatedMotors.setRate(talon.getPosition(), 100.0);
                for (int i = 0; i < 200 && !goTo.isFinished(); i++) {
                    Thread.sleep(20);
                    mechanism.periodic();
                    goTo.execute();
                }
                assertTrue(goTo.isFinished());
                goTo.end(false);
            }
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(mechanism);
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
        }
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
                        mechanism(55, new Object()), // a TalonFX must also send a position first
                        () -> true,
                        () -> reset[0],
                        rotations -> {
                            written[0] = rotations;
                            return takes[0];
                        });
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

    /** Homed before the first loop; the motor said yes, and then it reboots at zero. */
    @Test
    void aRebootBetweenAnEarlyHomingAndTheFirstLoopIsNoticed() {
        for (boolean reboots : new boolean[] {true, false}) {
            boolean[] reset = {true}; // the boot itself, which means nothing
            MechanismIOYams io =
                    new MechanismIOYams(
                            mechanism(41, new Object()),
                            () -> true,
                            () -> {
                                boolean answer = reset[0]; // like the TalonFX: to one call only
                                reset[0] = false;
                                return answer;
                            },
                            r -> true);
            BenchMechanism mechanism = new BenchMechanism("Test/YamsEarly", owner -> io, 0.02);
            try {
                mechanism.setHome(0.0);
                reset[0] = reboots;
                for (int i = 0; i < 5; i++) {
                    mechanism.periodic();
                    assertEquals(reboots, mechanism.positionLost(), "loop " + i);
                }
            } finally {
                CommandScheduler.getInstance().unregisterSubsystem(mechanism);
            }
        }
    }

    /** Reads until the position is recent: on a slow machine one can be late. */
    private static void awaitRecent(BooleanSupplier readAndAsk) throws InterruptedException {
        long end = System.nanoTime() + 10_000_000_000L;
        while (!readAndAsk.getAsBoolean()) {
            assertTrue(System.nanoTime() < end, "never recent");
            Thread.sleep(5);
        }
    }

    private static void awaitRecent(MechanismIOYams io, MotorInputs inputs)
            throws InterruptedException {
        awaitRecent(
                () -> {
                    io.updateInputs(inputs);
                    return inputs.positionRecent;
                });
    }

    /** A TalonFX that no longer sends its position: the last one is still there to read. */
    @Test
    void aTalonFXsPositionIsRecentOnlyWhileItSendsIt() throws InterruptedException {
        SmartMechanism mechanism = mechanism(57);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MechanismIOYams io = new MechanismIOYams(mechanism);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        for (int i = 0; i < 5; i++) {
            Thread.sleep(100);
            awaitRecent(io, inputs);
        }

        SimulatedMotors.setRate(talon.getPosition(), 0.0);
        Thread.sleep(200);
        io.updateInputs(inputs); // what was still on its way
        for (int i = 0; i < 5; i++) {
            Thread.sleep(100);
            io.updateInputs(inputs);
            assertFalse(inputs.positionRecent, "loop " + i);
        }
    }

    /**
     * On a CAN 2.0 bus the rotor's position and speed, which YAMS reads, come 4 times a second.
     * Phoenix's simulation sends them with the others, so YAMS is made to answer with old ones here: a
     * position marked recent must be where the mechanism is now.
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
            awaitRecent(io, inputs);
            assertEquals(rotations, inputs.positionRotations, 0.005, "in mechanism rotations");
            assertEquals(rotations, inputs.velocityRotationsPerSec, 0.005);
        }
    }

    /** Its age is that of what was read, even if a newer one arrives in between. */
    @Test
    void theTimeAndThePositionAreOfOneReading() throws InterruptedException {
        SmartMechanism mechanism = mechanism(33);
        TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
        MechanismIOYams.TalonPosition position = new MechanismIOYams.TalonPosition(talon);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (double rotations : new double[] {0.5, 2.0}) {
            talon.getSimState().setRawRotorPosition(rotations * 10.0);
            Thread.sleep(100);
            assertFalse(position.isRecent(), "not read yet");
            awaitRecent(
                    () -> {
                        position.read(inputs);
                        return position.isRecent();
                    });
            assertEquals(rotations, inputs.positionRotations, 0.005);
        }
    }

    /**
     * The motor takes the home position and then goes silent, as it does while it reboots, and its old
     * position matches. It is not homed, and a goal that waits for that never goes out.
     */
    @Test
    void aMotorThatGoesSilentRightAfterItsYesIsNotHomed() throws InterruptedException {
        SmartMechanism yams = mechanism(18);
        TalonFX talon = (TalonFX) yams.getMotorController().getMotorController();
        MechanismIOYams io = new MechanismIOYams(yams, () -> true, () -> false, r -> true);
        BenchMechanism mechanism = new BenchMechanism("Test/YamsNoAnswer", owner -> io, 0.02);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        try {
            long silentAfter;
            int tries = 0;
            do { // a slow machine can take longer than the 0.1 s that count
                assertTrue(tries++ < 50, "never silent in time");
                SimulatedMotors.setRate(talon.getPosition(), 100.0);
                Thread.sleep(50);
                mechanism.setHome(0.0);
                long yes = System.nanoTime();
                Thread.sleep(30); // some positions still come after the yes
                SimulatedMotors.setRate(talon.getPosition(), 0.0);
                silentAfter = System.nanoTime() - yes;
            } while (silentAfter > 80_000_000L);
            Thread.sleep(150);
            Command goTo = mechanism.goToCommand(1.0);
            goTo.initialize();
            for (int i = 0; i < 40; i++) {
                mechanism.periodic();
                goTo.execute();
                assertEquals(0.0, mechanism.getPositionRotations(), 0.02, "it reads home");
                assertTrue(mechanism.positionLost(), "loop " + i);
                assertFalse(asksForAPosition(talon), "loop " + i);
            }
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(mechanism);
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
        }
    }

    /** Asks a mechanism that must not be homed for 20 loops; it may start to send again in the tenth. */
    private static void assertNotHomed(
            BenchMechanism mechanism, TalonFX talon, boolean sendsAgain) throws InterruptedException {
        Command goTo = mechanism.goToCommand(1.0);
        goTo.initialize();
        for (int i = 0; i < 20; i++) {
            if (sendsAgain && i == 10) {
                SimulatedMotors.setRate(talon.getPosition(), 100.0);
            }
            mechanism.periodic();
            goTo.execute();
            assertEquals(0.0, mechanism.getPositionRotations(), 0.02, "it reads home");
            assertTrue(mechanism.positionLost(), "loop " + i);
            assertFalse(asksForAPosition(talon), "loop " + i);
            Thread.sleep(20);
        }
    }

    /**
     * Right after its yes it is quiet for 0.2 s, as in a reboot, and comes back reading home. The reboot
     * is not reported yet, but the yes no longer counts.
     */
    @Test
    void aRebootThatComesBackAtHomeAndIsReportedLateIsNotHomed() throws InterruptedException {
        homingThatFails(
                (mechanism, talon) -> {
                    SimulatedMotors.setRate(talon.getPosition(), 0.0);
                    assertNotHomed(mechanism, talon, true);
                });
    }

    /** Its last position came late enough after the yes, but is an old one when the loop reads it. */
    @Test
    void anOldPositionDoesNotHome() throws InterruptedException {
        homingThatFails(
                (mechanism, talon) -> {
                    Thread.sleep(180);
                    SimulatedMotors.setRate(talon.getPosition(), 0.0);
                    Thread.sleep(90);
                    assertNotHomed(mechanism, talon, false);
                });
    }

    private interface AfterTheYes {
        void run(BenchMechanism mechanism, TalonFX talon) throws InterruptedException;
    }

    private static void homingThatFails(AfterTheYes then) throws InterruptedException {
        SmartMechanism yams = mechanism(18);
        TalonFX talon = (TalonFX) yams.getMotorController().getMotorController();
        MechanismIOYams io = new MechanismIOYams(yams, () -> true, () -> false, r -> true);
        BenchMechanism mechanism = new BenchMechanism("Test/YamsGap", owner -> io, 0.02);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        try {
            SimulatedMotors.setRate(talon.getPosition(), 100.0);
            Thread.sleep(100);
            mechanism.setHome(0.0);
            then.run(mechanism, talon);
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(mechanism);
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
        }
    }

    /** One position is enough, but not one from right after the yes. */
    @Test
    void aTalonFXConfirmsAHomePositionATenthOfASecondLater() throws InterruptedException {
        MechanismIOYams io = new MechanismIOYams(mechanism(47));
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        for (double home : new double[] {3.0, 3.0, -1.5}) {
            long start = System.nanoTime();
            io.resetPosition(home);
            io.updateInputs(inputs);
            while (Double.isNaN(inputs.confirmedResetRotations)) {
                assertTrue(System.nanoTime() - start < 10_000_000_000L, "never confirmed");
                Thread.sleep(5);
                io.updateInputs(inputs);
            }
            assertTrue(System.nanoTime() - start > 95_000_000L, "too soon");
            assertEquals(home, inputs.confirmedResetRotations);
            assertEquals(home, inputs.positionRotations, 0.02);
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

    /** A CANcoder that is there but not used for the position says nothing about how new that is. */
    @Test
    void aCANcoderThatYamsDoesNotReadDoesNotAgeThePosition() throws InterruptedException {
        assertTrue(HAL.initialize());
        CANcoder encoder = new CANcoder(32, new CANBus(""));
        MechanismIOYams io = new MechanismIOYams(mechanismWithEncoder(32, encoder, false));
        SimulatedMotors.setRate(encoder.getPosition(), 0.0);
        Thread.sleep(200);
        MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
        io.updateInputs(inputs);
        for (int i = 0; i < 3; i++) {
            Thread.sleep(100);
            awaitRecent(io, inputs);
            assertFalse(inputs.externalEncoder);
        }
    }

    /**
     * An encoder outside the motor: no move to a position, no home position, and no reading that counts
     * as recent. The motor must not even hear of it, so a mechanism that asks anyway stays where it is.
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
                String what = "kind " + kind + ", suppliers " + supplied;
                SmartMechanism mechanism = mechanisms[kind];
                TalonFX talon = (TalonFX) mechanism.getMotorController().getMotorController();
                int[] writes = {0};
                MechanismIOYams io =
                        supplied
                                ? new MechanismIOYams(
                                        mechanism,
                                        () -> true,
                                        () -> false,
                                        r -> ++writes[0] > 0)
                                : new MechanismIOYams(mechanism);
                MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
                io.setVoltage(2.0);
                assertTrue(talon.getAppliedControl() instanceof VoltageOut, what);
                io.setPosition(3.0);
                assertFalse(asksForAPosition(talon), what);
                assertFalse(talon.getAppliedControl() instanceof VoltageOut, "stopped, " + what);
                double before = talon.getPosition().waitForUpdate(1.0).getValueAsDouble();
                io.resetPosition(before + 5.0);
                assertEquals(0.25, before, 0.005, what);
                assertEquals(0, writes[0], what);
                for (int i = 0; i < 4; i++) {
                    Thread.sleep(50);
                    io.updateInputs(inputs);
                    assertTrue(inputs.externalEncoder, what);
                    assertFalse(inputs.positionRecent, what);
                    assertTrue(Double.isNaN(inputs.confirmedResetRotations), what);
                    assertEquals(before, inputs.positionRotations, 0.05, what);
                }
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
        io.setPosition(3.0);
        assertTrue(asksForAPosition(talon), talon.getAppliedControl().getName());
        io.resetPosition(5.0);
        Thread.sleep(200);
        io.updateInputs(inputs);
        assertFalse(inputs.externalEncoder);
        assertEquals(5.0, inputs.confirmedResetRotations);
        assertEquals(5.0, inputs.positionRotations, 0.05);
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
            assertTrue(inputs.positionRecent, "or it could never arrive");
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
