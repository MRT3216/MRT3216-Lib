// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.Arrays;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.SteerFallback.Action;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** When a wheel is given up, when its motor changes encoder, and above all when neither happens. */
class SteerFallbackTest {
    private static final double LOOP = 0.02;
    private static final double OFFSET = 0.3; // angle minus the motor's own encoder

    private SteerFallback fallback = new SteerFallback();
    private double now = 100.0;

    // A healthy module at rest, on target, on an enabled robot
    private boolean answering = true;
    private boolean checks = true; // its own encoder and its fault are heard
    private boolean reset = false;
    private boolean fault = false;
    private boolean encoder = true;
    private boolean magnetBad = false;
    private double angle = 0.4;
    private double encoderSays = Double.NaN; // NaN: the real angle
    private double messageTime = Double.NaN; // NaN: a new message each loop
    private double position = 0.4;
    private double velocity = 0.0;
    private double volts = 1.0;
    private double target = 0.4;
    private boolean disabled = false;
    private boolean brownedOut = false;

    private Action loop() {
        now += LOOP;
        return fallback.update(
                now,
                new SteerFallback.Reading(
                        answering,
                        checks,
                        reset,
                        fault,
                        encoder,
                        magnetBad,
                        Double.isNaN(encoderSays) ? angle : encoderSays,
                        position,
                        Double.isNaN(messageTime) ? now : messageTime,
                        angle - OFFSET,
                        velocity,
                        volts,
                        target,
                        disabled,
                        brownedOut));
    }

    /** Runs for so long; nothing may be asked for. */
    private void quiet(double seconds) {
        for (int i = 0; i < Math.round(seconds / LOOP); i++) {
            assertEquals(Action.NONE, loop(), "at loop " + i);
        }
    }

    private double secondsUntil(Action wanted) {
        double start = now;
        while (now - start < 5.0) {
            Action action = loop();
            if (action != Action.NONE) {
                assertEquals(wanted, action);
                return now - start;
            }
        }
        return Double.POSITIVE_INFINITY;
    }

    /** What the simulated motor does without its CANcoder. */
    private void cancoderDies() {
        encoder = false;
        fault = true;
        position = 0.0;
        volts = 0.0;
    }

    private void onMotorEncoder() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, now);
        fault = false;
        position = angle - OFFSET;
        volts = 1.0;
        quiet(0.06);
        assertTrue(fallback.isOnMotorEncoder());
    }

    /** At start-up samples can wait from before this first look, when the motor's angle was made up. */
    @Test
    void theSamplesFromBeforeTheFirstLookAreNotUsed() {
        loop();
        assertFalse(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
        loop();
        assertTrue(fallback.isOdometryTrusted());
    }

    /** Near angle 0 the made-up 0 looks right, but the motor and the silent CANcoder both say it. */
    @Test
    void aCancoderThatIsSaidToBeDeadNearZeroStartsTheChangeToo() {
        angle = position = target = 0.04;
        quiet(0.5);
        cancoderDies();
        assertEquals(0.52, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.mayAskToSteer());
        assertFalse(fallback.isOdometryTrusted());
    }

    /** The half second is one of silence: an old fault and one missed reading do not start a change. */
    @Test
    void anOldFaultAndAShortSilenceStartNoChange() {
        quiet(0.5);
        fault = true;
        quiet(1.0);
        encoder = false;
        quiet(0.4);
        encoder = true;
        quiet(LOOP);
        encoder = false;
        quiet(0.4);
        assertFalse(fallback.isSteeringLost());
    }

    /** On its own encoder the angle stays right, but a motor that does not turn its wheel must not drive it. */
    @Test
    void onItsOwnEncoderAMotorThatDoesNothingFreesItsWheelUntilItSteers() {
        onMotorEncoder();
        quiet(0.5);
        target = angle + 1.0 / 6.0;
        volts = 0.0;
        quiet(0.08);
        assertFalse(fallback.isSteeringLost(), "it gets a moment to start");
        quiet(0.06);
        for (int i = 0; i < 100; i++) {
            assertTrue(fallback.isSteeringLost());
            assertTrue(fallback.mayAskToSteer(), "else it could never show that it works again");
            assertTrue(fallback.isOdometryTrusted(), "its angle and distance are right");
            loop();
        }
        volts = 3.0;
        loop();
        assertFalse(fallback.isSteeringLost());
        volts = 0.0;
        quiet(0.2);
        assertTrue(fallback.isSteeringLost());
        target = angle + 2.0; // where it points already
        loop();
        assertFalse(fallback.isSteeringLost());

        // Not heard, so told nothing: that is no sign that it cannot steer
        target = angle + 1.0 / 6.0;
        quiet(0.04);
        answering = false;
        quiet(1.0);
        answering = true;
        quiet(0.3);
        assertFalse(fallback.isSteeringLost());
    }

    /** During the change the motor is told nothing: after it, it gets a moment to start as well. */
    @Test
    void rightAfterTheChangeTheMotorGetsAMomentToStart() {
        quiet(0.5);
        target = angle + 1.0 / 6.0;
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, now);
        position = angle - OFFSET;
        quiet(0.06);
        assertTrue(fallback.isOnMotorEncoder());
        quiet(0.08);
        assertFalse(fallback.isSteeringLost());
    }

    @Test
    void theMotorChangesEncoderHalfASecondAfterTheCancoderDied() {
        quiet(0.5);
        assertFalse(fallback.isSteeringLost());
        assertTrue(fallback.isOdometryTrusted());
        cancoderDies();
        loop();
        assertTrue(fallback.isSteeringLost(), "at once");
        assertFalse(fallback.isOdometryTrusted());
        assertFalse(fallback.isChanging());
        assertEquals(0.5, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
        assertTrue(fallback.isChanging());
        assertEquals(angle, fallback.angleFrom(angle - OFFSET), 1e-9);

        fault = false;
        for (int i = 0; i < 5; i++) {
            angle += 0.04; // pushed meanwhile: its own encoder counts that
            quiet(LOOP);
        }
        assertTrue(fallback.isSteeringLost());
        assertEquals(0.0, fallback.motorShift());
        fallback.finished(now, true, now);
        loop();
        assertTrue(fallback.isChanging(), "until the motor reports its own encoder's angle");
        position = angle - OFFSET;
        quiet(0.04);
        assertTrue(fallback.isChanging(), "two messages can fit by chance");
        loop();
        assertTrue(fallback.isOnMotorEncoder());
        assertEquals(angle, position + fallback.motorShift(), 1e-9);
        assertFalse(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted(), "a sample of the loop before can still wait");
        loop();
        assertTrue(fallback.isOdometryTrusted());
    }

    /**
     * What a real motor on FusedCANcoder may do: say it lost the CANcoder, and steer on. It keeps its wheel
     * for a short dropout. After half a second it changes encoder, like any other.
     */
    @Test
    void aMotorThatSteersOnKeepsItsWheelUntilTheChange() {
        quiet(0.5);
        fault = true;
        encoder = false;
        for (int i = 0; i < 23; i++) {
            angle += 0.03; // 1.5 rotations per second
            position = angle;
            velocity = 1.5;
            target = angle + 0.1;
            volts = 3.0;
            assertEquals(Action.NONE, loop());
            assertFalse(fallback.isSteeringLost());
            assertTrue(fallback.isOdometryTrusted());
        }
        assertEquals(0.06, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
        assertTrue(fallback.isSteeringLost());
    }

    /** Near angle 0 the made-up 0 looks right: only the motor that does nothing gives it away. */
    @Test
    void aWheelNearZeroIsGivenUpOnceItShouldTurn() {
        angle = position = target = 0.01;
        quiet(0.5);
        cancoderDies();
        quiet(0.2);
        assertFalse(fallback.isSteeringLost(), "it points where it should");
        target = 0.2;
        loop();
        assertFalse(fallback.isSteeringLost(), "the motor gets a moment to start");
        quiet(0.12);
        assertTrue(fallback.isSteeringLost(), "before the half second is over");
    }

    @Test
    void oneQuietLoopOffTargetIsNotADeadMotor() {
        quiet(0.5);
        fault = true;
        encoder = false;
        for (int i = 0; i < 24; i++) {
            target = i % 4 == 0 ? 0.7 : 0.4;
            volts = i % 4 == 0 ? 0.0 : 5.0;
            assertEquals(Action.NONE, loop());
            assertFalse(fallback.isSteeringLost());
        }
    }

    /** A disabled motor applies nothing, wherever its target is. */
    @Test
    void aDisabledMotorThatDoesNothingIsNotGivenUp() {
        quiet(0.5);
        disabled = true;
        fault = true;
        encoder = false;
        volts = 0.0;
        target = 0.7;
        quiet(0.48);
        assertFalse(fallback.isSteeringLost());
    }

    @Test
    void aMotorWithoutATargetIsNotGivenUp() {
        quiet(0.5);
        fault = true;
        encoder = false;
        volts = 0.0;
        target = Double.NaN;
        quiet(0.48);
        assertFalse(fallback.isSteeringLost());
    }

    @Test
    void theAngleMayLeaveTheMotorEncoderWithoutAFault() {
        quiet(0.5);
        position = 0.0;
        loop();
        assertTrue(fallback.isSteeringLost(), "nobody knows yet which of the two is right");
        assertFalse(fallback.isOdometryTrusted());
        quiet(5.0);
        assertTrue(fallback.isSteeringLost(), "the CANcoder says something else, however long it lasts");
        assertFalse(fallback.isOdometryTrusted());
        assertEquals(angle, fallback.angleFrom(angle - OFFSET), 1e-9, "the real one is not forgotten");
        // Now the CANcoder says the same as the motor, so after a while that is the right one
        encoderSays = 2.0; // whole turns do not matter
        quiet(0.2);
        assertTrue(fallback.isSteeringLost());
        quiet(0.1);
        assertFalse(fallback.isSteeringLost());
        assertTrue(fallback.isOdometryTrusted());
        assertEquals(0.0, fallback.angleFrom(angle - OFFSET), 1e-9);
    }

    @Test
    void twoShortGlitchesDoNotAddUpToANewAngle() {
        quiet(0.5);
        encoderSays = position = 0.0; // both, or it would teach nothing anyway
        quiet(0.1);
        encoderSays = position = angle;
        quiet(0.4);
        encoderSays = position = 0.0; // both, or it would teach nothing anyway
        quiet(0.04);
        assertFalse(fallback.isOdometryTrusted());
        assertEquals(angle, fallback.angleFrom(angle - OFFSET), 1e-9);
    }

    /** The angle jumps a few loops before the fault arrives. The real one must not be forgotten. */
    @Test
    void aLateFaultDoesNotSpoilTheAngle() {
        for (double truth : new double[] {0.4, 0.04}) {
            SteerFallback each = new SteerFallback();
            Runnable step =
                    () -> {
                        now += LOOP;
                        each.update(
                                now,
                                new SteerFallback.Reading(
                                        true, true, false, fault, encoder, false, truth, position, now,
                                        truth - OFFSET,
                                        0.0, 1.0, truth, false, false));
                    };
            fault = false;
            position = truth;
            for (int i = 0; i < 30; i++) {
                step.run();
            }
            position = 0.0;
            for (int i = 0; i < 100; i++) {
                step.run();
                // 0.04 is close enough to the made-up 0 to steer by
                assertEquals(truth > SteerFallback.TOLERANCE, each.isSteeringLost(), "loop " + i);
            }
            fault = true;
            step.run();
            assertEquals(truth, each.angleFrom(truth - OFFSET), 0.003, "from " + truth);
        }
    }

    /** At speed the two readings are not of the same moment. */
    @Test
    void fastSteeringIsNoLostAngleAndTeachesNothing() {
        quiet(0.5);
        for (int i = 0; i < 100; i++) {
            velocity = 5.0;
            angle += velocity * LOOP;
            position = angle - 0.2; // 40 ms behind
            loop();
            assertTrue(fallback.isOdometryTrusted());
        }
        assertEquals(angle, fallback.angleFrom(angle - OFFSET), 1e-9);
        position = angle - 0.3;
        loop();
        assertFalse(fallback.isOdometryTrusted());
    }

    @Test
    void theFirstAngleIsNotTakenWhileSteeringFast() {
        velocity = 5.0;
        quiet(1.0);
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
        velocity = 0.0;
        quiet(0.2);
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)), "nor at once");
        quiet(0.1);
        assertEquals(angle, fallback.angleFrom(angle - OFFSET), 1e-9);
    }

    @Test
    void aFirstAngleThatStillMovesIsNotTaken() {
        for (int i = 0; i < 50; i++) {
            encoderSays = position = i * 0.015;
            loop();
        }
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
    }

    @Test
    void gearPlayIsFollowedSlowly() {
        quiet(0.5);
        encoderSays = position = angle + 0.02;
        loop();
        assertEquals(angle, fallback.angleFrom(angle - OFFSET), 0.001, "one reading hardly counts");
        quiet(5.0);
        assertEquals(position, fallback.angleFrom(angle - OFFSET), 0.001);
    }

    @Test
    void aShortDropoutHeals() {
        quiet(0.5);
        cancoderDies();
        quiet(0.4);
        assertTrue(fallback.isSteeringLost());
        encoder = true;
        fault = false;
        volts = 1.0;
        loop();
        assertTrue(fallback.isSteeringLost(), "its angle is not back yet");
        position = angle;
        quiet(0.04);
        assertFalse(fallback.isSteeringLost());
        assertTrue(fallback.isOdometryTrusted());

        // A second one starts its half second anew
        cancoderDies();
        assertEquals(0.52, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
    }

    @Test
    void aWheelStaysGivenUpWhileItIdlesNearItsTarget() {
        quiet(0.5);
        angle = position = 0.01;
        quiet(0.5);
        cancoderDies();
        target = 0.2;
        quiet(0.2);
        assertTrue(fallback.isSteeringLost());
        target = 0.01;
        loop();
        assertTrue(fallback.isSteeringLost());
    }

    @Test
    void aGoodCancoderNeverStartsAChange() {
        quiet(0.5);
        cancoderDies();
        encoder = true;
        quiet(2.0);
        assertTrue(fallback.isSteeringLost());
        magnetBad = true;
        assertEquals(LOOP, secondsUntil(Action.USE_MOTOR_ENCODER), 1e-6);
    }

    /** Nobody knows the angle, so the wheel stays free until the CANcoder is back. */
    @Test
    void aCancoderDeadFromTheStartLeavesTheWheelFree() {
        cancoderDies();
        quiet(3.0);
        assertTrue(fallback.isSteeringLost());
        encoder = true;
        fault = false;
        position = angle;
        quiet(0.1);
        assertFalse(fallback.isSteeringLost());
    }

    /** The motor may not hear a CANcoder that answers others: it must show that it steers. */
    @Test
    void aFaultFromTheStartWithACancoderThatAnswersCountsToo() {
        fault = true;
        volts = 0.0;
        quiet(1.0);
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
        volts = 1.0;
        loop();
        assertFalse(fallback.isSteeringLost(), "it steers, and the CANcoder says the same angle");
        position = 0.0;
        loop();
        assertTrue(fallback.isSteeringLost(), "now it does not");
        assertFalse(fallback.mayAskToSteer(), "it would steer by a wrong angle");
        position = angle;
        volts = 0.0;
        loop();
        assertTrue(fallback.isSteeringLost());
        fault = false;
        loop();
        assertFalse(fallback.isSteeringLost());
    }

    /** The wheel is pushed around while its motor changes: the two readings are not of one moment. */
    @Test
    void aWheelThatTurnsDuringTheChangeIsStillConfirmed() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, now);
        velocity = 5.0;
        position = angle - OFFSET - 0.15; // 30 ms behind
        quiet(0.06);
        assertTrue(fallback.isOnMotorEncoder());
    }

    /** SyncCANcoder raises no fault. */
    @Test
    void aCancoderDeadFromTheStartWithoutAFaultCountsToo() {
        encoder = false;
        loop();
        assertTrue(fallback.isSteeringLost());
        encoder = true;
        loop();
        assertFalse(fallback.isSteeringLost(), "one missed message heals at once");
        encoder = false;
        quiet(1.0);
        assertTrue(fallback.isSteeringLost());
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)), "its angle is not learned either");
    }

    @Test
    void aBadMagnetTeachesNoAngle() {
        magnetBad = true;
        quiet(1.0);
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
    }

    @Test
    void aChangeThatFailsLeavesTheWheelFree() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, false, now);
        fault = false;
        position = angle;
        quiet(2.0);
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
        assertFalse(fallback.isChanging());
        assertEquals(0.0, fallback.motorShift());
    }

    @Test
    void anAngleThatNeverArrivesLeavesTheWheelFree() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, now);
        quiet(0.9);
        assertTrue(fallback.isChanging());
        quiet(0.2);
        assertFalse(fallback.isChanging());
        position = angle - OFFSET;
        quiet(1.0);
        assertTrue(fallback.isSteeringLost());
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
    }

    /** The motor refused the change, so what it reports is still the CANcoder's angle, or a made-up one. */
    @Test
    void aFailedChangeIsNotConfirmedByAnAngleThatFitsByChance() {
        angle = position = target = OFFSET; // its own encoder says 0, as a motor without a CANcoder does
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, false, now);
        for (int i = 0; i < 100; i++) {
            loop();
            assertTrue(fallback.isSteeringLost());
            assertFalse(fallback.isOnMotorEncoder());
        }
    }

    /** One long stall of the robot's loop right after the change does not cost the wheel. */
    @Test
    void aStallRightAfterTheChangeDoesNotCostTheWheel() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, now);
        position = angle - OFFSET;
        loop();
        now += 0.8;
        quiet(0.1);
        assertTrue(fallback.isOnMotorEncoder());
        assertTrue(fallback.isSteeringLost(), "the motor may have rebooted meanwhile");
        quiet(0.2);
        assertFalse(fallback.isSteeringLost());
    }

    @Test
    void anOldAngleFromASilentMotorDoesNotConfirmTheChange() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, now);
        position = angle - OFFSET;
        answering = false;
        loop();
        quiet(0.06);
        assertTrue(fallback.isSteeringLost());
        answering = true;
        checks = false;
        quiet(0.08);
        assertTrue(fallback.isSteeringLost(), "nor one that cannot be compared");
        assertFalse(fallback.isOnMotorEncoder());
        checks = true;
        quiet(0.06);
        assertTrue(fallback.isOnMotorEncoder());
        quiet(0.24);
        assertFalse(fallback.isSteeringLost());
    }

    @Test
    void aMotorThatRebootsOnItsOwnEncoderLosesItsAngle() {
        onMotorEncoder();
        reset = true;
        loop();
        reset = false;
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOnMotorEncoder());
        quiet(2.0);
        assertTrue(fallback.isSteeringLost());
    }

    @Test
    void aRebootDuringTheChangeLeavesTheWheelFree() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        reset = true;
        loop();
        reset = false;
        assertTrue(fallback.isChanging(), "the IO is still busy");
        fallback.finished(now, true, now);
        position = angle - OFFSET;
        quiet(1.0);
        assertTrue(fallback.isSteeringLost());
    }

    @Test
    void afterARebootDuringTheChangeALaterChangeWorks() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        reset = true;
        loop();
        reset = false;
        fallback.finished(now, true, now);
        encoder = true;
        fault = false;
        position = angle;
        disabled = true;
        secondsUntil(Action.USE_CANCODER);
        fallback.finished(now, true, now);
        quiet(0.3);
        disabled = false;
        onMotorEncoder();
    }

    @Test
    void afterARebootOnTheCancoderTheAngleIsLearnedAnew() {
        quiet(0.5);
        reset = true;
        loop();
        reset = false;
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
        onMotorEncoder();
    }

    @Test
    void itGoesBackOnlyWhenDisabledWithAGoodCancoder() {
        onMotorEncoder();
        encoder = true;
        quiet(3.0);
        disabled = true;
        magnetBad = true;
        quiet(3.0);
        magnetBad = false;
        encoder = false;
        quiet(3.0);
        encoder = true;
        quiet(0.9);
        disabled = false;
        quiet(0.1);
        disabled = true;
        assertEquals(1.0, secondsUntil(Action.USE_CANCODER), 0.041);
        assertTrue(fallback.isChanging());
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
        quiet(0.1);
        fallback.finished(now, true, now);
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)), "the difference is another one now");
        quiet(0.2);
        assertTrue(fallback.isSteeringLost(), "its last messages can be from before the change");
        position = angle;
        quiet(0.5);
        assertFalse(fallback.isSteeringLost());
        assertFalse(fallback.isOnMotorEncoder());

        // And it works a second time
        disabled = false;
        cancoderDies();
        assertEquals(0.52, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
        quiet(0.3);
        assertTrue(fallback.isChanging(), "waits for the IO this time too");
        fallback.finished(now, true, now);
        messageTime = now;
        loop();
        assertTrue(fallback.isChanging(), "and for the motor's messages");
        messageTime = Double.NaN;
        position = angle - OFFSET;
        quiet(0.06);
        assertTrue(fallback.isOnMotorEncoder());
    }

    @Test
    void aFailedWayBackIsTriedAgain() {
        onMotorEncoder();
        encoder = true;
        disabled = true;
        secondsUntil(Action.USE_CANCODER);
        fallback.finished(now, false, now);
        loop();
        assertTrue(fallback.isSteeringLost());
        assertEquals(1.0, secondsUntil(Action.USE_CANCODER), 0.041);
    }

    /**
     * A message from before the change says 0, and so does the motor's own encoder: they fit by chance.
     * The wheel must wait for messages from after the change.
     */
    @Test
    void anOldAngleThatFitsByChanceDoesNotConfirmTheChange() {
        angle = position = target = OFFSET;
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        messageTime = now;
        fallback.finished(now, true, now);
        quiet(0.95);
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
        messageTime = now; // one new message, read again and again
        quiet(0.04);
        assertTrue(fallback.isSteeringLost());
        messageTime = Double.NaN;
        loop();
        assertTrue(fallback.isSteeringLost(), "settled too late: nobody knows");
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
    }

    @Test
    void messagesThatDoNotAllFitDoNotConfirmTheChange() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, now);
        for (int i = 0; i < 9; i++) {
            position = i % 3 == 2 ? 0.0 : angle - OFFSET;
            loop();
            assertTrue(fallback.isChanging(), "message " + i);
        }
        position = angle - OFFSET;
        quiet(0.06);
        assertTrue(fallback.isOnMotorEncoder());
    }

    @Test
    void onTheWayBackTheMotorMustBeHeardAfterTheChange() {
        onMotorEncoder();
        encoder = true;
        disabled = true;
        secondsUntil(Action.USE_CANCODER);
        messageTime = now;
        fallback.finished(now, true, now);
        encoderSays = position; // the old angle even fits what the CANcoder says
        quiet(1.0);
        assertTrue(fallback.isSteeringLost());
        messageTime = Double.NaN;
        quiet(0.04);
        assertFalse(fallback.isSteeringLost());
    }

    /** Its first messages after the way back can still hold the angle of its own encoder. */
    @Test
    void rightAfterTheWayBackTheAngleIsNotUsedYet() {
        onMotorEncoder();
        encoder = true;
        disabled = true;
        secondsUntil(Action.USE_CANCODER);
        fallback.finished(now, true, now);
        encoderSays = position = angle; // even one that looks right
        quiet(0.2);
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
        quiet(0.1);
        assertFalse(fallback.isSteeringLost());
    }

    /**
     * It may not have heard the last target: driving on would push the robot the old way. So the wheel is
     * free in the same loop, though a good CANcoder says that it still points where the motor last said.
     */
    @Test
    void aSilentMotorsWheelIsFreeAtOnceAndNothingChanges() {
        quiet(0.5);
        answering = false;
        for (int i = 0; i < 100; i++) {
            assertEquals(Action.NONE, loop());
            assertTrue(fallback.isSteeringLost(), "loop " + i);
            assertFalse(fallback.isOdometryTrusted());
        }
        answering = true;
        loop();
        assertFalse(fallback.isSteeringLost());
    }

    /** Whether the motor answers or not: without a CANcoder nobody can say that all is well. */
    @Test
    void whatCannotBeCheckedWithoutACancoderIsLostAtOnce() {
        for (boolean motorAnswers : new boolean[] {false, true}) {
            for (boolean silent : new boolean[] {false, true}) {
                SteerFallbackTest each = new SteerFallbackTest();
                each.quiet(0.5);
                each.answering = motorAnswers;
                each.checks = false;
                each.encoder = !silent;
                each.magnetBad = !silent;
                each.loop();
                assertTrue(each.fallback.isSteeringLost());
                assertFalse(each.fallback.isOdometryTrusted());
                each.answering = each.checks = each.encoder = true;
                each.magnetBad = false;
                each.loop();
                assertFalse(each.fallback.isSteeringLost(), "and heals at once");
            }
        }
    }

    /** With a good CANcoder the angle itself can be checked, whatever else is missing. */
    @Test
    void whatOnlyTheCancoderCanCheckIsDrivenWhileItAgrees() {
        quiet(0.5);
        checks = false;
        encoderSays = angle + 3.0;
        quiet(2.0);
        assertFalse(fallback.isSteeringLost());
        assertTrue(fallback.isOdometryTrusted());
        position = 0.0;
        loop();
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
    }

    /** Missed readings stop the half second, they do not start it anew. */
    @Test
    void missedReadingsDoNotPutOffTheChangeForGood() {
        for (int kind = 0; kind < 4; kind++) {
            boolean wholeMotor = kind % 2 == 1;
            boolean withFault = kind >= 2;
            SteerFallbackTest each = new SteerFallbackTest();
            each.quiet(0.5);
            each.cancoderDies();
            each.fault = withFault;
            int heard = 0;
            for (int i = 0; ; i++) {
                assertTrue(i < 200, "never changed");
                boolean missed = i % 3 == 1;
                each.answering = !(missed && wholeMotor);
                each.checks = !missed;
                heard += missed ? 0 : 1;
                Action action = each.loop();
                assertTrue(each.fallback.isSteeringLost());
                if (action != Action.NONE) {
                    assertFalse(missed, "not in a loop in which nothing is known");
                    break;
                }
            }
            // With the fault it is half a second of silence, else half a second of wrong angles
            assertEquals(withFault ? 18 : 26, heard, 1);
        }
    }

    /** The same without a fault: near angle 0 the made-up 0 looks right for as long as it lasts. */
    @Test
    void aWheelNearZeroWithoutAFaultIsGivenUpOnceItShouldTurn() {
        angle = position = target = 0.04;
        quiet(0.5);
        cancoderDies();
        fault = false;
        quiet(1.0);
        assertFalse(fallback.isSteeringLost(), "it points where it should");
        target = 0.2;
        quiet(0.1);
        assertFalse(fallback.isSteeringLost(), "the motor gets a moment to start");
        quiet(0.04);
        assertTrue(fallback.isSteeringLost());
        target = angle;
        quiet(0.1);
        assertTrue(fallback.isSteeringLost(), "near its target an idle motor looks fine");
        target = 0.2;
        assertEquals(0.41, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021, "half a second after it was lost");
    }

    /** Only a good CANcoder can say that a doubtful motor's angle is right. */
    @Test
    void withoutACancoderADoubtfulMotorIsNotAskedToSteer() {
        for (boolean says : new boolean[] {true, false}) {
            fallback = new SteerFallback();
            encoder = true;
            fault = false;
            angle = position = target = 0.01;
            volts = 0.0;
            quiet(0.5);
            fault = says;
            encoder = false;
            target = 0.2;
            quiet(0.14);
            for (double applied : new double[] {0.0, 4.0}) {
                volts = applied;
                loop();
                assertTrue(fallback.isSteeringLost());
                assertFalse(fallback.mayAskToSteer());
                assertFalse(fallback.isOdometryTrusted());
            }
            // Heard again, but the motor's own encoder is not: it cannot be judged, so nothing is asked
            volts = 0.0;
            fault = true;
            encoder = true;
            loop();
            assertTrue(fallback.mayAskToSteer());
            checks = false;
            loop();
            assertFalse(fallback.mayAskToSteer());
            checks = true;
        }
    }

    private enum Outage {
        BROWNOUT,
        /** The motor gets no power and nobody says why: a breaker, or it starts late after enabling. */
        NO_POWER,
        REBOOT,
        WRONG_ANGLE,
        MOTOR_SILENT,
        CHECKS_SILENT
    }

    /**
     * A healthy motor whose sensor fault is on or off, with a CANcoder that is heard or comes late, has a
     * short outage. It steers only when it is asked to. Whatever it was, soon after it the wheel drives.
     */
    @Test
    void noShortOutageCostsAHealthyWheelForGood() {
        for (Outage outage : Outage.values()) {
            for (int order = 0; order < 2 * 3 * 2 * 40; order++) {
                boolean faultStays = order % 2 == 0;
                double start = new double[] {0.4, 0.04, 0.0}[order / 2 % 3];
                boolean encoderLate = order / 6 % 2 == 1;
                int length = 1 + order / 12;
                String what =
                        outage + " for " + length + " loops, from " + start + ", fault " + faultStays + ", late "
                                + encoderLate;
                fallback = new SteerFallback();
                fault = false;
                encoder = true;
                answering = checks = true;
                angle = position = target = start;
                volts = velocity = 0.0;
                brownedOut = reset = false;
                quiet(0.5);
                fault = faultStays;
                for (int i = 0; i < length + 30; i++) {
                    boolean out = i < length;
                    target = start + (i / 10 % 2 == 0 ? 0.25 : 0.0);
                    boolean off = out && outage != Outage.WRONG_ANGLE && outage != Outage.CHECKS_SILENT;
                    double error = Math.IEEEremainder(target - angle, 1.0);
                    boolean steers = !off && fallback.mayAskToSteer() && Math.abs(error) > 1e-3;
                    volts = steers ? 40.0 * error : 0.0;
                    velocity = steers ? Math.clamp(error, -0.03, 0.03) / LOOP : 0.0;
                    angle += velocity * LOOP;
                    position = out && outage == Outage.WRONG_ANGLE ? 0.0 : angle;
                    brownedOut = out && outage == Outage.BROWNOUT;
                    answering = !(out && (outage == Outage.MOTOR_SILENT || outage == Outage.REBOOT));
                    checks = answering && !(out && outage == Outage.CHECKS_SILENT);
                    reset = outage == Outage.REBOOT && i == length;
                    encoder = !(encoderLate && out);
                    Action action = loop();
                    if (action == Action.USE_MOTOR_ENCODER) {
                        assertTrue(encoderLate && length > 25, what);
                        break; // gone for half a second is not short: it changes encoder
                    }
                    if (outage == Outage.BROWNOUT) {
                        assertFalse(fallback.isSteeringLost(), what + ": it is known why nothing turns");
                    }
                    // It shows that it steers at its next turn, and one is asked for every 10 loops
                    if (i >= length + 13) {
                        assertFalse(fallback.isSteeringLost(), what + ", " + (i - length) + " loops after it");
                    }
                }
            }
        }
    }

    /** Near zero too: late or missing CANcoder messages alone are no reason to give up a wheel. */
    @Test
    void aHealthyWheelNearZeroKeepsItsWheelWhileTheCancoderIsLate() {
        for (double start : new double[] {0.0, 0.01, -0.04, 0.04}) {
            for (int late : new int[] {1, 5, 6, 10, 100}) {
                fallback = new SteerFallback();
                encoder = true;
                angle = position = target = start;
                volts = 0.0; // it holds still, and may be off by as much as gear play
                quiet(0.5);
                for (int round = 0; round < 4; round++) {
                    encoder = false;
                    for (int i = 0; i < late; i++) {
                        quiet(LOOP);
                        assertFalse(fallback.isSteeringLost(), start + ", late for " + (i + 1) + " loops");
                        assertTrue(fallback.isOdometryTrusted());
                    }
                    // Asked to turn while it is late: the motor starts a moment later, and turns
                    target = start + 0.25;
                    for (int i = 0; i < 12; i++) {
                        volts = i < 4 ? 0.0 : i < 9 ? 4.0 : 0.0;
                        angle += i < 4 || i >= 9 ? 0.0 : 0.05;
                        position = angle;
                        velocity = i < 4 || i >= 9 ? 0.0 : 2.5;
                        quiet(LOOP);
                        assertFalse(fallback.isSteeringLost(), start + ", turning, loop " + i);
                    }
                    encoder = true;
                    angle = position = target = start;
                    quiet(LOOP);
                }
            }
        }
    }

    /** The motor alone does not hear the CANcoder, which is fine: its fault is all there is to see. */
    @Test
    void aMotorNearZeroThatDoesNotHearAGoodCancoderIsGivenUpOnceItShouldTurn() {
        angle = position = target = 0.01;
        quiet(0.5);
        cancoderDies();
        encoder = true;
        quiet(1.0);
        assertFalse(fallback.isSteeringLost(), "it points where it should");
        target = 0.2;
        quiet(0.14);
        assertTrue(fallback.isSteeringLost());
    }

    /** No fault, a good CANcoder, and yet the motor does nothing: its wheel must not be driven. */
    @Test
    void aMotorThatDoesNothingIsFreeForJustThatLong() {
        quiet(0.5);
        volts = 0.0;
        target = 0.2;
        quiet(0.1);
        assertFalse(fallback.isSteeringLost(), "it gets a moment to start");
        quiet(0.04);
        for (int i = 0; i < 100; i++) {
            quiet(LOOP);
            assertTrue(fallback.isSteeringLost());
            assertTrue(fallback.mayAskToSteer(), "or it could never show that it works");
            assertTrue(fallback.isOdometryTrusted(), "its angle is right all the time");
        }
        volts = 4.0;
        loop();
        assertFalse(fallback.isSteeringLost());
        assertTrue(fallback.mayAskToSteer());
    }

    /** SyncCANcoder raises no fault, but its angle can leave all the same. */
    @Test
    void aWrongAngleWithoutAFaultStartsTheChangeToo() {
        quiet(0.5);
        cancoderDies();
        fault = false;
        assertEquals(0.52, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
    }

    @Test
    void aMotorThatSteersOnWithoutACancoderAndWithoutAFaultKeepsItsWheel() {
        quiet(0.5);
        encoder = false;
        quiet(3.0);
        assertFalse(fallback.isSteeringLost());
        assertTrue(fallback.isOdometryTrusted());
        position = 0.0; // only now is it wrong: it gets its half second to heal
        assertEquals(0.52, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
    }

    /** Before the first difference is known only the CANcoder can tell a made-up angle. */
    @Test
    void aMadeUpAngleFromTheStartIsSeenByTheCancoder() {
        position = 0.0;
        quiet(3.0);
        assertTrue(fallback.isSteeringLost());
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
        position = angle;
        loop();
        assertFalse(fallback.isSteeringLost());
    }

    /** Close to the real angle a made-up one is not seen, but it must not be learned. */
    @Test
    void anAngleThatIsALittleOffTeachesNothing() {
        for (double off : new double[] {-0.04, -0.021, 0.021, 0.04}) {
            SteerFallbackTest each = new SteerFallbackTest();
            each.quiet(0.5);
            each.position = each.angle + off;
            each.quiet(5.0);
            assertEquals(each.angle, each.fallback.angleFrom(each.angle - OFFSET), 1e-9);
        }
    }

    /** A reboot takes a while, and a pushed wheel turns meanwhile. The CANcoder sees that, the motor cannot. */
    @Test
    void aWheelThatTurnsWhileItsMotorIsSilentIsNotDriven() {
        quiet(0.5);
        answering = false;
        for (double turned : new double[] {0.04, 0.06, 0.25, -0.06}) {
            angle = 0.4 + turned;
            loop();
            assertTrue(fallback.isSteeringLost(), "by " + turned);
            assertFalse(fallback.isOdometryTrusted());
        }
    }

    @Test
    void afterARebootTheWheelWaitsForTheMotorsAngle() {
        for (boolean lostBefore : new boolean[] {false, true}) {
            fallback = new SteerFallback();
            quiet(0.5);
            position = lostBefore ? 0.0 : angle;
            loop();
            assertEquals(lostBefore, fallback.isSteeringLost());
            reset = true;
            answering = checks = false;
            loop();
            reset = false;
            for (int i = 0; i < 20; i++) {
                assertTrue(fallback.isSteeringLost(), "lost before " + lostBefore + ", loop " + i);
                position = angle; // the last one fits, but it is from before
                loop();
            }
            answering = checks = true;
            loop();
            assertFalse(fallback.isSteeringLost());
        }
    }

    @Test
    void afterARebootAMotorThatAnswersAndAgreesIsDriven() {
        quiet(0.5);
        reset = true;
        loop();
        reset = false;
        checks = false; // its own encoder comes later
        for (int i = 0; i < 20; i++) {
            loop();
            assertFalse(fallback.isSteeringLost(), "the CANcoder agrees, loop " + i);
        }
    }

    /**
     * On its own encoder: a motor can reboot unseen while the robot loop stalls, and its new count can be
     * heard some loops before the reboot's report. That count can even fit the speed.
     */
    @Test
    void afterAStalledLoopTheWheelWaitsForTheReportOfAReboot() {
        for (int order = 0; order < 11 * 3; order++) {
            int late = order % 11;
            double[] speeds = {0.0, -1.0, 1.0};
            fallback = new SteerFallback();
            encoder = true;
            fault = false;
            velocity = 0.0;
            position = angle = 0.4;
            onMotorEncoder();
            velocity = speeds[order / 11];
            double real = angle;
            now += 0.1;
            angle -= 0.1; // what the motor's own encoder says from now on
            position = angle - OFFSET;
            for (int i = 0; i < late; i++) {
                loop();
                assertTrue(fallback.isSteeringLost(), "loop " + i + " of " + late);
                assertFalse(fallback.isOdometryTrusted());
            }
            reset = true;
            loop();
            reset = false;
            quiet(1.0);
            assertTrue(fallback.isSteeringLost(), "its angle is not known any more");
            angle = real;
        }
        velocity = 0.0;
        // No report: a robot loop that stalled while the wheel turned. It drives on.
        encoder = true;
        fault = false;
        fallback = new SteerFallback();
        position = angle = 0.4;
        onMotorEncoder();
        now += 0.3;
        angle += 0.25;
        position = angle - OFFSET;
        loop();
        assertTrue(fallback.isSteeringLost());
        quiet(0.26);
        assertFalse(fallback.isSteeringLost());

        // Messages missing while it steers hard: the step does not fit the speed, and costs nothing
        for (double step : new double[] {0.12, -0.12, 0.2}) {
            angle += step;
            position = angle - OFFSET;
            loop();
            assertFalse(fallback.isSteeringLost(), "a step of " + step);
        }

        // As fast as it can turn, speeding up and braking, is no jump
        for (double speed : new double[] {2.0, 8.0, 8.0, 3.0, 0.0, -8.0, 0.0}) {
            angle += (velocity + speed) / 2.0 * LOOP;
            velocity = speed;
            position = angle - OFFSET;
            loop();
            assertFalse(fallback.isSteeringLost(), speed + " turns a second");
        }
    }

    /** Whole turns are not turns of the wheel when the motor starts to count anew, and only then. */
    @Test
    void theCountStartsAnewWithARebootAndOnTheCancoder() {
        quiet(0.5);
        int start = fallback.countStart();
        answering = checks = false;
        quiet(0.5);
        answering = checks = true;
        onMotorEncoder();
        assertEquals(start, fallback.countStart(), "a silence, or its own encoder: it counts on");

        encoder = true;
        disabled = true;
        secondsUntil(Action.USE_CANCODER);
        fallback.finished(now, true, now);
        position = angle;
        quiet(0.5);
        int back = fallback.countStart();
        assertTrue(back != start, "it takes its angle from the CANcoder again");

        reset = true;
        loop();
        reset = false;
        int rebooted = fallback.countStart();
        assertTrue(rebooted != back, "a reboot");
        quiet(0.5);

        position = angle + 3.0; // the same angle, counted from elsewhere, and never reported
        quiet(0.5);
        assertTrue(rebooted != fallback.countStart(), "another difference from its own encoder");
        assertFalse(fallback.isSteeringLost());
    }

    /**
     * For a moment the last message from before the reboot is still recent, and it fits. Only one that came
     * after the reboot was reported counts, with and without the motor's own encoder.
     */
    @Test
    void afterARebootTheLastMessageFromBeforeDoesNotCount() {
        for (boolean checksToo : new boolean[] {false, true}) {
            fallback = new SteerFallback();
            messageTime = Double.NaN;
            quiet(0.5);
            messageTime = now;
            reset = true;
            checks = checksToo;
            loop();
            reset = false;
            for (int i = 0; i < 5; i++) {
                assertTrue(fallback.isSteeringLost(), "loop " + i);
                assertFalse(fallback.isOdometryTrusted());
                loop();
            }
            messageTime = now;
            loop();
            assertFalse(fallback.isSteeringLost());
            checks = true;
        }
    }

    /** With the CANcoder dead, nothing but its own encoder can show that the motor's angle is right. */
    @Test
    void onItsOwnEncoderAWheelIsDrivenOnlyWhileThatIsHeardAndAgrees() {
        onMotorEncoder();
        for (int kind = 0; kind < 4; kind++) {
            checks = kind != 0;
            answering = kind != 1;
            position = kind == 2 ? 0.0 : kind == 3 ? angle : angle - OFFSET;
            for (int i = 0; i < 100; i++) {
                assertEquals(Action.NONE, loop());
                assertTrue(fallback.isSteeringLost(), "kind " + kind + ", loop " + i);
                assertFalse(fallback.isOdometryTrusted());
            }
            assertTrue(fallback.isOnMotorEncoder(), "its angle is still known");
            checks = answering = true;
            position = angle - OFFSET;
            quiet(kind < 2 ? 0.24 : 0.0);
            assertTrue(fallback.isSteeringLost(), "after a silence it can have rebooted, kind " + kind);
            quiet(kind < 2 ? 0.04 : LOOP);
            assertFalse(fallback.isSteeringLost(), "after kind " + kind);
            loop();
            assertTrue(fallback.isOdometryTrusted());
        }
    }

    /** One loop of a whole module that is told to drive. It says what it told its drive motor. */
    private Supplier<String> moduleLoop() {
        String[] told = {""};
        ModuleIO io =
                new ModuleIO() {
                    @Override
                    public void updateInputs(ModuleIOInputs inputs) {
                        loop();
                        inputs.driveConnected = true;
                        inputs.turnConnected = true; // debounced: true for another half second
                        inputs.turnEncoderConnected = true;
                        inputs.turnPosition = Rotation2d.fromRotations(position);
                        inputs.turnSteeringLost = fallback.isSteeringLost();
                    }

                    @Override
                    public void setDriveVelocity(double velocity) {
                        told[0] = "drive";
                    }

                    @Override
                    public void coastDrive() {
                        told[0] = "coast";
                    }
                };
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.WheelRadius = 0.05;
        Module module = new Module(io, 0, m);
        return () -> {
            module.periodic();
            module.runSetpoint(new SwerveModuleVelocity(2.0, Rotation2d.fromRotations(0.4)));
            return told[0];
        };
    }

    /**
     * On its own encoder the motor goes silent, or only its rotor and fault do, with its last readings
     * agreeing. The wheel is free in every loop for as long as that lasts, and drives a quarter second after.
     */
    @Test
    void onItsOwnEncoderASilentMotorsWheelStaysFreeForAsLongAsItIsSilent() {
        for (boolean onlyTheChecks : new boolean[] {false, true}) {
            fallback = new SteerFallback();
            encoder = true;
            fault = false;
            position = angle;
            onMotorEncoder();
            Supplier<String> step = moduleLoop();
            assertEquals("drive", step.get());
            answering = onlyTheChecks;
            checks = false;
            for (int i = 0; i < 250; i++) {
                assertEquals("coast", step.get(), "loop " + i);
                assertFalse(fallback.isOdometryTrusted());
            }
            answering = checks = true;
            for (int i = 0; i < 12; i++) {
                assertEquals("coast", step.get(), "it can have rebooted, loop " + i);
            }
            step.get();
            assertEquals("drive", step.get());
        }
    }

    /** The same through a whole module: what it tells its motors in the very loop things go wrong. */
    @Test
    void aModuleDrivesOnlyWhileItsSteeringCanBeChecked() {
        Supplier<String> step = moduleLoop();
        for (int i = 0; i < 30; i++) {
            assertEquals("drive", step.get());
        }
        checks = false; // only what the fallback needs is missing
        for (int i = 0; i < 100; i++) {
            assertEquals("drive", step.get(), "the CANcoder still agrees");
        }
        cancoderDies();
        for (int i = 0; i < 100; i++) {
            assertEquals("coast", step.get(), "loop " + i);
        }
        encoder = true;
        assertEquals("coast", step.get(), "the CANcoder is back and the motor still says 0");
        position = angle;
        assertEquals("drive", step.get());
        answering = false;
        encoder = false;
        assertEquals("coast", step.get(), "neither of them is heard");
        answering = checks = encoder = true;
        fault = false;
        position = angle;
        assertEquals("drive", step.get());
        answering = checks = false; // the CANcoder says that all is well, but it may not hear a new target
        assertEquals("coast", step.get());
        answering = checks = true;
        assertEquals("drive", step.get());
        answering = checks = false; // it reboots, and something turns the wheel
        angle += 0.25;
        for (int i = 0; i < 25; i++) {
            assertEquals("coast", step.get(), "loop " + i);
        }
        answering = checks = true;
        position = angle;
        assertEquals("drive", step.get());
    }

    private enum Event {
        GOOD,
        CANCODER_SILENT,
        MAGNET_RED,
        /** Too short for a change of encoder. */
        SHORT_DROPOUT,
        MOTOR_SILENT,
        MOTOR_REBOOTS,
        /** It reports the reboot and is then silent for a while. */
        MOTOR_REBOOTS_AND_IS_SILENT,
        /** The motor says 0 while everybody else hears the CANcoder. */
        MADE_UP_ANGLE,
        /** The motor's own encoder and its fault are not heard. */
        CHECKS_SILENT,
        CHECKS_AND_CANCODER_SILENT,
        CHECKS_SILENT_AND_MADE_UP_ANGLE,
        DISABLED,
        DISABLED_WITH_SILENT_CANCODER,
        /** The next change of encoder fails. */
        CHANGE_FAILS
    }

    /** The motor and its wheel, as Phoenix simulates them. */
    private static final class SimpleMotor {
        double truth = 0.4;
        double rotorZero = 0.3; // truth minus this is what its own encoder says
        boolean onOwnEncoder = false;
    }

    /**
     * Every order of three things that can happen, and many of four. Whatever came before: a wheel is only driven while
     * its motor knows where it points, and once all is well again it drives, on the CANcoder.
     */
    @Test
    void inEveryOrderOfFailuresAWheelIsDrivenOnlyWhenItsAngleIsReal() {
        int kinds = Event.values().length;
        int[] late = {0, 3, 1000}; // the last: never
        for (int order = 0; order < Math.pow(kinds, 3); order++) {
            for (int way = 0; way < 6; way++) {
                play(events(order, 3), late[way / 2], way % 2 == 1, 0);
                play(events(order, 3), late[way / 2], way % 2 == 1, 3);
            }
        }
        // Of four in a row every 11th, each in one of the six ways: all of them take minutes on a slow PC.
        // It must share no divisor with the number of kinds, or some would never come last.
        assertTrue(kinds % 11 != 0);
        for (int order = 0; order < Math.pow(kinds, 4); order += 11) {
            int way = order / 11 % 6;
            play(events(order, 4), late[way / 2], way % 2 == 1, order / 66 % 2 * 3);
        }
    }

    private static Event[] events(int order, int length) {
        Event[] events = new Event[length + 3];
        events[0] = Event.GOOD;
        for (int i = 0, rest = order; i < length; i++, rest /= Event.values().length) {
            events[i + 1] = Event.values()[rest % Event.values().length];
        }
        events[length + 1] = Event.DISABLED;
        events[length + 2] = Event.GOOD;
        return events;
    }

    /**
     * Whenever its motor does not hold it, something pushes the wheel around.
     *
     * @param faultLate how many loops after the made-up angle the motor's fault arrives
     * @param blindSteers whether the motor steers on by the made-up angle. The simulated one does not;
     *     nobody knows it of a real one.
     * @param reportLate how many loops after its new count a reboot is reported
     */
    private static void play(Event[] events, int faultLate, boolean blindSteers, int reportLate) {
        SteerFallback fallback = new SteerFallback();
        SimpleMotor motor = new SimpleMotor();
        double now = 100.0;
        Action busy = Action.NONE;
        int busyLoops = 0;
        boolean nextFails = false;
        int blindLoops = 0;
        double heardRotor = 0.0;
        boolean heardFault = false;
        double said = 0.0;
        double saidAt = Double.NaN;
        int oldMessages = 0;
        double rebootSaidAt = Double.NaN;
        for (int e = 0; e < events.length; e++) {
            Event event = events[e];
            int at = e;
            Supplier<String> what =
                    () ->
                            Arrays.toString(events)
                                    + " at "
                                    + at
                                    + ", fault late by "
                                    + faultLate
                                    + ", report late by "
                                    + reportLate
                                    + ", steers blind "
                                    + blindSteers;
            nextFails |= event == Event.CHANGE_FAILS;
            boolean disabled =
                    event == Event.DISABLED || event == Event.DISABLED_WITH_SILENT_CANCODER;
            boolean silent =
                    event == Event.CANCODER_SILENT
                            || event == Event.SHORT_DROPOUT
                            || event == Event.CHECKS_AND_CANCODER_SILENT
                            || event == Event.DISABLED_WITH_SILENT_CANCODER;
            boolean red = event == Event.MAGNET_RED;
            boolean madeUp =
                    event == Event.MADE_UP_ANGLE || event == Event.CHECKS_SILENT_AND_MADE_UP_ANGLE;
            boolean checked =
                    event != Event.CHECKS_SILENT
                            && event != Event.CHECKS_AND_CANCODER_SILENT
                            && event != Event.CHECKS_SILENT_AND_MADE_UP_ANGLE;
            int loops = event == Event.SHORT_DROPOUT ? 15 : 60;
            // The last wait at the pit must be long enough even if a change just failed
            loops = e == events.length - 2 ? 200 : loops;
            for (int i = 0; i < loops; i++) {
                now += LOOP;
                if (busy != Action.NONE && ++busyLoops == 3) {
                    if (!nextFails) {
                        motor.onOwnEncoder = busy == Action.USE_MOTOR_ENCODER;
                    }
                    fallback.finished(now, !nextFails, now);
                    oldMessages = 2; // the last one from before is read again
                    nextFails = false;
                    busy = Action.NONE;
                }
                boolean rebootKind =
                        event == Event.MOTOR_REBOOTS || event == Event.MOTOR_REBOOTS_AND_IS_SILENT;
                boolean reboots = rebootKind && i == 0;
                // It starts up in silence. Then its new count can be heard before the report of the reboot.
                boolean startsUp = rebootKind && reportLate > 0 && i < 5;
                boolean reported = rebootKind && i == (reportLate > 0 ? 5 + reportLate : 0);
                boolean answers =
                        event != Event.MOTOR_SILENT
                                && !startsUp
                                && !(event == Event.MOTOR_REBOOTS_AND_IS_SILENT && i > 0 && i < 40);
                if (reboots) {
                    motor.rotorZero = motor.truth; // its own encoder starts from zero
                    oldMessages = reportLate == 0 ? 2 : 0; // what it said before is still recent
                }
                if (reported) {
                    rebootSaidAt = saidAt;
                }
                boolean blind = (silent || red || madeUp) && !motor.onOwnEncoder;
                blindLoops = blind ? blindLoops + 1 : 0;
                double says =
                        motor.onOwnEncoder ? motor.truth - motor.rotorZero : blind ? 0.0 : motor.truth;
                if (oldMessages-- <= 0 && answers) {
                    said = says;
                    saidAt = now;
                }
                if (checked && answers) {
                    heardRotor = motor.truth - motor.rotorZero;
                    heardFault = blindLoops > faultLate;
                }
                double target = 0.2 + 0.15 * (e % 3);
                // Told to do nothing while steering is lost, as ModuleIOTalonFX does
                boolean told = answers && !disabled && fallback.mayAskToSteer();
                boolean steers = told && (!blind || blindSteers);
                double error = target - (says + fallback.motorShift());
                error -= Math.rint(error);
                double step = steers ? Math.max(-0.03, Math.min(0.03, error)) : told ? 0.0 : 0.007;
                Action action =
                        fallback.update(
                                now,
                                new SteerFallback.Reading(
                                        answers,
                                        checked,
                                        reported,
                                        heardFault,
                                        !silent,
                                        red,
                                        motor.truth - 2.0,
                                        said,
                                        saidAt,
                                        heardRotor,
                                        step / LOOP,
                                        steers ? 40.0 * error : 0.0,
                                        target,
                                        disabled,
                                        false));
                motor.truth += step;
                if (action != Action.NONE) {
                    assertEquals(Action.NONE, busy, () -> "one change at a time: " + what.get());
                    assertTrue(action != Action.USE_CANCODER || disabled, what);
                    busy = action;
                    busyLoops = 0;
                }

                // From a silent motor the robot has only the last angle
                double off = (answers ? says : said) + fallback.motorShift() - (motor.truth - step);
                double tolerance = SteerFallback.TOLERANCE + 0.04 * Math.abs(step / LOOP);
                boolean wrong = Math.abs(off - Math.rint(off)) > tolerance + 1e-9;
                boolean driven = !disabled && !fallback.isSteeringLost();
                assertFalse(driven && wrong, () -> "driven with a made-up angle: " + what.get());
                assertFalse(
                        driven && !answers, () -> "driven by a motor that says nothing: " + what.get());
                assertFalse(
                        driven && fallback.isOnMotorEncoder() && !checked,
                        () -> "driven with nothing to check it by: " + what.get());
                assertFalse(
                        driven && saidAt <= rebootSaidAt,
                        () -> "driven by an angle from before the reboot: " + what.get());
                assertFalse(wrong && answers && fallback.isOdometryTrusted(), () -> "odometry: " + what.get());
            }
        }
        String what = Arrays.toString(events);
        assertFalse(fallback.isSteeringLost(), "all is well, but it does not drive: " + what);
        assertFalse(fallback.isOnMotorEncoder(), "still on its own encoder: " + what);
        assertTrue(fallback.isOdometryTrusted(), what);
        double off = fallback.angleFrom(motor.truth - motor.rotorZero) - motor.truth;
        assertEquals(0.0, off - Math.rint(off), 0.01, "and it knows the angle again: " + what);
    }
}
