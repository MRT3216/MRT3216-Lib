// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.drive.SteerFallback.Action;

/** When a wheel is given up, when its motor changes encoder, and above all when neither happens. */
class SteerFallbackTest {
    private static final double LOOP = 0.02;
    private static final double OFFSET = 0.3; // angle minus the motor's own encoder

    private final SteerFallback fallback = new SteerFallback();
    private double now = 100.0;

    // A healthy module at rest, on target, on an enabled robot
    private boolean answering = true;
    private boolean reset = false;
    private boolean fault = false;
    private boolean encoder = true;
    private boolean encoderDebounced = true;
    private boolean magnetBad = false;
    private double angle = 0.4;
    private double position = 0.4;
    private double velocity = 0.0;
    private double volts = 1.0;
    private double target = 0.4;
    private boolean disabled = false;

    private Action loop() {
        now += LOOP;
        return fallback.update(
                now,
                new SteerFallback.Reading(
                        answering,
                        reset,
                        fault,
                        encoder,
                        encoderDebounced,
                        magnetBad,
                        position,
                        angle - OFFSET,
                        velocity,
                        volts,
                        target,
                        disabled));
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
        fallback.finished(now, true, angle);
        fault = false;
        position = angle;
        volts = 1.0;
        loop();
        assertTrue(fallback.isOnMotorEncoder());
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

        position = 0.1; // on its own encoder, but not yet given the angle
        fault = false;
        quiet(0.1);
        assertTrue(fallback.isSteeringLost());
        fallback.finished(now, true, angle);
        loop();
        assertTrue(fallback.isChanging(), "until the motor reports the new angle");
        position = angle;
        loop();
        assertTrue(fallback.isOnMotorEncoder());
        assertFalse(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted(), "a sample of the loop before can still wait");
        loop();
        assertTrue(fallback.isOdometryTrusted());
        assertEquals(0.7, fallback.angleFrom(0.7), 1e-9, "its own encoder now has the real angle");
    }

    /** What a real motor on FusedCANcoder may do: say it lost the CANcoder, and steer on. */
    @Test
    void aMotorThatSteersOnKeepsItsWheel() {
        quiet(0.5);
        fault = true;
        encoder = false;
        encoderDebounced = false;
        for (int i = 0; i < 200; i++) {
            angle += 0.03; // 1.5 rotations per second, past several full turns
            position = angle;
            velocity = 1.5;
            target = angle + 0.1;
            volts = 3.0;
            assertEquals(Action.NONE, loop());
            assertFalse(fallback.isSteeringLost());
            assertTrue(fallback.isOdometryTrusted());
        }
        // At rest on its target it does nothing, and that is right
        velocity = 0.0;
        volts = 0.0;
        target = angle - 3.0; // the same angle, whole turns away
        quiet(1.0);
        assertFalse(fallback.isSteeringLost());
    }

    /** Near angle 0 the made-up 0 looks right: only the motor that does nothing gives it away. */
    @Test
    void aWheelNearZeroIsGivenUpOnceItShouldTurn() {
        angle = position = target = 0.01;
        quiet(0.5);
        cancoderDies();
        quiet(1.0);
        assertFalse(fallback.isSteeringLost(), "it points where it should");
        target = 0.2;
        loop();
        assertFalse(fallback.isSteeringLost(), "the motor gets a moment to start");
        assertEquals(0.1, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
        assertTrue(fallback.isSteeringLost());
    }

    @Test
    void oneQuietLoopOffTargetIsNotADeadMotor() {
        quiet(0.5);
        fault = true;
        encoder = false;
        for (int i = 0; i < 50; i++) {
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
        quiet(2.0);
        assertFalse(fallback.isSteeringLost());
    }

    @Test
    void aMotorWithoutATargetIsNotGivenUp() {
        quiet(0.5);
        fault = true;
        encoder = false;
        volts = 0.0;
        target = Double.NaN;
        quiet(2.0);
        assertFalse(fallback.isSteeringLost());
    }

    @Test
    void theAngleMayLeaveTheMotorEncoderWithoutAFault() {
        quiet(0.5);
        position = 0.0;
        loop();
        assertFalse(fallback.isSteeringLost(), "no fault: keep the wheel");
        assertFalse(fallback.isOdometryTrusted(), "but not its odometry");
        // The CANcoder is good, so after a while the new angle is the right one
        quiet(0.4);
        assertTrue(fallback.isOdometryTrusted());
        assertEquals(0.0, fallback.angleFrom(angle - OFFSET), 1e-9);
    }

    @Test
    void twoShortGlitchesDoNotAddUpToANewAngle() {
        quiet(0.5);
        position = 0.0;
        quiet(0.1);
        position = angle;
        quiet(0.4);
        position = 0.0;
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
                                        true, false, fault, encoder, true, false, position, truth - OFFSET,
                                        0.0, 1.0, truth, false));
                    };
            fault = false;
            position = truth;
            for (int i = 0; i < 30; i++) {
                step.run();
            }
            position = 0.0;
            for (int i = 0; i < 3; i++) {
                step.run();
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
            position = i * 0.015;
            loop();
        }
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)));
    }

    @Test
    void gearPlayIsFollowedSlowly() {
        quiet(0.5);
        position = angle + 0.02;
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

    /** SyncCANcoder raises no fault. */
    @Test
    void aCancoderDeadFromTheStartWithoutAFaultCountsToo() {
        encoder = false;
        loop();
        assertFalse(fallback.isSteeringLost(), "one missed message at boot is nothing");
        encoderDebounced = false;
        loop();
        assertTrue(fallback.isSteeringLost());
        quiet(1.0);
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
        fallback.finished(now, false, angle);
        fault = false;
        position = angle;
        quiet(2.0);
        assertTrue(fallback.isSteeringLost());
        assertFalse(fallback.isOdometryTrusted());
        assertFalse(fallback.isChanging(), "the motor may be told things again");
    }

    @Test
    void anAngleThatNeverArrivesLeavesTheWheelFree() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, angle);
        quiet(0.2);
        assertTrue(fallback.isChanging());
        quiet(0.1);
        assertFalse(fallback.isChanging());
        position = angle;
        quiet(1.0);
        assertTrue(fallback.isSteeringLost());
    }

    @Test
    void anOldAngleFromASilentMotorDoesNotConfirmTheChange() {
        quiet(0.5);
        cancoderDies();
        secondsUntil(Action.USE_MOTOR_ENCODER);
        fallback.finished(now, true, angle);
        position = angle;
        answering = false;
        loop();
        assertTrue(fallback.isSteeringLost());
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
        fallback.finished(now, true, angle);
        position = angle;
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
        fallback.finished(now, true, angle);
        encoder = true;
        fault = false;
        position = angle;
        disabled = true;
        secondsUntil(Action.USE_CANCODER);
        fallback.finished(now, true, Double.NaN);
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
        fallback.finished(now, true, Double.NaN);
        assertTrue(Double.isNaN(fallback.angleFrom(0.0)), "the difference is another one now");
        quiet(0.5);
        assertFalse(fallback.isSteeringLost());
        assertFalse(fallback.isOnMotorEncoder());

        // And it works a second time
        disabled = false;
        cancoderDies();
        assertEquals(0.52, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021);
        quiet(0.3);
        assertTrue(fallback.isChanging(), "waits for the IO this time too");
        fallback.finished(now, true, angle);
        position = angle;
        loop();
        assertTrue(fallback.isOnMotorEncoder());
    }

    @Test
    void aFailedWayBackIsTriedAgain() {
        onMotorEncoder();
        encoder = true;
        disabled = true;
        secondsUntil(Action.USE_CANCODER);
        fallback.finished(now, false, Double.NaN);
        loop();
        assertTrue(fallback.isSteeringLost());
        assertEquals(1.0, secondsUntil(Action.USE_CANCODER), 0.041);
    }

    /** A motor that does not answer is Module's to handle. What was known before stays. */
    @Test
    void aSilentMotorChangesNothing() {
        quiet(0.5);
        answering = false;
        cancoderDies();
        quiet(2.0);
        assertFalse(fallback.isSteeringLost());
        answering = true;
        quiet(0.3);
        answering = false;
        quiet(1.0);
        answering = true;
        assertEquals(0.52, secondsUntil(Action.USE_MOTOR_ENCODER), 0.021, "counted anew");
    }

    private enum Event {
        GOOD,
        CANCODER_SILENT,
        MAGNET_RED,
        /** Too short for a change of encoder. */
        SHORT_DROPOUT,
        MOTOR_SILENT,
        MOTOR_REBOOTS,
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
     * Every order of four things that can happen. Whatever came before: a wheel is only driven while
     * its motor knows where it points, and once all is well again it drives, on the CANcoder.
     */
    @Test
    void inEveryOrderOfFailuresAWheelIsDrivenOnlyWhenItsAngleIsReal() {
        Event[] kinds = Event.values();
        int length = 4;
        for (int order = 0; order < Math.pow(kinds.length, length); order++) {
            Event[] events = new Event[length + 3];
            events[0] = Event.GOOD;
            for (int i = 0, rest = order; i < length; i++, rest /= kinds.length) {
                events[i + 1] = kinds[rest % kinds.length];
            }
            events[length + 1] = Event.DISABLED;
            events[length + 2] = Event.GOOD;
            play(events);
        }
    }

    private static void play(Event[] events) {
        SteerFallback fallback = new SteerFallback();
        SimpleMotor motor = new SimpleMotor();
        double now = 100.0;
        double silentSince = Double.NaN;
        Action busy = Action.NONE;
        int busyLoops = 0;
        boolean nextFails = false;
        int wrongLoops = 0;
        for (int e = 0; e < events.length; e++) {
            Event event = events[e];
            String what = Arrays.toString(events) + " at " + e;
            nextFails |= event == Event.CHANGE_FAILS;
            boolean disabled =
                    event == Event.DISABLED || event == Event.DISABLED_WITH_SILENT_CANCODER;
            boolean silent =
                    event == Event.CANCODER_SILENT
                            || event == Event.SHORT_DROPOUT
                            || event == Event.DISABLED_WITH_SILENT_CANCODER;
            boolean red = event == Event.MAGNET_RED;
            int loops = event == Event.SHORT_DROPOUT ? 15 : 60;
            // The last wait at the pit must be long enough even if a change just failed
            loops = e == events.length - 2 ? 200 : loops;
            for (int i = 0; i < loops; i++) {
                now += LOOP;
                silentSince = !silent ? Double.NaN : Double.isNaN(silentSince) ? now : silentSince;
                if (busy != Action.NONE && ++busyLoops == 3) {
                    if (busy == Action.USE_MOTOR_ENCODER && !nextFails) {
                        // It is told the angle that the class worked out, right or wrong
                        double seed = fallback.angleFrom(motor.truth - motor.rotorZero);
                        motor.onOwnEncoder = true;
                        motor.rotorZero = motor.truth - seed;
                        fallback.finished(now, true, seed);
                    } else if (busy == Action.USE_CANCODER && !nextFails) {
                        motor.onOwnEncoder = false;
                        fallback.finished(now, true, Double.NaN);
                    } else {
                        fallback.finished(now, false, Double.NaN);
                    }
                    nextFails = false;
                    busy = Action.NONE;
                }
                boolean reboots = event == Event.MOTOR_REBOOTS && i == 0;
                if (reboots) {
                    motor.rotorZero = motor.truth; // its own encoder starts from zero
                }
                boolean blind = (silent || red) && !motor.onOwnEncoder;
                double said =
                        motor.onOwnEncoder ? motor.truth - motor.rotorZero : blind ? 0.0 : motor.truth;
                double target = 0.2 + 0.15 * (e % 3);
                boolean answers = event != Event.MOTOR_SILENT;
                boolean steers = answers && !blind && !disabled && busy == Action.NONE;
                double error = target - said;
                error -= Math.rint(error);
                double step = steers ? Math.max(-0.03, Math.min(0.03, error)) : 0.0;
                Action action =
                        fallback.update(
                                now,
                                new SteerFallback.Reading(
                                        answers,
                                        reboots,
                                        blind,
                                        !silent,
                                        !(now - silentSince >= 0.5),
                                        red,
                                        said,
                                        motor.truth - motor.rotorZero,
                                        step / LOOP,
                                        steers ? 40.0 * error : 0.0,
                                        target,
                                        disabled));
                motor.truth += step;
                if (action != Action.NONE) {
                    assertEquals(Action.NONE, busy, "one change at a time: " + what);
                    assertTrue(action != Action.USE_CANCODER || disabled, what);
                    busy = action;
                    busyLoops = 0;
                }

                double off = said - (motor.truth - step);
                boolean wrong = Math.abs(off - Math.rint(off)) > SteerFallback.TOLERANCE;
                boolean driven = answers && !disabled && !fallback.isSteeringLost();
                wrongLoops = driven && wrong ? wrongLoops + 1 : 0;
                assertEquals(0, wrongLoops, "driven with a made-up angle: " + what + ", loop " + i);
                assertFalse(wrong && answers && fallback.isOdometryTrusted(), "odometry: " + what);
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
