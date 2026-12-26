// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

/**
 * Decides what one module does when its steer CANcoder dies.
 *
 * <p>Normally the steer motor gets its angle from the CANcoder. When that goes silent, or its magnet
 * is out of range, the simulated motor reports angle 0 and stops steering, while it still answers.
 * Then:
 *
 * <ol>
 *   <li>As soon as steering is really lost ({@link #isSteeringLost()}) the wheel rolls freely, and
 *       the steer motor is told to do nothing: it would steer by a wrong angle.
 *   <li>After half a second the steer motor moves to its own encoder, and all four wheels drive
 *       again. While the CANcoder was good this class learned how the two differ, so the angle is
 *       known.
 *   <li>It moves back once the robot is disabled and the CANcoder is good.
 * </ol>
 *
 * <p>The motor is never given the wheel's angle ({@code setPosition}). A wheel that is pushed while
 * the message is on its way, or a try that worked but whose reply got lost, would leave it with a
 * wrong zero that nothing can tell from a right one. Its own encoder keeps counting instead, through
 * the change too, and the difference is added on this side ({@link #motorShift()}).
 *
 * <p>The motor's fault alone is never enough. CTRE does not say what a real motor on FusedCANcoder
 * does: it may steer on with the fault set, and that wheel must not be given up. Steering counts as
 * lost when the reported angle left the motor's own encoder, fault or not (the fault can be a few
 * loops late), or when the fault is on and the motor does nothing while the wheel is well off its
 * target. A new or first difference is accepted only while a good CANcoder says the same angle as the
 * motor: a made-up angle can stay for long before the fault comes.
 *
 * <p>The rule for every loop: a wheel is driven only while its steer motor is heard and something shows
 * that its angle is right. A silent motor may not have heard the last target either, so its wheel rolls
 * freely, whatever the CANcoder says; one that rebooted must send a message after that. When only its
 * own encoder or its fault cannot be read, a good CANcoder must agree with the motor. Once the motor
 * steers by its own encoder, it is that encoder alone, so it must be heard in every loop. After a
 * silence, or a step over a stalled robot loop that does not fit its speed, the wheel then waits a moment
 * longer: the motor may have rebooted and count from somewhere else, and the report of that can still be
 * on its way.
 *
 * <p>Known limit: a made-up angle within 18 degrees of the real one is not seen by itself. The wheel
 * then steers that far off until the fault or the idle motor gives it away.
 *
 * <p>Known limit: a motor that reboots on its own encoder, and reports that more than a quarter second
 * after its first new angle, drives its wheel by a wrong angle until the report. A reboot without 0.1 s of
 * silence is only seen by its report.
 *
 * <p>Pure: no clock or hardware, so it is unit tested. {@link ModuleIOTalonFX} feeds it and does what
 * it asks. Angles are in module rotations and count on past one turn.
 */
final class SteerFallback {
    /** What the IO must start now. It reports the end with {@link #finished}. */
    enum Action {
        NONE,
        /** Change the motor to its own encoder. */
        USE_MOTOR_ENCODER,
        /** Change the motor back to the CANcoder. */
        USE_CANCODER
    }

    private enum Mode {
        CANCODER,
        TO_MOTOR,
        MOTOR,
        /** The motor's angle is not known, and will not be until it is back on the CANcoder. */
        NO_ANGLE,
        TO_CANCODER
    }

    /**
     * One loop's measurements.
     *
     * @param motorAnswering whether the steer motor's angle, speed and voltage are arriving
     * @param checksAnswering whether the motor's own encoder and its fault are arriving too
     * @param motorReset whether the steer motor reported a reboot
     * @param sensorFault the motor's own report that its remote sensor gives no valid data
     * @param encoderAnswering whether the CANcoder answers, with a recent angle
     * @param magnetBad whether the CANcoder says its magnet is out of range
     * @param encoderAngle the wheel's angle as the CANcoder itself says it, within one turn
     * @param position the angle the motor reports and steers by
     * @param positionTime when the message with that angle came, seconds on any steady clock
     * @param rotor the motor's own encoder divided by the steer ratio
     * @param velocity steer speed, rotations per second
     * @param volts what the motor applies
     * @param target the angle last asked for, or NaN when none is
     * @param disabled whether the robot is disabled
     */
    record Reading(
            boolean motorAnswering,
            boolean checksAnswering,
            boolean motorReset,
            boolean sensorFault,
            boolean encoderAnswering,
            boolean magnetBad,
            double encoderAngle,
            double position,
            double positionTime,
            double rotor,
            double velocity,
            double volts,
            double target,
            boolean disabled) {
        /** Whether all it takes to judge the motor's angle could be read. */
        boolean readable() {
            return motorAnswering && checksAnswering;
        }

        boolean encoderGood() {
            return encoderAnswering && !magnetBad;
        }

        /** Whether a good CANcoder says the same angle as the motor, whole turns aside. */
        boolean encoderAgrees(double tolerance) {
            double apart = position - encoderAngle;
            return encoderGood() && Math.abs(apart - Math.rint(apart)) <= tolerance + skew();
        }

        /** Whether the motor reports the angle of its own encoder. */
        boolean onOwnEncoder() {
            return Math.abs(position - rotor) < TOLERANCE + skew();
        }

        /** At speed the readings are not of one moment. */
        double skew() {
            return Math.abs(velocity) * SKEW_SECS;
        }
    }

    /** How long the CANcoder must be gone before the motor changes encoder. Short dropouts heal alone. */
    static final double SWITCH_AFTER_SECS = 0.5;

    /** The two encoders must differ by the same amount this long before the difference is used. */
    static final double LEARN_SECS = 0.25;

    /**
     * After a change to its own encoder, the motor has this long to report that one's angle, else the
     * wheel is given up. Usually it takes three loops. Long on purpose: a robot loop that stalls just then
     * must not cost the wheel, and waiting costs nothing, as the wheel rolls freely.
     */
    static final double CONFIRM_SECS = 1.0;

    /** After the change back to the CANcoder, the motor's angle is not used for this long. */
    static final double SETTLE_SECS = 0.25;

    /** The CANcoder must be good this long, on a disabled robot, before the motor goes back to it. */
    static final double RETURN_AFTER_SECS = 1.0;

    /** An off-target motor must do nothing this long: the target may have changed just now. */
    static final double IDLE_SECS = 0.1;

    /** Angles farther apart than this (18 degrees) differ. Well above gear play. */
    static final double TOLERANCE = 0.05;

    /**
     * After a robot loop longer than this a reboot may have gone by unseen, so the motor's step is checked.
     * Never at other times: with messages missing while it steers hard, good steps don't fit their speed.
     */
    static final double STALL_SECS = 0.1;

    /** The report of a reboot has this long to come after the first message with the new count. */
    static final double REPORT_SECS = 0.25;

    /** At speed the two readings may be this much apart in time. RemoteCANcoder lags the most. */
    private static final double SKEW_SECS = 0.04;

    /** The difference is learned only below this steer speed, where that lag does not matter. */
    private static final double LEARN_MAX_SPEED = 0.5;

    /** Nothing is learned unless the CANcoder and the motor are this close (7 degrees). */
    private static final double LEARN_AGREE = 0.02;

    /**
     * New messages in a row that must show the motor on its own encoder after a change to it. One alone
     * could have been on its way, and could fit by chance.
     */
    static final int CONFIRM_MESSAGES = 3;

    /** While learning, the difference may move no more than this. */
    private static final double LEARN_TOLERANCE = 0.01;

    /** Share of a new difference taken over per loop: one made-up angle hardly moves it. */
    private static final double LEARN_GAIN = 0.02;

    private static final double IDLE_VOLTS = 0.25;

    private Mode mode = Mode.CANCODER;
    private double offset = Double.NaN; // angle minus the motor's own encoder; NaN = not known
    private int countStart = 0;
    private double candidate = Double.NaN;
    private double candidateSince;
    private double deadSince = Double.NaN;
    private double idleSince = Double.NaN;
    private double goodSince = Double.NaN;
    private double settleBy = Double.NaN;
    private boolean resetWhileChanging = false;
    private double lastBeforeReset = Double.NaN; // the time of a message that can be from before a reboot
    private double maybeRebootedAt = Double.NEGATIVE_INFINITY;
    private double lastRotor = Double.NaN;
    private double lastVelocity = Double.NaN;
    private double changedAt = Double.NaN; // on the clock of Reading.positionTime
    private double lastPositionTime = Double.NaN;
    private int confirmed = 0;
    private double lastUpdate = Double.NaN;
    private boolean lost = false;
    private boolean unchecked = false; // cannot be judged now, and nothing says that all is well
    private boolean trusted = true;
    private boolean lastTrusted = true;

    /** Call once per loop. */
    Action update(double now, Reading r) {
        lastTrusted = trusted;
        double dt = now - lastUpdate;
        lastUpdate = now;
        unchecked = false;
        if (!r.readable()) {
            maybeRebootedAt = now;
        } else {
            // A reboot takes longer than this, so between two loops closer together there was none
            boolean stalled = dt > STALL_SECS;
            double step = r.rotor() - lastRotor;
            double least = Math.min(r.velocity(), lastVelocity) * dt - TOLERANCE;
            double most = Math.max(r.velocity(), lastVelocity) * dt + TOLERANCE;
            if (stalled && (step < least || step > most)) {
                maybeRebootedAt = now;
            }
            lastRotor = r.rotor();
            lastVelocity = r.velocity();
        }
        if (r.motorReset()) {
            // Its own encoder restarted from somewhere else.
            forgetOffset();
            candidate = Double.NaN;
            lastBeforeReset = r.positionTime();
            if (mode == Mode.TO_MOTOR && Double.isNaN(settleBy)) {
                resetWhileChanging = true; // the IO is still busy: wait for finished()
            } else if (mode == Mode.TO_MOTOR || mode == Mode.MOTOR) {
                mode = Mode.NO_ANGLE;
            }
        }
        if (!r.encoderGood() || !r.disabled()) {
            goodSince = Double.NaN;
        } else if (Double.isNaN(goodSince)) {
            goodSince = now;
        }

        if (mode == Mode.TO_CANCODER && now >= settleBy && r.positionTime() > changedAt) {
            mode = Mode.CANCODER;
        }
        switch (mode) {
            case CANCODER -> {
                return onCancoder(now, dt, r);
            }
            case TO_MOTOR -> {
                if (!Double.isNaN(settleBy)) {
                    // It steers by its own encoder once it reports that one's angle
                    if (r.readable()
                            && r.positionTime() > changedAt
                            && r.positionTime() != lastPositionTime) {
                        confirmed = r.onOwnEncoder() ? confirmed + 1 : 0;
                        lastPositionTime = r.positionTime();
                    }
                    if (confirmed >= CONFIRM_MESSAGES) {
                        mode = Mode.MOTOR;
                    } else if (now > settleBy) {
                        mode = Mode.NO_ANGLE;
                        forgetOffset();
                    }
                }
            }
            case MOTOR, NO_ANGLE -> {
                if (now - goodSince >= RETURN_AFTER_SECS) {
                    mode = Mode.TO_CANCODER;
                    settleBy = Double.NaN;
                    lost = true;
                    trusted = false;
                    return Action.USE_CANCODER;
                }
            }
            case TO_CANCODER -> {}
        }
        lost = mode != Mode.MOTOR && mode != Mode.CANCODER;
        if (mode == Mode.MOTOR) {
            // No CANcoder to ask here, so without its own encoder nothing shows that the angle is right.
            // Every loop in which that is not heard starts the wait anew: a silent motor never gets to drive
            boolean heardForLongEnough = now - maybeRebootedAt >= REPORT_SECS;
            boolean angleIsRight = r.onOwnEncoder() && heardForLongEnough;
            unchecked = !angleIsRight;
        }
        trusted = !lost && !unchecked;
        return Action.NONE;
    }

    private Action onCancoder(double now, double dt, Reading r) {
        boolean encoderGood = r.encoderGood();
        boolean heard = r.motorAnswering() && r.positionTime() != lastBeforeReset;
        if (!heard || !r.checksAnswering()) {
            idleSince = Double.NaN;
            candidate = Double.NaN;
            deadSince += dt; // the half second waits, it does not start anew
            unchecked = !heard || !r.encoderAgrees(TOLERANCE);
            trusted = !lost && !unchecked;
            return Action.NONE;
        }

        boolean known = !Double.isNaN(offset);
        double difference = r.position() - r.rotor();
        boolean left = known && Math.abs(difference - offset) > TOLERANCE + r.skew();

        if (r.sensorFault() || !r.encoderAgrees(LEARN_AGREE)) {
            candidate = Double.NaN;
        } else if (!left && known) {
            candidate = Double.NaN;
            if (Math.abs(r.velocity()) < LEARN_MAX_SPEED) {
                offset += LEARN_GAIN * (difference - offset);
            }
        } else if (Double.isNaN(candidate)
                || Math.abs(difference - candidate) > LEARN_TOLERANCE
                || Math.abs(r.velocity()) >= LEARN_MAX_SPEED) {
            candidate = difference;
            candidateSince = now;
        } else if (now - candidateSince >= LEARN_SECS) {
            // First time, or the motor took its angle from the CANcoder again, which confirms it.
            forgetOffset();
            offset = difference;
            candidate = Double.NaN;
            known = true;
            left = false;
        }

        double angle = known ? r.rotor() + offset : r.position();
        double error = r.target() - angle; // NaN without a target: never off target
        boolean idle =
                !r.disabled()
                        && Math.abs(r.volts()) < IDLE_VOLTS
                        && Math.abs(error - Math.rint(error)) > TOLERANCE;
        if (!idle) {
            idleSince = Double.NaN;
        } else if (Double.isNaN(idleSince)) {
            idleSince = now;
        }
        boolean doesNothing = now - idleSince >= IDLE_SECS;

        if (!known) {
            // Never had a good angle: dead from the start.
            lost = r.sensorFault() || !r.encoderAgrees(TOLERANCE);
        } else if (r.sensorFault()) {
            // Once lost, lost until the fault is gone: near its target an idle motor looks fine.
            lost = lost || left || doesNothing;
        } else {
            // The angle can jump some loops before the fault arrives. Do not drive on it until then.
            lost = left;
        }
        trusted = !lost;

        // SyncCANcoder raises no fault: a wrong angle without a CANcoder counts as well
        if (!r.sensorFault() && !(lost && !encoderGood)) {
            deadSince = Double.NaN;
        } else if (Double.isNaN(deadSince)) {
            deadSince = now;
        }
        if (lost && known && !encoderGood && now - deadSince >= SWITCH_AFTER_SECS) {
            mode = Mode.TO_MOTOR;
            settleBy = Double.NaN;
            resetWhileChanging = false;
            trusted = false;
            return Action.USE_MOTOR_ENCODER;
        }
        return Action.NONE;
    }

    /**
     * Reports that the action last returned is done.
     *
     * @param worked whether the motor confirmed it
     * @param confirmedAt when, on the clock of {@link Reading#positionTime}
     */
    void finished(double now, boolean worked, double confirmedAt) {
        changedAt = confirmedAt;
        lastPositionTime = Double.NaN;
        confirmed = 0;
        if (mode == Mode.TO_MOTOR) {
            settleBy = now + CONFIRM_SECS;
            if (!worked || resetWhileChanging) {
                mode = Mode.NO_ANGLE;
                forgetOffset();
            }
        } else if (mode == Mode.TO_CANCODER) {
            goodSince = Double.NaN;
            // The motor's next message or two can still hold the angle of its own encoder
            settleBy = now + SETTLE_SECS;
            mode = worked ? Mode.TO_CANCODER : Mode.NO_ANGLE;
            forgetOffset();
            candidate = Double.NaN;
        }
    }

    /** The motor counts its angle from a new start, maybe other whole turns, so the difference changed. */
    private void forgetOffset() {
        offset = Double.NaN;
        countStart++;
    }

    /**
     * Which start the motor counts its angle from: another number after a reboot or a change of encoder.
     * Whole turns between two angles are turns of the wheel only while this stays the same.
     */
    int countStart() {
        return countStart;
    }

    /** The module angle for a reading of the motor's own encoder; NaN when it is not known. */
    double angleFrom(double rotorRotations) {
        return rotorRotations + offset;
    }

    /**
     * What to add to the angle the motor reports to get the module's, and to take off an angle it is
     * asked for: zero on the CANcoder.
     */
    double motorShift() {
        return mode == Mode.MOTOR ? offset : 0.0;
    }

    /**
     * The motor cannot point its wheel, or nobody knows where the wheel points. Do not drive the wheel
     * and do not ask the motor for an angle.
     */
    boolean isSteeringLost() {
        return lost || unchecked;
    }

    /** Whether this loop's odometry samples may be used. The oldest can be from the loop before. */
    boolean isOdometryTrusted() {
        return trusted && lastTrusted;
    }

    /** The motor steers by its own encoder. */
    boolean isOnMotorEncoder() {
        return mode == Mode.MOTOR;
    }

    /** The motor is changing encoder: its angle is about to jump. */
    boolean isChanging() {
        return mode == Mode.TO_MOTOR || mode == Mode.TO_CANCODER;
    }
}
