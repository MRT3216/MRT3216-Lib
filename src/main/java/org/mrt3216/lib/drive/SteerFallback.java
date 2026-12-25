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
 * target. Without a fault, and with a good CANcoder, its new angle is accepted after a moment.
 *
 * <p>Known limit: before the difference is known (the first quarter second after start-up or after
 * the motor rebooted) a made-up angle shows only once the motor's fault or the CANcoder's silence is noticed.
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
     * @param motorAnswering whether the signals of the steer motor used here are arriving
     * @param motorReset whether the steer motor reported a reboot
     * @param sensorFault the motor's own report that its remote sensor gives no valid data
     * @param encoderAnswering whether the CANcoder answers
     * @param magnetBad whether the CANcoder says its magnet is out of range
     * @param position the angle the motor reports and steers by
     * @param rotor the motor's own encoder divided by the steer ratio
     * @param velocity steer speed, rotations per second
     * @param volts what the motor applies
     * @param target the angle last asked for, or NaN when none is
     * @param disabled whether the robot is disabled
     */
    record Reading(
            boolean motorAnswering,
            boolean motorReset,
            boolean sensorFault,
            boolean encoderAnswering,
            boolean magnetBad,
            double position,
            double rotor,
            double velocity,
            double volts,
            double target,
            boolean disabled) {}

    /** How long the fault must last before the motor changes encoder. Short dropouts heal alone. */
    static final double SWITCH_AFTER_SECS = 0.5;

    /** The two encoders must differ by the same amount this long before the difference is used. */
    static final double LEARN_SECS = 0.25;

    /**
     * After a change to its own encoder, the motor has this long to report that one's angle. After the
     * change back, its angle is not used for this long.
     */
    static final double SETTLE_SECS = 0.25;

    /** The CANcoder must be good this long, on a disabled robot, before the motor goes back to it. */
    static final double RETURN_AFTER_SECS = 1.0;

    /** An off-target motor must do nothing this long: the target may have changed just now. */
    static final double IDLE_SECS = 0.1;

    /** Angles farther apart than this (18 degrees) differ. Well above gear play. */
    static final double TOLERANCE = 0.05;

    /** At speed the two readings may be this much apart in time. RemoteCANcoder lags the most. */
    private static final double SKEW_SECS = 0.04;

    /** The difference is learned only below this steer speed, where that lag does not matter. */
    private static final double LEARN_MAX_SPEED = 0.5;

    /** While learning, the difference may move no more than this. */
    private static final double LEARN_TOLERANCE = 0.01;

    /** Share of a new difference taken over per loop: one made-up angle hardly moves it. */
    private static final double LEARN_GAIN = 0.02;

    private static final double IDLE_VOLTS = 0.25;

    private Mode mode = Mode.CANCODER;
    private double offset = Double.NaN; // angle minus the motor's own encoder; NaN = not known
    private double candidate = Double.NaN;
    private double candidateSince;
    private double faultSince = Double.NaN;
    private double idleSince = Double.NaN;
    private double goodSince = Double.NaN;
    private double settleBy = Double.NaN;
    private boolean resetWhileChanging = false;
    private boolean lost = false;
    private boolean trusted = true;
    private boolean lastTrusted = true;

    /** Call once per loop. */
    Action update(double now, Reading r) {
        lastTrusted = trusted;
        if (r.motorReset()) {
            // Its own encoder restarted from somewhere else.
            offset = Double.NaN;
            candidate = Double.NaN;
            if (mode == Mode.TO_MOTOR && Double.isNaN(settleBy)) {
                resetWhileChanging = true; // the IO is still busy: wait for finished()
            } else if (mode == Mode.TO_MOTOR || mode == Mode.MOTOR) {
                mode = Mode.NO_ANGLE;
            }
        }
        boolean encoderGood = r.encoderAnswering() && !r.magnetBad();
        if (!encoderGood || !r.disabled()) {
            goodSince = Double.NaN;
        } else if (Double.isNaN(goodSince)) {
            goodSince = now;
        }

        if (mode == Mode.TO_CANCODER && now >= settleBy) {
            mode = Mode.CANCODER;
        }
        switch (mode) {
            case CANCODER -> {
                return onCancoder(now, r, encoderGood);
            }
            case TO_MOTOR -> {
                if (!Double.isNaN(settleBy)) {
                    // It steers by its own encoder once it reports that one's angle
                    if (r.motorAnswering()
                            && Math.abs(r.position() - r.rotor())
                                    < TOLERANCE + Math.abs(r.velocity()) * SKEW_SECS) {
                        mode = Mode.MOTOR;
                    } else if (now > settleBy) {
                        mode = Mode.NO_ANGLE;
                        offset = Double.NaN;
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
        trusted = !lost;
        return Action.NONE;
    }

    private Action onCancoder(double now, Reading r, boolean encoderGood) {
        if (!r.motorAnswering()) {
            // Module already handles a motor that does not answer. Judge again when it does.
            faultSince = Double.NaN;
            idleSince = Double.NaN;
            candidate = Double.NaN;
            return Action.NONE;
        }
        if (!r.sensorFault()) {
            faultSince = Double.NaN;
        } else if (Double.isNaN(faultSince)) {
            faultSince = now;
        }

        boolean known = !Double.isNaN(offset);
        double difference = r.position() - r.rotor();
        double tolerance = TOLERANCE + Math.abs(r.velocity()) * SKEW_SECS;
        boolean left = known && Math.abs(difference - offset) > tolerance;

        if (r.sensorFault() || !encoderGood) {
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
            // First time, or the motor took its angle from the CANcoder again.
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
            lost = r.sensorFault() || !encoderGood;
        } else if (r.sensorFault()) {
            // Once lost, lost until the fault is gone: near its target an idle motor looks fine.
            lost = lost || left || doesNothing;
        } else {
            // The angle can jump some loops before the fault arrives. Do not drive on it until then.
            lost = left;
        }
        trusted = !lost;

        if (lost && known && !encoderGood && now - faultSince >= SWITCH_AFTER_SECS) {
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
     */
    void finished(double now, boolean worked) {
        if (mode == Mode.TO_MOTOR) {
            settleBy = now + SETTLE_SECS;
            if (!worked || resetWhileChanging) {
                mode = Mode.NO_ANGLE;
                offset = Double.NaN;
            }
        } else if (mode == Mode.TO_CANCODER) {
            goodSince = Double.NaN;
            // The motor's next message or two can still hold the angle of its own encoder
            settleBy = now + SETTLE_SECS;
            mode = worked ? Mode.TO_CANCODER : Mode.NO_ANGLE;
            offset = Double.NaN;
            candidate = Double.NaN;
        }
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
        return lost;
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
