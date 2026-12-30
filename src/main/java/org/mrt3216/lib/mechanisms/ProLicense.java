// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * Whether a TalonFX says that it has no Phoenix Pro license, for example a spare that was swapped in.
 * Such a motor still answers and usually still turns, so nothing else shows it. Without the license
 * (CTRE's documentation):
 *
 * <ul>
 *   <li>voltage and duty cycle control run without FOC, so the motor has less peak power;
 *   <li>torque-current control does nothing: the output stays off;
 *   <li>a fused or synced CANcoder is used as a plain remote CANcoder.
 * </ul>
 *
 * <p>A motor on a licensed CANivore counts as licensed. This class does not know whether the motor is
 * set up to use Pro; the IO that sets it up decides that.
 */
public final class ProLicense {
    private final BaseStatusSignal signal;
    private final Supplier<Optional<Boolean>> answer;
    private boolean missing = false;

    /** @param motor the motor to ask; it must be the one that the IO controls */
    public ProLicense(TalonFX motor) {
        this(motor.getIsProLicensed(false));
    }

    private ProLicense(StatusSignal<Boolean> licensed) {
        this(
                licensed,
                () ->
                        licensed.refresh(false).getStatus().isOK()
                                ? Optional.of(licensed.getValue())
                                : Optional.empty());
    }

    /** For tests, because a simulated motor always has a license: {@code answer} is what it says. */
    ProLicense(BaseStatusSignal signal, Supplier<Optional<Boolean>> answer) {
        this.signal = signal;
        this.answer = answer;
    }

    /**
     * The signal this reads. Give it an update rate before {@code optimizeBusUtilization()}, which
     * turns off every signal without one.
     */
    public BaseStatusSignal signal() {
        return signal;
    }

    /**
     * Reads the motor. A motor that is silent keeps its last answer, and one that never answered is
     * not called unlicensed: it is disconnected, which has its own alert.
     */
    public boolean isMissing() {
        answer.get().ifPresent(licensed -> missing = !licensed);
        return missing;
    }
}
