// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import com.ctre.phoenix6.hardware.TalonFX;
import java.lang.reflect.Field;
import java.util.Optional;

/** Takes away the license that every simulated motor has, inside an IO that was built normally. */
public final class FakeLicense {
    /** What the motor says; empty when it says nothing. */
    public Optional<Boolean> licensed = Optional.of(true);

    private final ProLicense license;

    /** @param motor any motor; only its signal's name is used */
    public FakeLicense(TalonFX motor) {
        license = new ProLicense(motor.getIsProLicensed(false), () -> licensed);
    }

    /** Puts this in the place of the real one in {@code io}. */
    public void replace(Object io, Class<?> type, String fieldName) throws Exception {
        Field field = type.getDeclaredField(fieldName);
        field.setAccessible(true);
        field.set(io, field.getType() == Optional.class ? Optional.of(license) : license);
    }
}
