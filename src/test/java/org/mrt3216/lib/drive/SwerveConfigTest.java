// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;

/** {@link SwerveConfig} refuses numbers that would only fail later, on the field. */
class SwerveConfigTest {
    private static final double[] BAD = {
        Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, 0.0, -1.0
    };
    private static final String[] NAMES = {
        "maxLinearSpeedMetersPerSec",
        "odometryFrequencyHz",
        "robotMassKg",
        "robotMoiKgMetersSq",
        "wheelCof",
        "frontLeft.WheelRadius",
        "frontRight.WheelRadius",
        "backLeft.WheelRadius",
        "backRight.WheelRadius"
    };

    private static double[] good() {
        return new double[] {4.5, 250.0, 50.0, 5.0, 1.5, 0.05, 0.05, 0.05, 0.05};
    }

    /** The numbers in the order of {@link #NAMES}. */
    private static SwerveConfig config(double[] v) {
        return new SwerveConfig(
                null, 0, null, module(v[5]), module(v[6]), module(v[7]), module(v[8]), v[0], v[1], true,
                v[2], v[3], v[4], null, null, null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double wheelRadius) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.WheelRadius = wheelRadius;
        return m;
    }

    @Test
    void realNumbersAreAcceptedAsGiven() {
        SwerveConfig config = config(good());
        assertEquals(4.5, config.maxLinearSpeedMetersPerSec());
        assertEquals(0.05, config.wheelRadiusMeters());
    }

    @Test
    void eachNumberThatIsNotAboveZeroIsRefusedByName() {
        for (int i = 0; i < NAMES.length; i++) {
            for (double bad : BAD) {
                double[] values = good();
                values[i] = bad;
                String name = NAMES[i];
                var error =
                        assertThrows(
                                IllegalArgumentException.class, () -> config(values), name + " = " + bad);
                assertTrue(error.getMessage().contains(name + " "), error.getMessage());
            }
        }
    }

    @Test
    void aConfigWithoutModulesIsAllowed() {
        SwerveConfig gyroOnly =
                new SwerveConfig(
                        null, 7, null, null, null, null, null, 4.5, 250.0, true, 50.0, 5.0, 1.5, null, null,
                        null);
        assertEquals(7, gyroOnly.pigeonId());
    }
}
