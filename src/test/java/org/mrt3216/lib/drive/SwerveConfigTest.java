// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.pathplanner.lib.config.RobotConfig;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;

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

    /** A robot longer than wide, with its back right module farther out than the others. */
    private static SwerveConfig robot() {
        return new SwerveConfig(
                null, 0, null, moduleAt(0.4, 0.3), moduleAt(0.4, -0.3), moduleAt(-0.4, 0.3), moduleAt(-1.2, -0.9),
                5.0, 250.0, true, 52.0, 6.5, 1.3, DCMotor.getKrakenX60Foc(1), null, null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            moduleAt(double x, double y) {
        var m = module(0.051);
        m.LocationX = x;
        m.LocationY = y;
        m.DriveMotorGearRatio = 6.0;
        m.SteerMotorGearRatio = 20.0;
        m.SlipCurrent = 80.0;
        return m;
    }

    /** The kinematics, the odometry and the module numbers in the log all count on this order. */
    @Test
    void modulesAreInTheOrderFrontLeftFrontRightBackLeftBackRight() {
        SwerveConfig robot = robot();
        assertEquals(
                List.of(robot.frontLeft(), robot.frontRight(), robot.backLeft(), robot.backRight()),
                robot.modules());
        assertArrayEquals(CORNERS, robot.moduleTranslations());
    }

    private static final Translation2d[] CORNERS = {
        new Translation2d(0.4, 0.3),
        new Translation2d(0.4, -0.3),
        new Translation2d(-0.4, 0.3),
        new Translation2d(-1.2, -0.9)
    };

    /** The farthest wheel is the fastest one in a spin, wherever it is in the list. */
    @Test
    void theFarthestModuleSetsTheSpinSpeed() {
        SwerveConfig robot = robot();
        assertEquals(1.5, robot.driveBaseRadiusMeters(), 1e-9);
        assertEquals(5.0 / 1.5, robot.maxAngularSpeedRadPerSec(), 1e-9);
        SwerveConfig turnedRound =
                new SwerveConfig(
                        null, 0, null, robot.backRight(), robot.backLeft(), robot.frontRight(), robot.frontLeft(),
                        5.0, 250.0, true, 52.0, 6.5, 1.3, null, null, null);
        assertEquals(1.5, turnedRound.driveBaseRadiusMeters(), 1e-9);
    }

    @Test
    void pathPlannerGetsThisRobotsNumbers() {
        RobotConfig path = robot().pathPlannerConfig();
        assertEquals(52.0, path.massKG);
        assertEquals(6.5, path.MOI);
        assertArrayEquals(CORNERS, path.moduleLocations);
        assertEquals(0.051, path.moduleConfig.wheelRadiusMeters);
        assertEquals(5.0, path.moduleConfig.maxDriveVelocityMPS);
        assertEquals(1.3, path.moduleConfig.wheelCOF);
        assertEquals(80.0, path.moduleConfig.driveCurrentLimit, "one motor per wheel");
        // Behind the 6:1 drive gears.
        assertEquals(DCMotor.getKrakenX60Foc(1).freeSpeed / 6.0, path.moduleConfig.driveMotor.freeSpeed, 1e-6);
    }
}
