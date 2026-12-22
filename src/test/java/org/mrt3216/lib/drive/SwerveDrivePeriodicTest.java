// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * {@link SwerveDrive#periodic}'s odometry replay: several samples per loop, the gyro-disconnected
 * fallback, and unequal sample counts between modules.
 *
 * <p>Alert IDs are global to a JVM, so the whole class shares one drive; each scenario first
 * flushes the module-position history at the current absolute position, then replays its samples.
 */
class SwerveDrivePeriodicTest {
    private static final double EPS = 1e-6;
    private static final double WHEEL_RADIUS = 0.05;

    /** Scripted odometry samples for one module. */
    private static final class FakeModuleIO implements ModuleIO {
        double[] timestamps = new double[] {};
        double[] drivePositionsRad = new double[] {};
        Rotation2d[] turnPositions = new Rotation2d[] {};

        /** One sample at the given absolute travel, so the drive's history catches up. */
        void flush(double meters, double t) {
            timestamps = new double[] {t};
            drivePositionsRad = new double[] {meters / WHEEL_RADIUS};
            turnPositions = new Rotation2d[] {Rotation2d.ZERO};
        }

        /** Two samples: the absolute position before and after driving {@code deltaMeters}. */
        void drive(double baseMeters, double deltaMeters, double t0, double t1, Rotation2d angle) {
            timestamps = new double[] {t0, t1};
            drivePositionsRad =
                    new double[] {baseMeters / WHEEL_RADIUS, (baseMeters + deltaMeters) / WHEEL_RADIUS};
            turnPositions = new Rotation2d[] {angle, angle};
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = true;
            inputs.turnConnected = true;
            inputs.turnEncoderConnected = true;
            inputs.odometryTimestamps = timestamps;
            inputs.odometryDrivePositionsRad = drivePositionsRad;
            inputs.odometryTurnPositions = turnPositions;
        }
    }

    /** Scripted gyro. */
    private static final class FakeGyroIO implements GyroIO {
        boolean connected = true;
        Rotation2d[] yawPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};

        @Override
        public void updateInputs(GyroIOInputs inputs) {
            inputs.connected = connected;
            inputs.yawPosition =
                    yawPositions.length > 0 ? yawPositions[yawPositions.length - 1] : Rotation2d.ZERO;
            inputs.odometryYawTimestamps = new double[yawPositions.length];
            inputs.odometryYawPositions = yawPositions;
        }
    }

    private final FakeGyroIO gyro = new FakeGyroIO();
    private final FakeModuleIO[] modules = {
        new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO(), new FakeModuleIO()
    };
    private final SwerveDrive drive =
            new SwerveDrive(config(), gyro, modules[0], modules[1], modules[2], modules[3]);

    /** Absolute wheel travel shared by every module, advanced as scenarios run. */
    private double base = 0.0;
    private double clock = 0.0;

    /** Catches the drive's history up at {@code base} and resets the estimate to the origin. */
    private void flush() {
        for (FakeModuleIO m : modules) {
            m.flush(base, clock);
        }
        gyro.yawPositions = new Rotation2d[] {Rotation2d.ZERO};
        drive.periodic();
        drive.setPose(Pose2d.ZERO);
    }

    /** Every module drives {@code deltaMeters} at wheel angle {@code angle} over two samples. */
    private void driveTwoSamples(double deltaMeters, Rotation2d angle) {
        for (FakeModuleIO m : modules) {
            m.drive(base, deltaMeters, clock, clock + 0.01, angle);
        }
        gyro.yawPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};
        drive.periodic();
        base += deltaMeters;
        clock += 0.02;
    }

    @Test
    void severalSamplesPerLoopAreAllReplayed() {
        flush();
        // Straight ahead: turn angle zero, +X travel
        driveTwoSamples(0.06, Rotation2d.ZERO);
        driveTwoSamples(0.04, Rotation2d.ZERO);
        assertEquals(0.10, drive.getPose().getX(), EPS);
        assertEquals(0.0, drive.getPose().getY(), EPS);
        assertEquals(0.0, drive.getPose().getRotation().getRadians(), EPS);
    }

    @Test
    void gyroDisconnectedFallsBackToModuleKinematics() {
        flush();
        gyro.connected = false;
        // Spinning in place: each module travels d = driveBaseRadius * theta along its own tangent.
        double theta = 0.2;
        double d = Math.hypot(0.3, 0.3) * theta;
        Rotation2d[] tangents = {
            Rotation2d.fromDegrees(135),
            Rotation2d.fromDegrees(45),
            Rotation2d.fromDegrees(-135),
            Rotation2d.fromDegrees(-45)
        };
        for (int i = 0; i < 4; i++) {
            modules[i].drive(base, d, clock, clock + 0.01, tangents[i]);
        }
        drive.periodic();
        base += d;
        clock += 0.02;
        // CCW tangents as mounted integrate to a CCW heading change even with no gyro
        assertEquals(theta, drive.getRotation().getRadians(), 1e-3);
        gyro.connected = true;
    }

    /** One loop with {@code connected} false but good yaw samples: heading stays on the gyro. */
    @Test
    void gyroBlipKeepsGyroHeading() {
        flush();
        gyro.connected = false;
        // The gyro turns while the wheels roll straight, so only the gyro can supply this heading.
        turnGyroWhileDrivingStraight(0.1, 0.2);
        gyro.connected = true;
        assertEquals(0.2, drive.getRotation().getRadians(), EPS);
        assertEquals(0.2, drive.getGyroRotation().getRadians(), EPS);

        turnGyroWhileDrivingStraight(0.3, 0.4);
        assertEquals(0.4, drive.getRotation().getRadians(), EPS);
    }

    /** The Pigeon IO's debounce turns one late frame into no disconnect at all. */
    @Test
    void lateGyroFrameIsNotCountedAsADisconnect() {
        Debouncer debounce = GyroIOPigeon2.newConnectedDebouncer();
        gyro.connected = debounce.calculate(true);
        flush();
        String before = canDisconnects();

        gyro.connected = debounce.calculate(false); // the late frame
        turnGyroWhileDrivingStraight(0.1, 0.2);
        assertTrue(drive.isGyroYawFromGyro());
        gyro.connected = debounce.calculate(true);
        turnGyroWhileDrivingStraight(0.3, 0.4);

        assertEquals(0.4, drive.getRotation().getRadians(), EPS);
        assertEquals(before, canDisconnects());
    }

    /** A dead gyro sends no samples, so heading comes from the wheels even before the debounce ends. */
    @Test
    void missingGyroSamplesFallBackToWheelsWhileStillConnected() {
        flush();
        for (FakeModuleIO m : modules) {
            m.drive(base, 0.05, clock, clock + 0.01, Rotation2d.ZERO);
        }
        gyro.yawPositions = new Rotation2d[] {};
        drive.periodic();
        base += 0.05;
        clock += 0.02;
        assertFalse(drive.isGyroYawFromGyro());
        assertEquals(0.05, drive.getPose().getX(), EPS);
    }

    /** Two samples: the wheels roll straight while the gyro reads the two given yaws. */
    private void turnGyroWhileDrivingStraight(double yaw0, double yaw1) {
        for (FakeModuleIO m : modules) {
            m.drive(base, 0.02, clock, clock + 0.01, Rotation2d.ZERO);
        }
        gyro.yawPositions =
                new Rotation2d[] {new Rotation2d(yaw0), new Rotation2d(yaw1)};
        drive.periodic();
        base += 0.02;
        clock += 0.02;
    }

    /** The shared summary's disconnect counts, as JSON. */
    private static String canDisconnects() {
        String json = MatchSummary.shared().toJson();
        int start = json.indexOf("\"canDisconnects\":");
        return json.substring(start, json.indexOf('}', start));
    }

    @Test
    void unequalSampleCountsReplayOnlyTheShortest() {
        flush();
        // Three modules report two samples, the fourth only one: just the first sample counts.
        for (int i = 0; i < 3; i++) {
            modules[i].drive(base, 0.10, clock, clock + 0.01, Rotation2d.ZERO);
        }
        modules[3].flush(base, clock);
        gyro.yawPositions = new Rotation2d[] {Rotation2d.ZERO, Rotation2d.ZERO};
        drive.periodic();
        assertEquals(0.0, drive.getPose().getX(), EPS);
        // Now the fourth module has caught up, and one more sample each replays the remaining 0.10.
        driveTwoSamples(0.10, Rotation2d.ZERO);
        assertEquals(0.10, drive.getPose().getX(), EPS);
    }

    private static SwerveConfig config() {
        return new SwerveConfig(
                null,
                0,
                null,
                module(0.3, 0.3),
                module(0.3, -0.3),
                module(-0.3, 0.3),
                module(-0.3, -0.3),
                4.0,
                250.0,
                true,
                50.0,
                5.0,
                1.5,
                null,
                null,
                null);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            module(double x, double y) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.LocationX = x;
        m.LocationY = y;
        m.WheelRadius = WHEEL_RADIUS;
        return m;
    }
}
