// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.ControllerUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/** Teleop drive and drivetrain characterization commands shared by every swerve robot. */
public final class DriveCommands {
    /**
     * Tuning for the teleop drive commands.
     *
     * @param deadband stick deadband, 0 to 1
     * @param angleKp heading controller P gain (rad/s per rad)
     * @param angleKd heading controller D gain
     * @param angleMaxVelocity heading profile max velocity (rad/s)
     * @param angleMaxAcceleration heading profile max acceleration (rad/s^2)
     */
    public record TeleopConfig(
            double deadband,
            double angleKp,
            double angleKd,
            double angleMaxVelocity,
            double angleMaxAcceleration) {
        /** Values from the AdvantageKit template; a sensible start for most robots. */
        public static TeleopConfig defaults() {
            return new TeleopConfig(0.1, 5.0, 0.4, 8.0, 20.0);
        }
    }

    private static final double FF_START_DELAY = 2.0; // seconds
    private static final double FF_RAMP_RATE = 0.1; // volts per second
    private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // rad/s
    private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // rad/s^2
    // Least gyro rotation for a wheel-radius result: less is mostly noise.
    static final double WHEEL_RADIUS_MIN_GYRO_DELTA = Math.PI; // rad, half a turn

    // A wheel this far from the others, as a part of their travel, spoils a characterization.
    private static final double WHEEL_TRAVEL_TOLERANCE = 0.25;
    private static final String[] MODULE_NAMES = {"front left", "front right", "back left", "back right"};
    private static final Alert feedforwardOutputTypeAlert =
            new Alert(
                    "Drive/FeedforwardNeedsVoltage",
                    "Drive FF characterization not run: it measures volts, and the drive motors use"
                            + " TorqueCurrentFOC, which takes amps.",
                    Alert.Level.HIGH);

    private DriveCommands() {}

    /** Converts velocities as the driver sees the field (+x = away from them) and drives. */
    private static void driveFieldRelative(SwerveDrive drive, ChassisVelocities driverVelocities) {
        // Drivers stand at their own alliance wall, so "forward" depends on the alliance.
        Rotation2d heading = drive.getRotation().minus(AllianceFlipUtil.awayFromDrivers());
        drive.runVelocity(driverVelocities.toRobotRelative(heading));
    }

    /**
     * Field-relative drive with two sticks: left stick translates, right stick rotates.
     *
     * @param xSupplier forward axis (+ = away from driver)
     * @param ySupplier left axis (+ = left)
     * @param omegaSupplier rotation axis (+ = counterclockwise)
     */
    public static Command joystickDrive(
            SwerveDrive drive,
            TeleopConfig config,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier omegaSupplier) {
        return Commands.run(
                () -> {
                    Translation2d linear =
                            ControllerUtil.linearVelocityFromSticks(
                                    xSupplier.getAsDouble(), ySupplier.getAsDouble(), config.deadband());
                    double omega =
                            ControllerUtil.shapeRotation(omegaSupplier.getAsDouble(), config.deadband());
                    driveFieldRelative(
                            drive,
                            new ChassisVelocities(
                                    linear.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                                    linear.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                                    omega * drive.getMaxAngularSpeedRadPerSec()));
                },
                drive);
    }

    /**
     * Field-relative drive where a profiled PID holds the heading. Use for snapping to an angle,
     * facing a target, or absolute-heading control.
     *
     * @param rotationSupplier desired field heading (see {@link org.mrt3216.lib.util.FieldFrame})
     */
    public static Command joystickDriveAtAngle(
            SwerveDrive drive,
            TeleopConfig config,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            Supplier<Rotation2d> rotationSupplier) {
        ProfiledPIDController angleController =
                new ProfiledPIDController(
                        config.angleKp(),
                        0.0,
                        config.angleKd(),
                        new TrapezoidProfile.Constraints(
                                config.angleMaxVelocity(), config.angleMaxAcceleration()));
        angleController.enableContinuousInput(-Math.PI, Math.PI);

        return Commands.run(
                        () -> {
                            Translation2d linear =
                                    ControllerUtil.linearVelocityFromSticks(
                                            xSupplier.getAsDouble(), ySupplier.getAsDouble(), config.deadband());
                            double omega =
                                    angleController.calculate(
                                            drive.getRotation().getRadians(), rotationSupplier.get().getRadians());
                            driveFieldRelative(
                                    drive,
                                    new ChassisVelocities(
                                            linear.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                                            linear.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                                            omega));
                        },
                        drive)
                .beforeStarting(() -> angleController.reset(drive.getRotation().getRadians()));
    }

    /**
     * Field-relative drive that keeps the robot facing a point on the field (e.g. a goal).
     *
     * @param targetSupplier the field point to face, already alliance-flipped
     */
    public static Command joystickDriveFacingPoint(
            SwerveDrive drive,
            TeleopConfig config,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            Supplier<Translation2d> targetSupplier) {
        return joystickDriveAtAngle(
                drive,
                config,
                xSupplier,
                ySupplier,
                () -> {
                    Translation2d toTarget =
                            targetSupplier.get().minus(drive.getPose().getTranslation());
                    return new Rotation2d(Math.atan2(toTarget.getY(), toTarget.getX()));
                });
    }

    /** Rounds a heading to the nearest 45 degrees. */
    public static Rotation2d snap45(Rotation2d rotation) {
        return Rotation2d.fromDegrees(Math.round(rotation.getDegrees() / 45.0) * 45.0);
    }

    /**
     * Measures drive kS and kV by ramping voltage. Voltage control only: with a TorqueCurrentFOC
     * drive the command raises an alert and ends without moving. Results print to the console and
     * log to {@code Characterization/Drive} when the command is cancelled; cancelling before there
     * is enough data prints why instead of NaN. No result either when a wheel was not answering or
     * rebooted during the ramp, or turned much less or more than the others.
     */
    public static Command feedforwardCharacterization(SwerveDrive drive) {
        List<Double> velocitySamples = new LinkedList<>();
        List<Double> voltageSamples = new LinkedList<>();
        Timer timer = new Timer();
        WheelCheck wheels = new WheelCheck();

        Command ramp = Commands.sequence(
                        // Reset at the start of every run: the lists outlive one scheduling.
                        Commands.runOnce(
                                () -> {
                                    velocitySamples.clear();
                                    voltageSamples.clear();
                                    wheels.reset();
                                }),
                        // Let the modules turn to zero first
                        Commands.run(() -> drive.runCharacterization(0.0), drive).withTimeout(FF_START_DELAY),
                        Commands.runOnce(timer::restart),
                        Commands.run(
                                () -> {
                                    double voltage = timer.get() * FF_RAMP_RATE;
                                    drive.runCharacterization(voltage);
                                    velocitySamples.add(drive.getFFCharacterizationVelocity());
                                    voltageSamples.add(voltage);
                                    wheels.recordFaults(drive);
                                    SwerveModuleVelocity[] measured = drive.getModuleVelocities();
                                    for (int i = 0; i < 4; i++) {
                                        wheels.travel[i] += Math.abs(measured[i].velocity);
                                    }
                                },
                                drive))
                // On the whole sequence, so cancelling during the settle delay still reports.
                .finallyDo(() -> reportFeedforward(velocitySamples, voltageSamples, wheels));

        return Commands.either(
                Commands.runOnce(DriveCommands::refuseTorqueCurrent, drive),
                ramp,
                () -> usesTorqueCurrent(drive.getConfig()));
    }

    private static boolean usesTorqueCurrent(SwerveConfig config) {
        return Stream.of(config.frontLeft(), config.frontRight(), config.backLeft(), config.backRight())
                .anyMatch(module -> module.DriveMotorClosedLoopOutput == ClosedLoopOutputType.TorqueCurrentFOC);
    }

    private static void refuseTorqueCurrent() {
        feedforwardOutputTypeAlert.set(true);
        System.out.println(
                "********** Drive FF Characterization: not run. It measures volts, and the drive motors "
                        + "use TorqueCurrentFOC, which takes amps **********");
    }

    /**
     * Least-squares fit of voltage = kS + kV * velocity.
     *
     * @return {kS, kV}, or null when the samples cannot give a fit (fewer than two, or every
     *     velocity the same, as when the wheels never moved)
     */
    static double[] fitFeedforward(List<Double> velocities, List<Double> voltages) {
        int n = velocities.size();
        if (n < 2) {
            return null;
        }
        double sumX = 0.0;
        double sumY = 0.0;
        double sumXY = 0.0;
        double sumX2 = 0.0;
        for (int i = 0; i < n; i++) {
            double x = velocities.get(i);
            double y = voltages.get(i);
            sumX += x;
            sumY += y;
            sumXY += x * y;
            sumX2 += x * x;
        }
        double denominator = n * sumX2 - sumX * sumX;
        // Relative to the data, so all-equal velocities fail even with rounding noise.
        if (!(denominator > 1e-9 * n * sumX2)) {
            return null;
        }
        double kS = (sumY * sumX2 - sumX * sumXY) / denominator;
        double kV = (n * sumXY - sumX * sumY) / denominator;
        if (!Double.isFinite(kS) || !Double.isFinite(kV)) {
            return null;
        }
        return new double[] {kS, kV};
    }

    private static void reportFeedforward(List<Double> velocities, List<Double> voltages, WheelCheck wheels) {
        if (velocities.isEmpty()) {
            System.out.println(
                    "********** Drive FF Characterization: no samples collected; "
                            + "let the ramp run before cancelling **********");
            return;
        }
        double[] fit = fitFeedforward(velocities, voltages);
        if (fit == null) {
            System.out.println(
                    "********** Drive FF Characterization: the drive did not speed up, so there is "
                            + "no fit; check that the robot is enabled and the wheels can turn **********");
            return;
        }
        String problem = wheels.problem();
        if (problem != null) {
            System.out.println("********** Drive FF Characterization: " + problem + "; no result **********");
            return;
        }
        NumberFormat formatter = new DecimalFormat("#0.00000");
        Logger.recordOutput("Characterization/Drive/kS", fit[0]);
        Logger.recordOutput("Characterization/Drive/kV", fit[1]);
        System.out.println("********** Drive FF Characterization Results **********");
        System.out.println("\tkS: " + formatter.format(fit[0]));
        System.out.println("\tkV: " + formatter.format(fit[1]));
    }

    /**
     * Measures the wheel radius by spinning in place and comparing gyro rotation to wheel travel.
     * Results print to the console and log to {@code Characterization/WheelRadius} when the command
     * is cancelled. Cancelling during the first second, with any yaw update taken from the wheels
     * (gyro disconnected or missing samples),
     * with wheels that did not turn, with a wheel that was not answering, rebooted or turned much
     * less or more than the others, or before the gyro has turned half a revolution prints why
     * instead.
     */
    public static Command wheelRadiusCharacterization(SwerveDrive drive) {
        SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
        WheelRadiusState state = new WheelRadiusState();
        double driveBaseRadius = drive.getConfig().driveBaseRadiusMeters();

        return Commands.parallel(
                        Commands.sequence(
                                Commands.runOnce(() -> limiter.reset(0.0)),
                                Commands.run(
                                        () ->
                                                drive.runVelocity(
                                                        new ChassisVelocities(
                                                                0.0,
                                                                0.0,
                                                                limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY))),
                                        drive)),
                        Commands.sequence(
                                // Reset at the start of every run: the state outlives one scheduling.
                                Commands.runOnce(
                                        () -> {
                                            state.sampled = false;
                                            state.gyroDelta = 0.0;
                                            state.wheels.reset();
                                        }),
                                Commands.waitSeconds(1.0),
                                Commands.runOnce(
                                        () -> {
                                            state.positions = drive.getWheelRadiusCharacterizationPositions();
                                            state.lastAngle = drive.getGyroRotation();
                                            state.gyroDelta = 0.0;
                                            state.gyroValid = drive.isGyroYawFromGyro();
                                            state.sampled = true;
                                            state.wheels.recordFaults(drive);
                                        }),
                                Commands.run(
                                        () -> {
                                            Rotation2d rotation = drive.getGyroRotation();
                                            state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                                            state.lastAngle = rotation;
                                            // Without a gyro sample, getGyroRotation integrates the wheels,
                                            // which would measure the wheels against themselves.
                                            state.gyroValid &= drive.isGyroYawFromGyro();
                                            state.wheels.recordFaults(drive);
                                        })))
                // On the whole group, so cancelling during the first second still reports.
                .finallyDo(() -> reportWheelRadius(drive, state, driveBaseRadius));
    }

    private static void reportWheelRadius(SwerveDrive drive, WheelRadiusState state, double driveBaseRadius) {
        if (!state.sampled) {
            System.out.println(
                    "********** Wheel Radius Characterization: no samples collected; let it spin "
                            + "for at least a second before cancelling **********");
            return;
        }
        if (!state.gyroValid) {
            System.out.println(
                    "********** Wheel Radius Characterization: the gyro yaw came from the wheels during "
                            + "the run (gyro disconnected or missing samples), so there is no independent "
                            + "rotation to measure against; no result **********");
            return;
        }
        double[] positions = drive.getWheelRadiusCharacterizationPositions();
        double wheelDelta = 0.0;
        for (int i = 0; i < 4; i++) {
            state.wheels.travel[i] = Math.abs(positions[i] - state.positions[i]);
            wheelDelta += state.wheels.travel[i] / 4.0;
        }
        if (!(wheelDelta > 0.0)) {
            System.out.println(
                    "********** Wheel Radius Characterization: the wheels did not move; check that "
                            + "the robot is enabled and the wheels can turn **********");
            return;
        }
        String problem = state.wheels.problem();
        if (problem != null) {
            System.out.println("********** Wheel Radius Characterization: " + problem + "; no result **********");
            return;
        }
        if (!(state.gyroDelta >= WHEEL_RADIUS_MIN_GYRO_DELTA)) {
            System.out.println(
                    "********** Wheel Radius Characterization: the gyro turned only "
                            + new DecimalFormat("#0.000").format(state.gyroDelta)
                            + " radians; let the robot turn at least half a revolution **********");
            return;
        }
        double wheelRadius = (state.gyroDelta * driveBaseRadius) / wheelDelta;

        NumberFormat formatter = new DecimalFormat("#0.000");
        Logger.recordOutput("Characterization/WheelRadius/WheelDeltaRad", wheelDelta);
        Logger.recordOutput("Characterization/WheelRadius/GyroDeltaRad", state.gyroDelta);
        Logger.recordOutput("Characterization/WheelRadius/RadiusMeters", wheelRadius);
        System.out.println("********** Wheel Radius Characterization Results **********");
        System.out.println("\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
        System.out.println("\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
        System.out.println(
                "\tWheel Radius: "
                        + formatter.format(wheelRadius)
                        + " meters, "
                        + formatter.format(Units.metersToInches(wheelRadius))
                        + " inches");
    }

    private static class WheelRadiusState {
        double[] positions = new double[4];
        Rotation2d lastAngle = Rotation2d.ZERO;
        double gyroDelta = 0.0;
        boolean sampled = false;
        boolean gyroValid = false;
        final WheelCheck wheels = new WheelCheck();
    }

    /**
     * The check both characterizations share. Both average the four wheels, so one that did not
     * answer, or did not turn with the others, makes the result wrong.
     */
    private static final class WheelCheck {
        /** The first fault seen on each wheel during the run, or null. */
        private final String[] faults = new String[4];
        /** How far each wheel went, in any unit that is the same for all four. */
        final double[] travel = new double[4];

        void reset() {
            Arrays.fill(faults, null);
            Arrays.fill(travel, 0.0);
        }

        void recordFaults(SwerveDrive drive) {
            String[] now = drive.getWheelFaults();
            for (int i = 0; i < 4; i++) {
                if (faults[i] == null) {
                    faults[i] = now[i];
                }
            }
        }

        /** What is wrong, naming each wheel, or null when all four can be used. */
        String problem() {
            List<String> problems = new ArrayList<>();
            for (int i = 0; i < 4; i++) {
                if (faults[i] != null) {
                    problems.add(moduleName(i) + ": " + faults[i] + " during the run");
                }
            }
            if (!problems.isEmpty()) {
                return String.join(", ", problems);
            }
            // The second farthest: one wheel that spins free, or two that stop, do not move it.
            double[] sorted = travel.clone();
            Arrays.sort(sorted);
            double others = sorted[2];
            for (int i = 0; i < 4; i++) {
                if (Math.abs(travel[i] - others) > WHEEL_TRAVEL_TOLERANCE * others) {
                    problems.add(
                            moduleName(i)
                                    + ": turned "
                                    + Math.round(100.0 * travel[i] / others)
                                    + "% as far as the others");
                }
            }
            return problems.isEmpty() ? null : String.join(", ", problems);
        }

        private static String moduleName(int index) {
            return "module " + index + " (" + MODULE_NAMES[index] + ")";
        }
    }
}
