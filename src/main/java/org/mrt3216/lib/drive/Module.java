// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit TalonFX swerve template, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package org.mrt3216.lib.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.mechanisms.MotorResetMonitor;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.Units;
import org.wpilib.util.Alert;

/**
 * One swerve module. Owns its IO and logged inputs; every getter reads from the logged inputs so
 * the module behaves identically in log replay.
 */
public class Module {
    private final ModuleIO io;
    private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    private final int index;
    private final double wheelRadiusMeters;

    /**
     * Alerts are shared per module index across the whole JVM (alert IDs are global), so a test
     * can build more than one drive. [module index][drive, turn, encoder, drive reset,
     * turn reset, drive license, turn license]
     */
    private static final Alert[][] alerts = makeAlerts();

    private static Alert[][] makeAlerts() {
        Alert[][] a = new Alert[4][7];
        for (int i = 0; i < 4; i++) {
            a[i][0] =
                    new Alert(
                            "Drive/Module" + i + "/DriveDisconnected",
                            "Disconnected drive motor on module " + i + ".",
                            Alert.Level.HIGH);
            a[i][1] =
                    new Alert(
                            "Drive/Module" + i + "/TurnDisconnected",
                            "Disconnected turn motor on module "
                                    + i
                                    + ". Its wheel rolls freely until the motor answers.",
                            Alert.Level.HIGH);
            a[i][2] =
                    new Alert(
                            "Drive/Module" + i + "/EncoderDisconnected",
                            "Disconnected turn encoder on module " + i + ".",
                            Alert.Level.HIGH);
            a[i][3] =
                    new Alert(
                            "Drive/Module" + i + "/DriveReset",
                            "Drive motor on module " + i + " rebooted; its position restarted.",
                            Alert.Level.HIGH);
            a[i][4] =
                    new Alert(
                            "Drive/Module" + i + "/TurnReset",
                            "Turn motor on module " + i + " rebooted.",
                            Alert.Level.HIGH);
            a[i][5] =
                    new Alert(
                            "Drive/Module" + i + "/DriveProLicenseMissing",
                            "Drive motor on module "
                                    + i
                                    + " has no Phoenix Pro license. Without it there is no FOC: the motor is"
                                    + " weaker, or does not run in torque-current control.",
                            Alert.Level.MEDIUM);
            a[i][6] =
                    new Alert(
                            "Drive/Module" + i + "/TurnProLicenseMissing",
                            "Turn motor on module "
                                    + i
                                    + " has no Phoenix Pro license. It steers without FOC and without a fused"
                                    + " CANcoder, or not at all in torque-current control.",
                            Alert.Level.MEDIUM);
        }
        return a;
    }

    // Both motors count as homed from boot: a later reboot restarts their position. Log and alert only.
    private final MotorResetMonitor driveReset = new MotorResetMonitor();
    private final MotorResetMonitor turnReset = new MotorResetMonitor();

    private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

    public Module(
            ModuleIO io,
            int index,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                    constants) {
        this.io = io;
        this.index = index;
        this.wheelRadiusMeters = constants.WheelRadius;
        driveReset.markHomed();
        turnReset.markHomed();
    }

    /** Reads and logs inputs. Call with the odometry lock held. */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Drive/Module" + index, inputs);
        String name = "Drive/Module" + index;
        MatchSummary summary = MatchSummary.shared();
        summary.recordConnection(name + "/Drive", inputs.driveConnected);
        summary.recordConnection(name + "/Turn", inputs.turnConnected);
        summary.recordConnection(name + "/TurnEncoder", inputs.turnEncoderConnected);
        summary.recordMotorTemperature(name + "/Drive", inputs.driveTemperatureCelsius);
        summary.recordMotorTemperature(name + "/Turn", inputs.turnTemperatureCelsius);

        // Positions for each odometry sample (all signals are sampled together)
        int sampleCount =
                Math.min(
                        inputs.odometryTimestamps.length,
                        Math.min(
                                inputs.odometryDrivePositionsRad.length,
                                inputs.odometryTurnPositions.length));
        odometryPositions = new SwerveModulePosition[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            double positionMeters = inputs.odometryDrivePositionsRad[i] * wheelRadiusMeters;
            Rotation2d angle = inputs.odometryTurnPositions[i];
            odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
        }

        alerts[index][0].set(!inputs.driveConnected);
        alerts[index][1].set(!inputs.turnConnected);
        alerts[index][2].set(!inputs.turnEncoderConnected);
        driveReset.update(inputs.driveResetOccurred);
        turnReset.update(inputs.turnResetOccurred);
        alerts[index][3].set(driveReset.positionLost());
        alerts[index][4].set(turnReset.positionLost());
        alerts[index][5].set(inputs.driveProLicenseMissing);
        alerts[index][6].set(inputs.turnProLicenseMissing);
    }

    /** Supply (battery side) current of the drive motor, amps, from the logged inputs. */
    public double getDriveSupplyCurrentAmps() {
        return inputs.driveSupplyCurrentAmps;
    }

    /** Supply (battery side) current of the turn motor, amps, from the logged inputs. */
    public double getTurnSupplyCurrentAmps() {
        return inputs.turnSupplyCurrentAmps;
    }

    /**
     * Runs the module at the given setpoint. A module whose turn motor or turn encoder does not
     * answer points wherever it was left, so driving its wheel would push the robot the wrong way: the
     * wheel rolls freely instead, until both answer again.
     *
     * @return the optimized, cosine-scaled setpoint actually sent to the motors
     */
    public SwerveModuleVelocity runSetpoint(SwerveModuleVelocity setpoint) {
        SwerveModuleVelocity optimized =
                setpoint.optimize(getAngle()).cosineScale(inputs.turnPosition);
        io.setTurnPosition(optimized.angle);
        if (!canSteer()) {
            io.coastDrive();
            return new SwerveModuleVelocity(0.0, optimized.angle);
        }
        io.setDriveVelocity(optimized.velocity / wheelRadiusMeters);
        return optimized;
    }

    /**
     * In simulation a turn motor without its encoder says that the wheel is at 0 and stops steering. No
     * real robot has shown yet what it does. A silent turn motor's last speed stays frozen, and would keep
     * driving a stopped wheel. An encoder that answers with a wrong angle is left out on purpose, to keep
     * this simple.
     */
    private boolean canSteer() {
        return inputs.turnConnected && inputs.turnEncoderConnected && inputs.turnFeedbackFresh;
    }

    /** Runs the drive motor open loop while holding the module at zero degrees. */
    public void runCharacterization(double output) {
        io.setTurnPosition(Rotation2d.ZERO);
        if (!canSteer()) {
            io.coastDrive();
            return;
        }
        io.setDriveOpenLoop(output);
    }

    /** Disables all outputs to motors. */
    public void stop() {
        io.setDriveOpenLoop(0.0);
        io.setTurnOpenLoop(0.0);
    }

    /** Current turn angle of the module. */
    public Rotation2d getAngle() {
        return inputs.turnPosition;
    }

    /** Current drive position in meters. */
    public double getPositionMeters() {
        return inputs.drivePositionRad * wheelRadiusMeters;
    }

    /** Current drive velocity in meters per second. */
    public double getVelocityMetersPerSec() {
        return inputs.driveVelocityRadPerSec * wheelRadiusMeters;
    }

    /** Module position (turn angle and drive distance). */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getPositionMeters(), getAngle());
    }

    /** Module velocity (turn angle and drive velocity). */
    public SwerveModuleVelocity getVelocity() {
        return new SwerveModuleVelocity(getVelocityMetersPerSec(), getAngle());
    }

    /**
     * Whether {@link #getVelocity} is what the module does now. A motor that stops answering keeps its
     * last speed and angle for good.
     */
    boolean isVelocityValid() {
        int samples = inputs.odometryValid.length;
        return inputs.driveConnected
                && inputs.turnConnected
                && (samples == 0 || inputs.odometryValid[samples - 1]) // knows it before the debounce does
                && Double.isFinite(inputs.driveVelocityRadPerSec)
                && Double.isFinite(inputs.turnPosition.getRadians());
    }

    /** Module positions received this cycle, one per odometry sample. */
    public SwerveModulePosition[] getOdometryPositions() {
        return odometryPositions;
    }

    /**
     * Whether both motors' positions were arriving when an odometry sample of this cycle was taken
     * (see {@link OdometryGuard}).
     */
    public boolean isOdometryValid(int sample) {
        return sample >= inputs.odometryValid.length || inputs.odometryValid[sample];
    }

    /** Timestamps of the odometry samples received this cycle. */
    public double[] getOdometryTimestamps() {
        return inputs.odometryTimestamps;
    }

    /**
     * Why a characterization cannot count this module's wheel in this loop, or null when it can. A
     * module that cannot steer counts too: its wheel is not driven.
     */
    String wheelFault() {
        if (!inputs.driveConnected) {
            return "drive motor disconnected";
        }
        if (inputs.driveResetOccurred) {
            return "drive motor rebooted";
        }
        if (!inputs.turnConnected) {
            return "turn motor disconnected";
        }
        if (!inputs.turnEncoderConnected) {
            return "turn encoder disconnected";
        }
        return null;
    }

    /** Drive position in radians, for wheel radius characterization. */
    public double getWheelRadiusCharacterizationPosition() {
        return inputs.drivePositionRad;
    }

    /** Drive velocity in rotations/sec (Phoenix units), for feedforward characterization. */
    public double getFFCharacterizationVelocity() {
        return Units.radiansToRotations(inputs.driveVelocityRadPerSec);
    }
}
