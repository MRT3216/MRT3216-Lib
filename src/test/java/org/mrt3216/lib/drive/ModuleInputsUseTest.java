// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.Consumer;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.MatchSummary;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.AlertSim;
import org.wpilib.util.Alert;

/** What {@link Module} makes of its inputs: which alert, which count and which number they become. */
class ModuleInputsUseTest {
    private static final double WHEEL_RADIUS = 0.05;
    private static final int INDEX = 2;
    private static final String DRIVE_DISCONNECTED = "Disconnected drive motor on module 2.";
    private static final String TURN_DISCONNECTED =
            "Disconnected turn motor on module 2. Its wheel rolls freely until the motor answers.";
    private static final String ENCODER_DISCONNECTED = "Disconnected turn encoder on module 2.";
    private static final String DRIVE_REBOOTED =
            "Drive motor on module 2 rebooted; its position restarted.";
    private static final String TURN_REBOOTED = "Turn motor on module 2 rebooted.";

    /** Reports the inputs a test sets, and keeps what the motors are told. */
    private static final class FakeModuleIO implements ModuleIO {
        final ModuleIOInputs next = new ModuleIOInputs();
        final List<String> commands = new ArrayList<>();

        FakeModuleIO() {
            next.driveConnected = true;
            next.turnConnected = true;
            next.turnEncoderConnected = true;
        }

        @Override
        public void updateInputs(ModuleIOInputs inputs) {
            inputs.driveConnected = next.driveConnected;
            inputs.drivePositionRad = next.drivePositionRad;
            inputs.driveVelocityRadPerSec = next.driveVelocityRadPerSec;
            inputs.driveCurrentAmps = next.driveCurrentAmps;
            inputs.driveSupplyCurrentAmps = next.driveSupplyCurrentAmps;
            inputs.driveTemperatureCelsius = next.driveTemperatureCelsius;
            inputs.driveResetOccurred = next.driveResetOccurred;
            inputs.driveProLicenseMissing = next.driveProLicenseMissing;
            inputs.turnConnected = next.turnConnected;
            inputs.turnEncoderConnected = next.turnEncoderConnected;
            inputs.turnAbsolutePosition = next.turnAbsolutePosition;
            inputs.turnPosition = next.turnPosition;
            inputs.turnCurrentAmps = next.turnCurrentAmps;
            inputs.turnSupplyCurrentAmps = next.turnSupplyCurrentAmps;
            inputs.turnTemperatureCelsius = next.turnTemperatureCelsius;
            inputs.turnResetOccurred = next.turnResetOccurred;
            inputs.turnProLicenseMissing = next.turnProLicenseMissing;
            inputs.odometryValid = next.odometryValid;
            inputs.odometryTimestamps = next.odometryTimestamps;
            inputs.odometryDrivePositionsRad = next.odometryDrivePositionsRad;
            inputs.odometryTurnPositions = next.odometryTurnPositions;
        }

        @Override
        public void setDriveOpenLoop(double output) {
            commands.add("drive " + output);
        }

        @Override
        public void setTurnOpenLoop(double output) {
            commands.add("turn " + output);
        }

        @Override
        public void setDriveVelocity(double velocityRadPerSec) {
            commands.add("drive speed " + velocityRadPerSec);
        }
    }

    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize());
    }

    private final FakeModuleIO io = new FakeModuleIO();
    private final Module module = module(io);

    private static Module module(ModuleIO io) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.WheelRadius = WHEEL_RADIUS;
        return new Module(io, INDEX, m);
    }

    /** The alerts and the match summary are shared by the whole test run: start and leave them clear. */
    @BeforeEach
    @AfterEach
    void clear() {
        module(new FakeModuleIO()).periodic();
        MatchSummary.shared().reset();
    }

    private void loop(Consumer<ModuleIO.ModuleIOInputs> change) {
        change.accept(io.next);
        module.periodic();
    }

    /** The alerts now on about this swerve module. */
    private static Set<String> alerts() {
        return Arrays.stream(AlertSim.getActive())
                .map(alert -> alert.text)
                .filter(text -> text.contains(" on module " + INDEX))
                .collect(Collectors.toCollection(TreeSet::new));
    }

    @Test
    void eachDeviceThatDropsOutRaisesItsOwnAlertOnlyWhileItIsOut() {
        module.periodic();
        assertEquals(Set.of(), alerts());

        loop(in -> in.driveConnected = false);
        assertEquals(Set.of(DRIVE_DISCONNECTED), alerts());
        loop(in -> in.driveConnected = true);
        assertEquals(Set.of(), alerts());

        loop(in -> in.turnConnected = false);
        assertEquals(Set.of(TURN_DISCONNECTED), alerts());
        loop(in -> in.turnConnected = true);
        assertEquals(Set.of(), alerts());

        loop(in -> in.turnEncoderConnected = false);
        assertEquals(Set.of(ENCODER_DISCONNECTED), alerts());
        loop(in -> in.turnEncoderConnected = true);
        assertEquals(Set.of(), alerts());
    }

    /** The drivers must see these before a match, among everything else. */
    @Test
    void aLostOrRebootedDeviceIsAHighAlert() {
        module.periodic();
        loop(
                in -> {
                    in.driveConnected = false;
                    in.turnConnected = false;
                    in.turnEncoderConnected = false;
                    in.driveResetOccurred = true;
                    in.turnResetOccurred = true;
                });
        assertEquals(5, alerts().size());
        for (AlertSim.AlertInfo alert : AlertSim.getActive()) {
            if (alerts().contains(alert.text)) {
                assertEquals(Alert.Level.HIGH, alert.level, alert.text);
            }
        }
    }

    /** Nothing puts the position back, so the alert stays after the one loop that reports the reboot. */
    @Test
    void aRebootedDriveMotorRaisesItsOwnAlertAndItStays() {
        module.periodic();
        loop(in -> in.driveResetOccurred = true);
        assertEquals(Set.of(DRIVE_REBOOTED), alerts());
        loop(in -> in.driveResetOccurred = false);
        assertEquals(Set.of(DRIVE_REBOOTED), alerts());
    }

    @Test
    void aRebootedTurnMotorRaisesItsOwnAlertAndItStays() {
        module.periodic();
        loop(in -> in.turnResetOccurred = true);
        assertEquals(Set.of(TURN_REBOOTED), alerts());
        loop(in -> in.turnResetOccurred = false);
        assertEquals(Set.of(TURN_REBOOTED), alerts());
    }

    /** Such a motor still turns, so it ranks below one that is gone. */
    @Test
    void aMissingLicenseIsAMediumAlert() {
        loop(
                in -> {
                    in.driveProLicenseMissing = true;
                    in.turnProLicenseMissing = true;
                });
        assertEquals(2, alerts().size());
        for (AlertSim.AlertInfo alert : AlertSim.getActive()) {
            if (alerts().contains(alert.text)) {
                assertEquals(Alert.Level.MEDIUM, alert.level, alert.text);
            }
        }
    }

    /** An IO that reports nothing is a robot without its motors, and must not look healthy. */
    @Test
    void aModuleThatWasNeverReadCountsAsDisconnected() {
        module(new ModuleIO() {}).periodic();
        assertEquals(Set.of(DRIVE_DISCONNECTED, TURN_DISCONNECTED, ENCODER_DISCONNECTED), alerts());
    }

    @Test
    void theMatchSummaryCountsEachDevicesDropouts() {
        module.periodic();
        loop(in -> in.driveConnected = false);
        assertEquals(Set.of("Drive/Module2/Drive=1"), summary("canDisconnects"));
        loop(in -> in.turnConnected = false);
        assertEquals(Set.of("Drive/Module2/Drive=1", "Drive/Module2/Turn=1"), summary("canDisconnects"));
        loop(in -> in.turnEncoderConnected = false);
        assertEquals(
                Set.of("Drive/Module2/Drive=1", "Drive/Module2/Turn=1", "Drive/Module2/TurnEncoder=1"),
                summary("canDisconnects"));
    }

    @Test
    void theMatchSummaryKeepsEachMotorsPeakTemperature() {
        loop(
                in -> {
                    in.driveTemperatureCelsius = 71.0;
                    in.turnTemperatureCelsius = 42.0;
                });
        assertEquals(
                Set.of("Drive/Module2/Drive=71.0", "Drive/Module2/Turn=42.0"), summary("peakMotorTempCelsius"));
    }

    /** One part of the shared match summary, as {@code device=value}. */
    private static Set<String> summary(String part) {
        String json = MatchSummary.shared().toJson();
        int start = json.indexOf("\"" + part + "\":{");
        Matcher entries =
                Pattern.compile("\"(Drive/Module[^\"]*)\":([0-9.]+)")
                        .matcher(json.substring(start, json.indexOf('}', start)));
        Set<String> found = new TreeSet<>();
        while (entries.find()) {
            found.add(entries.group(1) + "=" + entries.group(2));
        }
        return found;
    }

    /** 4 radians of a wheel with a radius of 0.05 m are 0.2 m, and 2 rotations per second 4 pi radians. */
    @Test
    void distancesAndSpeedsAreTheWheelsInMeters() {
        Rotation2d angle = Rotation2d.fromDegrees(30.0);
        loop(
                in -> {
                    in.drivePositionRad = 4.0;
                    in.driveVelocityRadPerSec = 4.0 * Math.PI;
                    in.turnPosition = angle;
                    in.turnAbsolutePosition = Rotation2d.fromDegrees(-75.0);
                });
        SwerveModulePosition position = module.getPosition();
        assertEquals(0.2, position.distance, 1e-9);
        assertEquals(30.0, position.angle.getDegrees(), 1e-9, "the motor's angle, not the encoder's");
        SwerveModuleVelocity velocity = module.getVelocity();
        assertEquals(0.2 * Math.PI, velocity.velocity, 1e-9);
        assertEquals(30.0, velocity.angle.getDegrees(), 1e-9, "the motor's angle, not the encoder's");
        assertEquals(4.0, module.getWheelRadiusCharacterizationPosition(), 1e-9, "radians");
        assertEquals(2.0, module.getFFCharacterizationVelocity(), 1e-9, "rotations per second");
    }

    /** What the battery sees. The current in the motor windings is many times that. */
    @Test
    void supplyCurrentsAreEachMotorsOwn() {
        loop(
                in -> {
                    in.driveCurrentAmps = 60.0;
                    in.driveSupplyCurrentAmps = 11.0;
                    in.turnCurrentAmps = 30.0;
                    in.turnSupplyCurrentAmps = 4.0;
                });
        assertEquals(11.0, module.getDriveSupplyCurrentAmps());
        assertEquals(4.0, module.getTurnSupplyCurrentAmps());
    }

    @Test
    void eachOdometrySampleKeepsItsOwnDistanceAndAngle() {
        loop(
                in -> {
                    in.turnPosition = Rotation2d.fromDegrees(90.0);
                    in.odometryTimestamps = new double[] {1.0, 1.004};
                    in.odometryDrivePositionsRad = new double[] {2.0, 6.0};
                    in.odometryTurnPositions =
                            new Rotation2d[] {Rotation2d.fromDegrees(10.0), Rotation2d.fromDegrees(20.0)};
                });
        assertArrayEquals(new double[] {1.0, 1.004}, module.getOdometryTimestamps());
        SwerveModulePosition[] samples = module.getOdometryPositions();
        assertEquals(2, samples.length);
        assertEquals(0.1, samples[0].distance, 1e-9);
        assertEquals(10.0, samples[0].angle.getDegrees(), 1e-9);
        assertEquals(0.3, samples[1].distance, 1e-9);
        assertEquals(20.0, samples[1].angle.getDegrees(), 1e-9);
    }

    /** A log can hold uneven arrays. Only the samples that have all three parts count. */
    @Test
    void unevenOdometryArraysAreCutToTheShortest() {
        double[] distances = {1.0, 2.0, 3.0};
        Rotation2d[] angles = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
        double[] times = {1.0, 2.0, 3.0};
        for (int shortest = 0; shortest < 3; shortest++) {
            int cut = shortest;
            loop(
                    in -> {
                        in.odometryTimestamps = Arrays.copyOf(times, cut == 0 ? 1 : 3);
                        in.odometryDrivePositionsRad = Arrays.copyOf(distances, cut == 1 ? 1 : 3);
                        in.odometryTurnPositions = Arrays.copyOf(angles, cut == 2 ? 1 : 3);
                    });
            assertEquals(1, module.getOdometryPositions().length, "array " + cut + " is short");
        }
    }

    /** A sample without an entry counts as good: old logs, and an IO that cannot tell. */
    @Test
    void aSampleIsBadOnlyWhenTheInputsSaySo() {
        module.periodic();
        assertTrue(module.isOdometryValid(0), "no entries at all");
        loop(in -> in.odometryValid = new boolean[] {true, false});
        assertTrue(module.isOdometryValid(0));
        assertFalse(module.isOdometryValid(1));
        assertTrue(module.isOdometryValid(2), "past the last entry");
    }

    @Test
    void stoppingCutsBothMotors() {
        module.stop();
        assertEquals(Set.of("drive 0.0", "turn 0.0"), Set.copyOf(io.commands));
    }

    /** Only a turn motor that does not answer takes the wheel out: it can still steer without this. */
    @Test
    void aLostEncoderAloneDoesNotStopTheWheel() {
        loop(in -> in.turnEncoderConnected = false);
        SwerveModuleVelocity sent = module.runSetpoint(new SwerveModuleVelocity(1.0, Rotation2d.ZERO));
        assertEquals(1.0, sent.velocity, 1e-9);
        assertEquals(List.of("drive speed 20.0"), io.commands);
    }
}
