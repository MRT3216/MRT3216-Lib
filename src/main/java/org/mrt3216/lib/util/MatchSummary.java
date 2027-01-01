// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;
import org.littletonrobotics.junction.Logger;

/**
 * A running answer to "did we brown out, drop CAN, lose a camera, overheat a motor?" after a match,
 * without opening the log. It keeps counts built only from values the robot already logs, so a
 * replayed log recomputes the same summary.
 *
 * <p>Feed it from the periodic code, after the inputs are logged (the shared instance is {@link
 * #shared()}):
 *
 * <ul>
 *   <li>{@link #recordBattery}, {@link #recordBrownedOut}, {@link #recordLoopPeriod}: {@code
 *       MrtRobot} does these.
 *   <li>{@link #recordConnection}: each drive device (gyro, module motors) and any device you add.
 *   <li>{@link #recordVision}: accepted and rejected measurements per camera.
 *   <li>{@link #recordActiveAlerts}: every alert that is on, counted when it turns on. {@code
 *       MrtRobot} does this for all alerts, a robot's own included: just raise a WPILib {@code
 *       Alert}.
 *   <li>{@link #recordMotorTemperature}: peak temperature per named motor.
 * </ul>
 *
 * <p>{@link #periodic} logs it under {@code Summary/} once a second. In an FMS match, {@link
 * #updateDriverStation} also writes it as JSON through a {@link MatchSummaryWriter} at the end of
 * auto, on a driver station disconnect, on an E-stop and at the end of teleop: power is often cut
 * before the match ends, so each write replaces the last one.
 */
public final class MatchSummary {
    private static final MatchSummary SHARED = new MatchSummary(0.03);

    /** @return the robot-wide summary that the lib's drive, vision and mechanisms report to */
    public static MatchSummary shared() {
        return SHARED;
    }

    private static final double LOG_PERIOD_SECS = 1.0;

    private final double loopOverrunSecs;
    private MatchSummaryWriter writer = null;
    private String fileName = "match.summary.json";
    private String matchKey = "";

    private double minBatteryVolts = Double.NaN;
    private int brownouts = 0;
    private boolean wasBrownedOut = false;
    private int loopOverruns = 0;
    private double worstLoopSecs = 0.0;
    private final Map<String, Boolean> connected = new TreeMap<>();
    private final Map<String, Integer> disconnects = new TreeMap<>();
    private final Map<String, Integer> visionAccepted = new TreeMap<>();
    private final Map<String, Integer> visionRejected = new TreeMap<>();
    private final Map<String, Boolean> alertActive = new TreeMap<>();
    private final Map<String, Integer> alertCounts = new TreeMap<>();
    private Set<String> listedAlerts = new TreeSet<>();
    private final Map<String, Double> peakTemperatures = new TreeMap<>();
    private double lastLogSecs = Double.NaN;

    private boolean sawDsState = false;
    private boolean wasFmsAttached = false;
    private boolean wasDsAttached = false;
    private boolean wasEStopped = false;
    private boolean wasEnabled = false;
    private boolean wasAutonomous = false;

    /** @param loopOverrunSecs a loop that takes longer than this counts as an overrun */
    public MatchSummary(double loopOverrunSecs) {
        this.loopOverrunSecs = loopOverrunSecs;
    }

    /**
     * Sets where FMS-match summaries go.
     *
     * @param writer the writer, or null to stop writing files
     * @param fileName the file name for this match, for example {@code Q12.summary.json}
     */
    public synchronized void setOutput(MatchSummaryWriter writer, String fileName) {
        this.writer = writer;
        this.fileName = fileName;
    }

    /**
     * Starts a match: clears the counts and names the file after it, unless this is the match already
     * running (a DS reconnect, or auto enabled again), which keeps what it has.
     *
     * @param key the match identity: event, match type, number and replay number
     */
    public synchronized void startMatch(String key) {
        if (key.equals(matchKey)) {
            return;
        }
        reset();
        // An alert already on when the match is identified (it may have turned on in the same loop,
        // before this ran) counts once, so clearing the counts never hides it.
        alertActive.forEach(
                (id, active) -> {
                    if (active) {
                        alertCounts.put(id, 1);
                    }
                });
        matchKey = key;
        fileName = key.replaceAll("[^A-Za-z0-9_.-]", "_") + ".summary.json";
    }

    /** Clears every count, for the start of a match. The output settings stay. */
    public synchronized void reset() {
        minBatteryVolts = Double.NaN;
        brownouts = 0;
        wasBrownedOut = false;
        loopOverruns = 0;
        worstLoopSecs = 0.0;
        // `connected` and `alertActive` stay, so a device already down at the start is not counted
        // as a new drop, and an alert already on is not counted as raised again.
        disconnects.clear();
        visionAccepted.clear();
        visionRejected.clear();
        alertCounts.clear();
        peakTemperatures.clear();
        lastLogSecs = Double.NaN;
    }

    /** @param volts battery voltage; zero or less (no reading) is ignored */
    public synchronized void recordBattery(double volts) {
        if (volts > 0.0 && (Double.isNaN(minBatteryVolts) || volts < minBatteryVolts)) {
            minBatteryVolts = volts;
        }
    }

    /** @param brownedOut whether the controller is browned out now; counts each time it turns on */
    public synchronized void recordBrownedOut(boolean brownedOut) {
        if (brownedOut && !wasBrownedOut) {
            brownouts++;
        }
        wasBrownedOut = brownedOut;
    }

    /** @param loopSecs time since the last robot loop, from the logged timestamp */
    public synchronized void recordLoopPeriod(double loopSecs) {
        if (loopSecs > loopOverrunSecs) {
            loopOverruns++;
        }
        worstLoopSecs = Math.max(worstLoopSecs, loopSecs);
    }

    /**
     * Records whether a device is reachable. A change from connected to disconnected counts as one
     * event; a device that has never been seen connected counts none (its alert says so).
     *
     * @param device a stable name, for example {@code Drive/Module0/Drive}
     * @param isConnected whether the device answered this loop
     */
    public synchronized void recordConnection(String device, boolean isConnected) {
        Boolean before = connected.put(device, isConnected);
        if (before != null && before && !isConnected) {
            disconnects.merge(device, 1, Integer::sum);
        }
    }

    /**
     * Adds one loop's vision results for a camera.
     *
     * @param camera the camera name
     * @param accepted measurements fused this loop
     * @param rejected measurements rejected this loop
     */
    public synchronized void recordVision(String camera, int accepted, int rejected) {
        visionAccepted.merge(camera, accepted, Integer::sum);
        visionRejected.merge(camera, rejected, Integer::sum);
    }

    /**
     * Records the whole list of alerts that are on; each one counts each time it turns on, and an id
     * that was in the last list but not in this one is off.
     *
     * @param activeIds the ids of the alerts that are on now
     */
    public synchronized void recordActiveAlerts(String... activeIds) {
        Set<String> listed = new TreeSet<>(Arrays.asList(activeIds));
        for (String id : listedAlerts) {
            if (!listed.contains(id)) {
                recordAlert(id, false);
            }
        }
        listed.forEach(id -> recordAlert(id, true));
        listedAlerts = listed;
    }

    /**
     * Records an alert's state; counts each time it turns on. For something that is not a WPILib
     * alert: {@link #recordActiveAlerts} already has those.
     *
     * @param alertId the alert's id, for example {@code Drive/GyroDisconnected}
     * @param active whether it is on now
     */
    public synchronized void recordAlert(String alertId, boolean active) {
        Boolean before = alertActive.put(alertId, active);
        if (active && (before == null || !before)) {
            alertCounts.merge(alertId, 1, Integer::sum);
        }
    }

    /**
     * Keeps the highest temperature seen for a motor.
     *
     * @param motor a stable name, for example {@code Drive/Module2/Drive}
     * @param celsius the reading; zero or less (no reading, as in some sims) is ignored
     */
    public synchronized void recordMotorTemperature(String motor, double celsius) {
        if (celsius > 0.0) {
            peakTemperatures.merge(motor, celsius, Math::max);
        }
    }

    /**
     * Logs the summary under {@code Summary/} at most once a second.
     *
     * @param nowSecs the logged timestamp, in seconds
     */
    public synchronized void periodic(double nowSecs) {
        if (!Double.isNaN(lastLogSecs) && nowSecs - lastLogSecs < LOG_PERIOD_SECS) {
            return;
        }
        lastLogSecs = nowSecs;
        Logger.recordOutput(
                "Summary/MinBatteryVolts", Double.isNaN(minBatteryVolts) ? 0.0 : minBatteryVolts);
        Logger.recordOutput("Summary/Brownouts", brownouts);
        Logger.recordOutput("Summary/LoopOverruns", loopOverruns);
        Logger.recordOutput("Summary/WorstLoopSecs", worstLoopSecs);
        Logger.recordOutput("Summary/CanDisconnects", total(disconnects));
        Logger.recordOutput("Summary/AlertsRaised", total(alertCounts));
        Logger.recordOutput("Summary/Json", toJson());
    }

    /**
     * Follows the driver station and writes the summary when something worth saving just happened:
     * auto ended, the driver station dropped, an E-stop, or teleop ended. Writes only in an FMS match.
     *
     * @param fmsAttached whether the field is connected
     * @param dsAttached whether a driver station is connected
     * @param eStopped whether the robot is E-stopped
     * @param enabled whether the robot is enabled
     * @param autonomous whether the robot is in autonomous
     * @return the reason a summary was written (or would have been, with no writer), or null if none
     */
    public synchronized String updateDriverStation(
            boolean fmsAttached,
            boolean dsAttached,
            boolean eStopped,
            boolean enabled,
            boolean autonomous) {
        String reason = null;
        if (sawDsState) {
            if (wasEnabled && wasAutonomous && !(enabled && autonomous)) {
                reason = "auto end";
            } else if (wasEnabled && !wasAutonomous && !enabled) {
                reason = "teleop end";
            }
            // A disconnect or E-stop outranks an ordinary end: it is the one power is likely cut after.
            if (wasDsAttached && !dsAttached) {
                reason = "DS disconnect";
            } else if (!wasEStopped && eStopped) {
                reason = "E-stop";
            }
        }
        sawDsState = true;
        boolean fmsMatch = fmsAttached || wasFmsAttached;
        wasFmsAttached = fmsAttached;
        wasDsAttached = dsAttached;
        wasEStopped = eStopped;
        wasEnabled = enabled;
        wasAutonomous = autonomous;

        // A drop can clear the FMS bit in the same loop, so the previous loop counts too.
        if (reason != null && fmsMatch && writer != null) {
            writer.write(fileName, toJson(reason));
        }
        return reason;
    }

    /** @return the summary as JSON, the same text that goes in the file (without a reason) */
    public synchronized String toJson() {
        return toJson(null);
    }

    private String toJson(String writeReason) {
        Set<String> cameras = new TreeSet<>(visionAccepted.keySet());
        cameras.addAll(visionRejected.keySet());
        List<String> vision = new ArrayList<>();
        for (String camera : cameras) {
            vision.add(
                    quote(camera)
                            + ":{\"accepted\":"
                            + visionAccepted.getOrDefault(camera, 0)
                            + ",\"rejected\":"
                            + visionRejected.getOrDefault(camera, 0)
                            + "}");
        }
        StringBuilder json = new StringBuilder("{");
        if (writeReason != null) {
            json.append("\"writtenAt\":").append(quote(writeReason)).append(',');
        }
        json.append("\"minBatteryVolts\":").append(number(minBatteryVolts));
        json.append(",\"brownouts\":").append(brownouts);
        json.append(",\"loopOverruns\":").append(loopOverruns);
        json.append(",\"worstLoopSecs\":").append(number(worstLoopSecs));
        json.append(",\"canDisconnects\":").append(intMap(disconnects));
        json.append(",\"vision\":{").append(String.join(",", vision)).append('}');
        json.append(",\"alertsRaised\":").append(intMap(alertCounts));
        json.append(",\"peakMotorTempCelsius\":").append(doubleMap(peakTemperatures));
        return json.append('}').toString();
    }

    private static int total(Map<String, Integer> counts) {
        return counts.values().stream().mapToInt(Integer::intValue).sum();
    }

    private static String intMap(Map<String, Integer> map) {
        List<String> entries = new ArrayList<>();
        map.forEach((key, value) -> entries.add(quote(key) + ":" + value));
        return "{" + String.join(",", entries) + "}";
    }

    private static String doubleMap(Map<String, Double> map) {
        List<String> entries = new ArrayList<>();
        map.forEach((key, value) -> entries.add(quote(key) + ":" + number(value)));
        return "{" + String.join(",", entries) + "}";
    }

    /** JSON has no NaN or infinity: a missing value becomes null. */
    private static String number(double value) {
        return Double.isNaN(value) || Double.isInfinite(value) ? "null" : Double.toString(value);
    }

    private static String quote(String text) {
        StringBuilder out = new StringBuilder("\"");
        for (char c : text.toCharArray()) {
            switch (c) {
                case '"' -> out.append("\\\"");
                case '\\' -> out.append("\\\\");
                case '\n' -> out.append("\\n");
                case '\r' -> out.append("\\r");
                case '\t' -> out.append("\\t");
                default -> {
                    if (c < 0x20) {
                        out.append(String.format("\\u%04x", (int) c));
                    } else {
                        out.append(c);
                    }
                }
            }
        }
        return out.append('"').toString();
    }
}
