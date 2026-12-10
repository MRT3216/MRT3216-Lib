// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the 6328 energy logger idea. Use of this source code is governed by a BSD license that
// can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.util.LinkedHashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

/**
 * Tracks current, power and energy per subsystem and for the whole robot, so you can see which
 * mechanism drains the battery in a match.
 *
 * <p>Each subsystem calls {@link #reportSupplyCurrent} once per loop with the supply currents from its logged inputs;
 * {@code Robot.robotPeriodic()} calls {@link #periodic} after the scheduler runs. Keys can be
 * hierarchical ({@code "Drive/Module0"}); totals roll up into each parent ({@code "Drive"}).
 */
public final class EnergyTracker {
    private final double loopPeriodSecs;
    private final Map<String, double[]> totals = new LinkedHashMap<>(); // key -> {amps, joules}
    private double batteryVoltage = 12.0;
    private double totalAmps = 0.0;
    private double totalJoules = 0.0;

    /** @param loopPeriodSecs robot loop period, normally 0.02 */
    public EnergyTracker(double loopPeriodSecs) {
        this.loopPeriodSecs = loopPeriodSecs;
    }

    /** Sets the battery voltage for this loop (call before subsystems report). */
    public void setBatteryVoltage(double volts) {
        batteryVoltage = volts;
    }

    /**
     * Adds this loop's current draw for a subsystem. Pass <b>supply</b> (battery side) current,
     * never stator current: the energy is amps times battery volts, which is only right for supply
     * current, and stator current over-counts it. Absolute values are summed.
     */
    public void reportSupplyCurrent(String key, double... amps) {
        double sum = 0.0;
        for (double amp : amps) {
            sum += Math.abs(amp);
        }
        double joules = sum * batteryVoltage * loopPeriodSecs;
        totalAmps += sum;
        totalJoules += joules;

        String[] parts = key.split("/");
        StringBuilder path = new StringBuilder();
        for (String part : parts) {
            if (path.length() > 0) {
                path.append('/');
            }
            path.append(part);
            double[] entry = totals.computeIfAbsent(path.toString(), k -> new double[2]);
            entry[0] += sum;
            entry[1] += joules;
        }
    }

    /** Total energy used since boot, in joules. */
    public double getTotalJoules() {
        return totalJoules;
    }

    /** Energy used by a subsystem (or parent key) since boot, in joules. */
    public double getJoules(String key) {
        double[] entry = totals.get(key);
        return entry != null ? entry[1] : 0.0;
    }

    /** Logs totals and resets the per-loop currents. Call once per loop after the scheduler. */
    public void periodic() {
        Logger.recordOutput("Energy/TotalCurrentAmps", totalAmps);
        Logger.recordOutput("Energy/TotalEnergyJoules", totalJoules);
        for (Map.Entry<String, double[]> entry : totals.entrySet()) {
            Logger.recordOutput("Energy/" + entry.getKey() + "/CurrentAmps", entry.getValue()[0]);
            Logger.recordOutput("Energy/" + entry.getKey() + "/EnergyJoules", entry.getValue()[1]);
            entry.getValue()[0] = 0.0;
        }
        totalAmps = 0.0;
    }
}
