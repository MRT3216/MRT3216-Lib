// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on LoggedTunableNumber by Littleton Robotics (FRC 6328).
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * A number that can be changed from the dashboard while tuning, and is a fixed constant otherwise.
 *
 * <p>Turn tuning on once at startup with {@link #setTuningMode(boolean)} (before creating any
 * tunables). Values appear under {@code /Tuning/...} and are logged, so replay sees the same values.
 */
public class LoggedTunableNumber implements DoubleSupplier {
    private static final String TABLE_KEY = "/Tuning";
    private static boolean tuningMode = false;

    private final String key;
    private final double defaultValue;
    private final LoggedNetworkNumber dashboardNumber;
    private final Map<Integer, Double> lastHasChangedValues = new HashMap<>();

    /** Enables or disables dashboard tuning for every tunable created afterwards. */
    public static void setTuningMode(boolean enabled) {
        tuningMode = enabled;
    }

    /** True when tunables read from the dashboard. */
    public static boolean isTuningMode() {
        return tuningMode;
    }

    /**
     * @param dashboardKey key under {@code /Tuning}, e.g. {@code "Drive/AngleKP"}
     * @param defaultValue value used when not tuning, and the starting value when tuning
     */
    public LoggedTunableNumber(String dashboardKey, double defaultValue) {
        this.key = TABLE_KEY + "/" + dashboardKey;
        this.defaultValue = defaultValue;
        this.dashboardNumber = tuningMode ? new LoggedNetworkNumber(key, defaultValue) : null;
    }

    /** Current value: the dashboard value while tuning, the default otherwise. */
    public double get() {
        return dashboardNumber != null ? dashboardNumber.get() : defaultValue;
    }

    @Override
    public double getAsDouble() {
        return get();
    }

    /**
     * True if the value changed since this caller last asked.
     *
     * @param id a per-caller id, usually {@code hashCode()}
     */
    public boolean hasChanged(int id) {
        double currentValue = get();
        Double lastValue = lastHasChangedValues.get(id);
        if (lastValue == null || currentValue != lastValue) {
            lastHasChangedValues.put(id, currentValue);
            return true;
        }
        return false;
    }

    /**
     * Runs {@code action} with the current values if any of the tunables changed. Typical use, in a
     * subsystem's periodic: re-apply PID gains when someone edits them on the dashboard.
     *
     * @param id a per-caller id, usually {@code hashCode()}
     * @param action receives the values in the same order as {@code tunables}
     * @param tunables the numbers to watch
     */
    public static void ifChanged(int id, Consumer<double[]> action, LoggedTunableNumber... tunables) {
        boolean changed = false;
        for (LoggedTunableNumber tunable : tunables) {
            // Evaluate every tunable so each one records its latest value.
            changed |= tunable.hasChanged(id);
        }
        if (changed) {
            double[] values = new double[tunables.length];
            for (int i = 0; i < tunables.length; i++) {
                values[i] = tunables[i].get();
            }
            action.accept(values);
        }
    }
}
