// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

/**
 * The low-battery rule, kept pure so it can be tested: the alert is for a battery that has sat
 * disabled, not a sag under load. It turns on only after the robot has been disabled at or below
 * the threshold for long enough, and stays on until the voltage recovers above the threshold plus a
 * margin. The caller restarts the disabled timer every loop while enabled.
 */
public final class LowBatteryMonitor {
    private final double thresholdVolts;
    private final double disabledSecs;
    private final double hysteresisVolts;
    private boolean on;

    /**
     * @param thresholdVolts on at or below this voltage
     * @param disabledSecs only after being disabled this long
     * @param hysteresisVolts clears above threshold plus this margin
     */
    public LowBatteryMonitor(double thresholdVolts, double disabledSecs, double hysteresisVolts) {
        this.thresholdVolts = thresholdVolts;
        this.disabledSecs = disabledSecs;
        this.hysteresisVolts = hysteresisVolts;
    }

    /**
     * Updates and returns the alert state. A voltage of 0 or less (no reading) keeps the last state.
     *
     * @param enabled whether the robot is enabled
     * @param voltage battery voltage
     * @param secondsDisabled time since the robot was last enabled
     * @return whether the alert should be on
     */
    public boolean update(boolean enabled, double voltage, double secondsDisabled) {
        if (voltage <= 0.0) {
            return on;
        }
        if (enabled || voltage > thresholdVolts + hysteresisVolts) {
            on = false;
        } else if (voltage <= thresholdVolts && secondsDisabled >= disabledSecs) {
            on = true;
        }
        return on;
    }

    /** @return the current alert state */
    public boolean isOn() {
        return on;
    }
}
