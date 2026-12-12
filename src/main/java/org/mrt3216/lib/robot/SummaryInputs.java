// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/**
 * The robot-level readings behind {@code MatchSummary}, logged as inputs so a replay recomputes the
 * summary from the log instead of from the computer it runs on.
 */
final class SummaryInputs implements LoggableInputs {
    double batteryVolts = 0.0;
    boolean brownedOut = false;
    boolean fmsAttached = false;
    boolean dsAttached = false;
    boolean eStopped = false;
    boolean enabled = false;
    boolean autonomous = false;
    boolean lowBatteryAlert = false;
    String matchKey = "";

    @Override
    public void toLog(LogTable table) {
        table.put("BatteryVolts", batteryVolts);
        table.put("BrownedOut", brownedOut);
        table.put("FmsAttached", fmsAttached);
        table.put("DsAttached", dsAttached);
        table.put("EStopped", eStopped);
        table.put("Enabled", enabled);
        table.put("Autonomous", autonomous);
        table.put("LowBatteryAlert", lowBatteryAlert);
        table.put("MatchKey", matchKey);
    }

    @Override
    public void fromLog(LogTable table) {
        batteryVolts = table.get("BatteryVolts", batteryVolts);
        brownedOut = table.get("BrownedOut", brownedOut);
        fmsAttached = table.get("FmsAttached", fmsAttached);
        dsAttached = table.get("DsAttached", dsAttached);
        eStopped = table.get("EStopped", eStopped);
        enabled = table.get("Enabled", enabled);
        autonomous = table.get("Autonomous", autonomous);
        lowBatteryAlert = table.get("LowBatteryAlert", lowBatteryAlert);
        matchKey = table.get("MatchKey", matchKey);
    }
}
