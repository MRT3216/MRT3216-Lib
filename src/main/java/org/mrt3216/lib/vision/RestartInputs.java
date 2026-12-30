// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** What {@link RestartHeading} is told of the Driver Station, logged so that a replay decides the same. */
final class RestartInputs implements LoggableInputs {
    boolean dsAttached = false;
    boolean fmsAttached = false;
    boolean enabled = false;

    @Override
    public void toLog(LogTable table) {
        table.put("DsAttached", dsAttached);
        table.put("FmsAttached", fmsAttached);
        table.put("Enabled", enabled);
    }

    @Override
    public void fromLog(LogTable table) {
        dsAttached = table.get("DsAttached", dsAttached);
        fmsAttached = table.get("FmsAttached", fmsAttached);
        enabled = table.get("Enabled", enabled);
    }
}
