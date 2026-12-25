// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** Who can have set the last heading that was set: the driver, an auto or else the robot code. Logged when it was set. */
final class HeadingSetInputs implements LoggableInputs {
    boolean byDriver = false;
    boolean byAuto = false;

    @Override
    public void toLog(LogTable table) {
        table.put("ByDriver", byDriver);
        table.put("ByAuto", byAuto);
    }

    @Override
    public void fromLog(LogTable table) {
        byDriver = table.get("ByDriver", byDriver);
        byAuto = table.get("ByAuto", byAuto);
    }
}
