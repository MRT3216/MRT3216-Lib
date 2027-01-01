// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.util.Arrays;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.util.AlertDataJNI;

/**
 * The ids of every alert that is on, whoever raised it, as a logged input: a replay counts the
 * recorded ones, including those only the real robot raises (late loops, no USB stick).
 */
public final class ActiveAlerts implements LoggableInputs {
    private String[] ids = new String[0];

    /** @return the ids from the last {@link #read}, or from the log in a replay */
    public String[] ids() {
        return ids.clone();
    }

    /** Reads the alerts that are on now. */
    public void read() {
        ids =
                Arrays.stream(AlertDataJNI.getAlerts())
                        .filter(alert -> alert.activeStartTime != 0)
                        .map(alert -> id(alert.group, alert.id))
                        .sorted()
                        .toArray(String[]::new);
    }

    /** The alert's id, with its group in front when it has one of its own. */
    static String id(String group, String id) {
        return group.isEmpty() || group.equals("Alerts") ? id : group + "/" + id;
    }

    @Override
    public void toLog(LogTable table) {
        table.put("Ids", ids);
    }

    @Override
    public void fromLog(LogTable table) {
        ids = table.get("Ids", ids);
    }
}
