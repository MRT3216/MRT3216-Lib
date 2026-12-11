// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import org.littletonrobotics.junction.AutoLog;

/**
 * Source of the drive CAN bus status (utilization and error counters), so a brownout, a dropped
 * device or a noisy bus shows up in the log. The default does nothing, which is what sim wants.
 */
public interface CanBusIO {
    @AutoLog
    class CanBusIOInputs {
        /** False when no real bus is behind this IO (sim, or a drive built without one). */
        public boolean available = false;
        /** Phoenix status code of the last read ("OK" when it worked). Empty when there is no bus. */
        public String statusCode = "";
        /** CAN controller state, e.g. ErrorActive or BusOff. Empty when not available. */
        public String state = "";
        /** Bus utilization as Phoenix reports it. */
        public double busUtilization = 0.0;
        public long busOffCount = 0;
        public long busErrorCount = 0;
        public long txFullCount = 0;
        public long arbitrationLostCount = 0;
        public long restartCount = 0;
        public int receiveErrorCount = 0;
        public int transmitErrorCount = 0;
    }

    default void updateInputs(CanBusIOInputs inputs) {}
}
