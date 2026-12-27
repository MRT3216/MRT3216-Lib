// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** The monitor's window accounting across enable and disable edges, with a driven clock. */
class SystemLoadMonitorTest {
    private static final long MS = 1_000_000L;

    /** Runs normal 20 ms loops from t until a window closes; returns the new time. */
    private static long run(SystemLoadMonitor m, long t, boolean enabled, int loops) {
        for (int i = 0; i < loops; i++) {
            t += 20 * MS;
            m.update(t, enabled);
        }
        return t;
    }

    @Test
    void healthyLoopsRaiseNothing() {
        SystemLoadMonitor m = new SystemLoadMonitor();
        run(m, 0, true, 200);
        assertNotNull(m.lastStatus);
        assertFalse(m.lastStatus.overruns() || m.lastStatus.stall());
    }

    @Test
    void aLongDisabledLoopIsNotAStallOnTheFirstEnabledUpdate() {
        SystemLoadMonitor m = new SystemLoadMonitor();
        long t = run(m, 0, false, 10);
        t += 400 * MS; // long loop that began disabled
        m.update(t, true);
        run(m, t, true, 60); // closes a window containing the enable edge
        assertFalse(m.lastStatus.stall());
    }

    @Test
    void aLongEnabledLoopEndingAtTheFirstDisabledUpdateIsAStall() {
        SystemLoadMonitor m = new SystemLoadMonitor();
        long t = run(m, 0, true, 10);
        t += 400 * MS; // long loop that began enabled
        m.update(t, false);
        run(m, t, false, 60);
        assertTrue(m.lastStatus.stall());
    }
}
