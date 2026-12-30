// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class RateHistoryTest {
    private static RateHistory turnThenStop() {
        // Turning at -4 rad/s until t = 1.00, then still. Samples every 20 ms.
        RateHistory history = new RateHistory(1.0);
        for (int i = 0; i <= 40; i++) { // 0.5 to 1.3 s, all within the 1 s retention
            double t = 0.5 + 0.02 * i;
            history.add(t, t <= 1.0 ? -4.0 : 0.0);
        }
        return history;
    }

    @Test
    void windowSeesARecentTurnThatHasStopped() {
        RateHistory history = turnThenStop();
        // Window 0.8 to 1.1 contains turning samples.
        assertEquals(4.0, history.maxAbsBetween(0.8, 1.1).getAsDouble(), 1e-9);
        // Window 1.2 to 1.5 is after the turn stopped.
        assertEquals(0.0, history.maxAbsBetween(1.2, 1.5).getAsDouble(), 1e-9);
    }

    @Test
    void theSampleJustBeforeTheWindowCounts() {
        RateHistory history = new RateHistory(1.0);
        history.add(1.00, 5.0);
        history.add(1.02, 0.0);
        // No sample inside 1.005..1.015, but 5.0 was in effect then.
        assertEquals(5.0, history.maxAbsBetween(1.005, 1.015).getAsDouble(), 1e-9);
    }

    @Test
    void emptyWhenNothingAtOrBeforeTheEnd() {
        RateHistory history = new RateHistory(1.0);
        assertTrue(history.maxAbsBetween(0.0, 1.0).isEmpty());
        history.add(2.0, 1.0);
        assertTrue(history.maxAbsBetween(0.0, 1.0).isEmpty());
    }

    @Test
    void oldSamplesArePrunedButOneIsKeptBeforeTheRetentionWindow() {
        RateHistory history = new RateHistory(1.0);
        for (int i = 0; i <= 12; i++) {
            history.add(0.25 * i, i); // 0, 0.25, ..., 3.0 s
        }
        // Kept: 2.0 (the last one at or before 3.0 - 1.0), 2.25, 2.5, 2.75, 3.0.
        assertEquals(5, history.size());
        assertEquals(8.0, history.maxAbsBetween(0.0, 2.1).getAsDouble(), 1e-9);
    }

    @Test
    void aClockResetClearsTheHistory() {
        RateHistory history = turnThenStop();
        history.add(0.1, 1.0);
        assertEquals(1, history.size());
        assertEquals(1.0, history.maxAbsBetween(0.0, 0.2).getAsDouble(), 1e-9);
    }

    @Test
    void theEndsOfTheWindowAreInIt() {
        RateHistory history = new RateHistory(1.0);
        history.add(1.00, 5.0);
        history.add(1.02, 2.0);
        history.add(1.04, 3.0);
        assertEquals(3.0, history.maxAbsBetween(1.03, 1.04).getAsDouble(), 1e-9);
        // The sample at the start is in the window, so the one before it counts too.
        assertEquals(5.0, history.maxAbsBetween(1.02, 1.03).getAsDouble(), 1e-9);
    }

    @Test
    void aClockwiseRateCountsInAndBeforeTheWindow() {
        RateHistory history = new RateHistory(1.0);
        history.add(1.00, -5.0);
        history.add(1.02, -3.0);
        assertEquals(3.0, history.maxAbsBetween(1.03, 1.04).getAsDouble(), 1e-9);
        assertEquals(5.0, history.maxAbsBetween(1.00, 1.04).getAsDouble(), 1e-9);
    }

    @Test
    void twoSamplesAtTheSameTimeAreBothKept() {
        RateHistory history = new RateHistory(1.0);
        history.add(1.0, 5.0);
        history.add(1.0, 1.0);
        assertEquals(2, history.size());
        assertEquals(5.0, history.maxAbsBetween(1.0, 1.0).getAsDouble(), 1e-9);
    }
}
