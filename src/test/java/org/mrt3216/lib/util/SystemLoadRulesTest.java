// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Threshold and hold-time rules, with no hardware. */
class SystemLoadRulesTest {
    private final SystemLoadRules rules = new SystemLoadRules(SystemLoadRules.Config.defaults());

    @Test
    void calmRobotHasNoAlerts() {
        for (int t = 0; t < 20; t++) {
            SystemLoadRules.Status s = rules.update(t, true, 0.0, 20);
            assertFalse(s.overruns() || s.stall());
        }
    }

    @Test
    void highOverrunShareNeedsToHoldThenClears() {
        assertFalse(rules.update(0, true, 0.5, 20).overruns());
        assertFalse(rules.update(4, true, 0.5, 20).overruns());
        assertTrue(rules.update(5, true, 0.5, 20).overruns());
        assertFalse(rules.update(6, true, 0.0, 20).overruns());
    }

    @Test
    void aDipRestartsTheHold() {
        rules.update(0, true, 0.5, 20);
        rules.update(3, true, 0.0, 20);
        assertFalse(rules.update(6, true, 0.5, 20).overruns());
        assertTrue(rules.update(11, true, 0.5, 20).overruns());
    }

    @Test
    void overrunsAreIgnoredWhileDisabled() {
        rules.update(0, false, 0.9, 20);
        assertFalse(rules.update(10, false, 0.9, 20).overruns());
    }

    @Test
    void defaultsArePinned() {
        assertEquals(
                new SystemLoadRules.Config(0.2, 5.0, 100.0, 5.0),
                SystemLoadRules.Config.defaults());
    }

    /** The first whole second at which the alert is on when the share sits exactly at its limit. */
    @Test
    void theLimitItselfCountsAndTheAlertWaitsItsHoldTime() {
        SystemLoadRules atLimit = new SystemLoadRules(new SystemLoadRules.Config(0.5, 3.0, 40.0, 4.0));
        for (int t = 0; t <= 8; t++) {
            assertEquals(t >= 3, atLimit.update(t, true, 0.5, 20).overruns(), "overruns at " + t + " s");
        }
    }

    @Test
    void aStallAtItsLimitLatchesThenReleases() {
        SystemLoadRules latch = new SystemLoadRules(new SystemLoadRules.Config(0.5, 3.0, 40.0, 4.0));
        assertFalse(latch.update(9, true, 0.0, 39.9).stall());
        assertTrue(latch.update(10, true, 0.0, 40.0).stall());
        assertTrue(latch.update(13.9, true, 0.0, 20).stall());
        assertFalse(latch.update(14, true, 0.0, 20).stall());
    }

    @Test
    void noEnabledLoopMeansNoStall() {
        // The monitor passes 0 when no loop in the window ran enabled.
        assertFalse(rules.update(0, false, 0.01, 0).stall());
    }

    @Test
    void stallRightAfterEnablingCountsEvenIfTheWindowBeganDisabled() {
        // enabled flag is false (window crossed the enable edge) but an enabled loop stalled
        assertTrue(rules.update(0, false, 0.01, 250).stall());
    }
}
