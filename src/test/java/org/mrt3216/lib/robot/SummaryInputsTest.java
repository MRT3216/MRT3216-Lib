// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

class SummaryInputsTest {
    /** What auto is decided from comes out of the log in a replay, whatever the computer says. */
    @Test
    void whatAutoIsDecidedFromIsLogged() {
        SummaryInputs logged = new SummaryInputs();
        logged.fmsAttached = true;
        logged.dsAttached = true;
        logged.enabled = true;
        logged.autonomous = true;
        logged.matchKey = "Q12";
        logged.matchNumberKnown = true;
        logged.alliance = "RED";
        LogTable table = new LogTable(0);
        logged.toLog(table);

        SummaryInputs replayed = new SummaryInputs();
        replayed.alliance = "BLUE";
        replayed.fromLog(table);
        assertTrue(replayed.fmsAttached && replayed.dsAttached);
        assertTrue(replayed.enabled && replayed.autonomous);
        assertEquals("Q12", replayed.matchKey);
        assertTrue(replayed.matchNumberKnown);
        assertEquals("RED", replayed.alliance);
    }

    /** A log from before these were in it: what AdvantageKit restored of the Driver Station counts. */
    @Test
    void anOlderLogStillHasAnAlliance() {
        SummaryInputs replayed = new SummaryInputs();
        replayed.matchNumberKnown = true;
        replayed.alliance = "RED";
        replayed.fromLog(new LogTable(0));
        assertTrue(replayed.matchNumberKnown);
        assertEquals("RED", replayed.alliance);
    }
}
