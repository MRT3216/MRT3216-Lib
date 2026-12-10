// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.mrt3216.lib.robot.RobotIdentity.Status;
import org.junit.jupiter.api.Test;

class RobotIdentityTest {
    @Test
    void sameSerialMatches() {
        assertEquals(Status.MATCH, RobotIdentity.check("032A1B2C", "032A1B2C"));
    }

    @Test
    void comparisonIgnoresCaseAndSpaces() {
        assertEquals(Status.MATCH, RobotIdentity.check("032a1b2c", " 032A1B2C\n"));
    }

    @Test
    void otherSerialIsAMismatch() {
        assertEquals(Status.MISMATCH, RobotIdentity.check("032A1B2C", "0319FFFF"));
    }

    @Test
    void emptyExpectedMeansNotSet() {
        assertEquals(Status.NOT_SET, RobotIdentity.check("", "032A1B2C"));
        assertEquals(Status.NOT_SET, RobotIdentity.check(null, "032A1B2C"));
    }

    @Test
    void missingActualSerialIsUnknownNotMismatch() {
        assertEquals(Status.UNKNOWN_SERIAL, RobotIdentity.check("032A1B2C", ""));
        assertEquals(Status.UNKNOWN_SERIAL, RobotIdentity.check("032A1B2C", null));
    }
}
