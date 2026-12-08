// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Tuning-off behaviour only: tuning on needs the dashboard network tables. */
class LoggedTunableNumberTest {
    @BeforeEach
    void tuningOff() {
        LoggedTunableNumber.setTuningMode(false);
    }

    @AfterEach
    void resetTuningMode() {
        LoggedTunableNumber.setTuningMode(false);
    }

    @Test
    void getReturnsDefaultWhenNotTuning() {
        LoggedTunableNumber kP = new LoggedTunableNumber("Test/kP", 0.42);
        assertFalse(LoggedTunableNumber.isTuningMode());
        assertEquals(0.42, kP.get());
        assertEquals(kP.get(), kP.getAsDouble());
    }

    @Test
    void hasChangedIsTrueOnlyOnFirstCallPerId() {
        LoggedTunableNumber kP = new LoggedTunableNumber("Test/kP", 1.0);
        assertTrue(kP.hasChanged(1));
        assertFalse(kP.hasChanged(1));
        // A different caller sees its own first change.
        assertTrue(kP.hasChanged(2));
        assertFalse(kP.hasChanged(2));
        assertFalse(kP.hasChanged(1));
    }

    @Test
    void ifChangedRunsOnceWithAllValuesInOrder() {
        LoggedTunableNumber kP = new LoggedTunableNumber("Test/kP", 1.0);
        LoggedTunableNumber kI = new LoggedTunableNumber("Test/kI", 2.0);
        LoggedTunableNumber kD = new LoggedTunableNumber("Test/kD", 3.0);
        List<double[]> calls = new ArrayList<>();

        LoggedTunableNumber.ifChanged(7, calls::add, kP, kI, kD);
        assertEquals(1, calls.size());
        assertArrayEquals(new double[] {1.0, 2.0, 3.0}, calls.get(0));

        LoggedTunableNumber.ifChanged(7, calls::add, kP, kI, kD);
        assertEquals(1, calls.size());
    }

    @Test
    void ifChangedRecordsEveryTunableOnFirstCall() {
        LoggedTunableNumber kP = new LoggedTunableNumber("Test/kP", 1.0);
        LoggedTunableNumber kI = new LoggedTunableNumber("Test/kI", 2.0);
        double[][] seen = new double[1][];

        LoggedTunableNumber.ifChanged(9, values -> seen[0] = values, kP, kI);
        // Both tunables recorded the value, so neither reports a change for that id afterwards.
        assertFalse(kP.hasChanged(9));
        assertFalse(kI.hasChanged(9));

        seen[0] = null;
        LoggedTunableNumber.ifChanged(9, values -> seen[0] = values, kP, kI);
        assertNull(seen[0]);
    }
}
