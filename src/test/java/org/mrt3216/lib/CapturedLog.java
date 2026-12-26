// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib;

import java.lang.reflect.Field;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;

/**
 * What the code under test hands to AdvantageKit's logger, readable at once. The real logger can
 * start only once in a test run, so this puts its tables in place without starting it. Close it to
 * put the logger back as it was.
 */
public final class CapturedLog implements AutoCloseable {
    private final Object runningBefore = get("running");
    private final Object entryBefore = get("entry");
    private final Object outputBefore = get("outputTable");
    private final LogTable inputs = new LogTable(0);
    private final LogTable outputs = new LogTable(0);

    public CapturedLog() {
        set("entry", inputs);
        set("outputTable", outputs);
        set("running", true);
    }

    /** What {@code Logger.processInputs} wrote. */
    public LogTable inputs() {
        return inputs;
    }

    /** What {@code Logger.recordOutput} wrote, without the "RealOutputs" in front. */
    public LogTable outputs() {
        return outputs;
    }

    @Override
    public void close() {
        set("running", runningBefore);
        set("entry", entryBefore);
        set("outputTable", outputBefore);
    }

    private static Field field(String name) throws ReflectiveOperationException {
        Field field = Logger.class.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    private static Object get(String name) {
        try {
            return field(name).get(null);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError("AdvantageKit's logger changed", e);
        }
    }

    private static void set(String name, Object value) {
        try {
            field(name).set(null, value);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError("AdvantageKit's logger changed", e);
        }
    }
}
