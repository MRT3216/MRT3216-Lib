// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib;

import java.lang.reflect.Field;
import java.util.Collection;
import org.wpilib.command3.Scheduler;

/** Cleans the default scheduler between tests. */
public final class TestScheduler {
    private TestScheduler() {}

    /**
     * Cancels every command and forgets every {@code periodic} added so far. Commands v3 has no way to
     * unregister a mechanism, and one left from an earlier test would go on reading its inputs and
     * changing shared alerts in a later test's loops.
     */
    public static void clear() {
        Scheduler scheduler = Scheduler.getDefault();
        scheduler.cancelAll();
        try {
            Field callbacks = Scheduler.class.getDeclaredField("m_periodicCallbacks");
            callbacks.setAccessible(true);
            ((Collection<?>) callbacks.get(scheduler)).clear();
        } catch (ReflectiveOperationException e) {
            throw new AssertionError("Scheduler changed: find its list of periodic callbacks", e);
        }
    }
}
