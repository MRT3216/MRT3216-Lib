// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import org.wpilib.math.util.MathShared;
import org.wpilib.math.util.MathSharedStore;

/** A hand-set clock for WPILib math classes such as Debouncer. Close it to restore the real one. */
final class FakeMathClock implements AutoCloseable {
    private final MathShared original = MathSharedStore.getMathShared();
    double nowSecs = 100.0;

    FakeMathClock() {
        MathSharedStore.setMathShared(
                new MathShared() {
                    @Override
                    public void reportError(String error, StackTraceElement[] stackTrace) {
                        original.reportError(error, stackTrace);
                    }

                    @Override
                    public double getTimestamp() {
                        return nowSecs;
                    }
                });
    }

    @Override
    public void close() {
        MathSharedStore.setMathShared(original);
    }
}
