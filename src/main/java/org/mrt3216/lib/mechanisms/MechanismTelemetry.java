// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import org.mrt3216.lib.util.LoggedTunableNumber;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * One switch for how much YAMS publishes. While tuning, every mechanism publishes everything (and
 * YAMS exposes live-tunable gains); at competition only the essentials, to save bandwidth and loop
 * time.
 *
 * <p>Use it in every {@code withTelemetry(...)} call: {@code
 * .withTelemetry("Pivot", MechanismTelemetry.verbosity())}.
 */
public final class MechanismTelemetry {
    private MechanismTelemetry() {}

    /** HIGH while tuning mode is on, LOW otherwise. */
    public static TelemetryVerbosity verbosity() {
        return LoggedTunableNumber.isTuningMode() ? TelemetryVerbosity.HIGH : TelemetryVerbosity.LOW;
    }
}
