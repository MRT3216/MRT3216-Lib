// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import com.ctre.phoenix6.StatusCode;
import java.util.function.Supplier;

/** Small helpers for CTRE Phoenix 6 devices. */
public final class PhoenixUtil {
    private PhoenixUtil() {}

    /**
     * Runs a Phoenix call until it returns OK or the attempts run out. Config calls can fail once on
     * a busy bus at boot, so retrying avoids a robot that silently runs with default configs.
     *
     * @param maxAttempts maximum number of attempts
     * @param command the Phoenix call, returning its status code
     * @return the last status code
     */
    public static StatusCode tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
        StatusCode status = StatusCode.OK;
        for (int i = 0; i < maxAttempts; i++) {
            status = command.get();
            if (status.isOK()) {
                break;
            }
        }
        return status;
    }
}
