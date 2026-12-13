// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

/**
 * Git and build facts about the robot repo, copied from its generated {@code BuildConstants}.
 *
 * @param projectName the project (Maven) name
 * @param buildDate when the code was built
 * @param gitSha commit SHA
 * @param gitDate commit date
 * @param gitBranch branch name
 * @param dirty 0 = all committed, 1 = uncommitted changes, anything else = unknown
 */
public record BuildInfo(
        String projectName,
        String buildDate,
        String gitSha,
        String gitDate,
        String gitBranch,
        int dirty) {

    /**
     * The dirty flag as a sentence for the log.
     *
     * @param dirty 0, 1, or anything else
     * @return the description
     */
    public static String describeDirty(int dirty) {
        return switch (dirty) {
            case 0 -> "All changes committed";
            case 1 -> "Uncommitted changes";
            default -> "Unknown";
        };
    }
}
