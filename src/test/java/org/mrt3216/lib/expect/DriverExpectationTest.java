// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.expect;

import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.mrt3216.lib.SeparateJvm;

/**
 * What a driver expects of a whole robot, on blue and on red (issue 242). Each scenario runs a real
 * {@link org.mrt3216.lib.robot.MrtRobot} on a simulated drive, in its own JVM; see {@link SimMatch}.
 * The robot is placed with {@code setSimTruePose}, never by resetting its pose, and every assertion
 * about where it went is about where it really is.
 */
class DriverExpectationTest {
    @ParameterizedTest
    @EnumSource(Scenario.class)
    void theRobotDoesWhatADriverExpects(Scenario scenario, @TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(ScenarioProcess.class, directory, Map.of(), scenario.name());
    }

    static final class ScenarioProcess {
        private ScenarioProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(Scenario.valueOf(args[0]).check);
        }
    }
}
