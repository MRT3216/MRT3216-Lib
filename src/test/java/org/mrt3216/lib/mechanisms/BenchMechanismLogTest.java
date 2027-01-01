// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.command2.Command;
import org.wpilib.simulation.DriverStationSim;

/**
 * What {@link BenchMechanism} puts in the log. A replay has nothing else to go by, so each loop needs
 * the inputs its own decisions were made from, not those of the loop before.
 */
class BenchMechanismLogTest {
    private static final String INPUTS = "Test/Log/";
    private static final String OUTPUTS = "RealOutputs/Test/Log/";

    @Test
    void everyLoopLogsTheInputsItReadAndWhatItDecided(@TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(LogProcess.class, directory, Map.of());
    }

    static final class LogProcess {
        private LogProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(LogProcess::check);
        }

        private static void check() {
            LogCapture log = LogCapture.startLogger();
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            double[] position = {0.0};
            boolean[] rebooted = {false};
            BenchMechanism mechanism =
                    new BenchMechanism(
                            "Test/Log",
                            owner ->
                                    new MechanismIO() {
                                        @Override
                                        public void updateInputs(MotorInputs inputs) {
                                            inputs.positionRotations = position[0];
                                            inputs.positionFresh = true;
                                            inputs.positionTimed = true;
                                            inputs.resetOccurred = rebooted[0];
                                        }
                                    },
                            0.02);
            log.loop(mechanism::periodic);
            assertEquals(0.0, log.number(INPUTS + "PositionRotations"));
            assertTrue(Double.isNaN(log.number(OUTPUTS + "GoalRotations")), "no goal yet");
            assertFalse(log.flag(OUTPUTS + "AtSetpoint"));
            assertFalse(log.flag(OUTPUTS + "PositionLost"));

            Command goTo = mechanism.goToCommand(2.0);
            goTo.initialize();
            goTo.execute();
            for (double next : new double[] {1.0, 1.99, 2.01}) {
                position[0] = next;
                log.loop(mechanism::periodic);
                assertEquals(next, log.number(INPUTS + "PositionRotations"));
                assertEquals(2.0, log.number(OUTPUTS + "GoalRotations"));
                assertEquals(next == 2.01, log.flag(OUTPUTS + "AtSetpoint"), "two readings there, at " + next);
            }

            rebooted[0] = true;
            log.loop(mechanism::periodic);
            rebooted[0] = false;
            assertTrue(log.flag(INPUTS + "ResetOccurred"), "the log says that the motor rebooted");
            assertTrue(log.flag(OUTPUTS + "PositionLost"), "and what that meant");
            assertTrue(Double.isNaN(log.number(OUTPUTS + "GoalRotations")), "the goal is dropped");

            mechanism.setHome(0.5);
            log.loop(mechanism::periodic);
            assertTrue(log.flag(OUTPUTS + "PositionLost"), "not confirmed yet");
            assertFalse(log.flag(OUTPUTS + "AtSetpoint"));
        }
    }
}
