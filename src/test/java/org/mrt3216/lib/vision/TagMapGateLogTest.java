// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** What the log says about the poses the tag map's gate let through and dropped. */
class TagMapGateLogTest {
    @Test
    void theLogCountsThePosesPassedAndDroppedInThePreviousLoop(@TempDir Path directory)
            throws Exception {
        SeparateJvm.assertPasses(Counts.class, directory, Map.of());
    }

    /** Run in its own JVM. */
    static final class Counts {
        private static final Matrix<N3, N1> STD_DEVS =
                VecBuilder.fill(0.1, 0.1, Double.POSITIVE_INFINITY);

        private static boolean blocked = false;

        public static void main(String[] args) {
            SeparateJvm.finish(Counts::check);
        }

        private static void check() {
            LogCapture log = LogCapture.startLogger();
            VisionConsumer drive =
                    new VisionConsumer() {
                        @Override
                        public void addVisionMeasurement(
                                Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {}

                        @Override
                        public Rotation2d getRotation() {
                            return Rotation2d.ZERO;
                        }
                    };
            TagMap.Gate gate = TagMap.gate(drive, () -> blocked);

            // Vision reads the heading first in every loop, and then gives its poses.
            log.loop(() -> visionLoop(gate, 3, 1));
            log.loop(() -> visionLoop(gate, 1, 2));
            assertCounts(log, 3, 1);
            log.loop(() -> visionLoop(gate, 0, 0));
            assertCounts(log, 1, 2);
            log.loop(() -> visionLoop(gate, 0, 0));
            assertCounts(log, 0, 0);
            assertEquals(4, gate.forwardedTotal());
            assertEquals(3, gate.droppedTotal());
        }

        private static void visionLoop(TagMap.Gate gate, int passed, int dropped) {
            gate.getRotation();
            for (int i = 0; i < passed + dropped; i++) {
                blocked = i >= passed;
                gate.addVisionMeasurement(Pose2d.ZERO, 1.0, STD_DEVS);
            }
        }

        private static void assertCounts(LogCapture log, long passed, long dropped) {
            String prefix = "RealOutputs/Vision/TagMap/";
            assertEquals(passed, log.integer(prefix + "ForwardedThisLoop"), "forwarded");
            assertEquals(dropped, log.integer(prefix + "DroppedThisLoop"), "dropped");
        }
    }
}
