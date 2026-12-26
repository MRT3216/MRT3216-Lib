// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;
import java.util.function.Predicate;
import java.util.stream.Collectors;
import java.util.stream.DoubleStream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.LogCapture;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

/**
 * {@link LocalADStarAK} passes the start, goal and obstacles on to PathPlanner's pathfinder and logs
 * the path it finds; in a replay the path comes back from the log.
 */
class PathfinderReplayTest {
    private static final PathConstraints CONSTRAINTS = new PathConstraints(3.0, 3.0, 6.0, 12.0);
    private static final GoalEndState STOP = new GoalEndState(0.0, Rotation2d.ZERO);
    private static final String AVAILABLE = "LocalADStarAK/IsNewPathAvailable";
    private static final String POINTS = "LocalADStarAK/CurrentPathPoints";

    @Test
    void theFoundPathJoinsStartAndGoalAroundObstaclesAndIsLogged(@TempDir Path directory)
            throws Exception {
        SeparateJvm.assertPasses(FindProcess.class, directory, Map.of());
    }

    @Test
    void aReplayReturnsTheLoggedPath(@TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(ReplayProcess.class, directory, Map.of());
    }

    static final class FindProcess {
        private FindProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(FindProcess::check);
        }

        private static void check() throws InterruptedException {
            LogCapture log = LogCapture.startLogger();
            LocalADStarAK pathfinder = new LocalADStarAK();
            boolean[] available = {true};
            PathPlannerPath[] early = new PathPlannerPath[1];
            log.loop(
                    () -> {
                        available[0] = pathfinder.isNewPathAvailable();
                        early[0] = pathfinder.getCurrentPath(CONSTRAINTS, STOP);
                    });
            assertFalse(available[0], "nothing asked for yet");
            assertNull(early[0]);
            assertFalse(log.flag(AVAILABLE));

            // Straight across, along y = 1 m.
            Translation2d start = new Translation2d(1.0, 1.0);
            Translation2d goal = new Translation2d(9.0, 1.0);
            pathfinder.setStartPosition(start);
            pathfinder.setGoalPosition(goal);
            Predicate<List<Translation2d>> joinsStartAndGoal =
                    points ->
                            points.get(0).getDistance(start) < 0.5
                                    && points.get(points.size() - 1).getDistance(goal) < 0.5;
            awaitPath(
                    "straight from start to goal",
                    joinsStartAndGoal.and(FindProcess::crossesTheBox),
                    pathfinder,
                    log);

            // Now with something in the way.
            pathfinder.setDynamicObstacles(
                    List.of(Pair.of(new Translation2d(4.0, 0.0), new Translation2d(6.0, 3.0))), start);
            awaitPath(
                    "from start to goal around the obstacle",
                    joinsStartAndGoal.and(points -> !crossesTheBox(points)),
                    pathfinder,
                    log);
        }

        /**
         * Waits for the pathfinder's own thread to announce and give the {@code wanted} path. On the way
         * there it may announce no path, or one from before the last change; each must be in the log.
         */
        private static void awaitPath(
                String what,
                Predicate<List<Translation2d>> wanted,
                LocalADStarAK pathfinder,
                LogCapture log)
                throws InterruptedException {
            long deadline = System.nanoTime() + 60_000_000_000L;
            boolean announced = false;
            boolean found = false;
            boolean[] available = {false};
            PathPlannerPath[] path = {null};
            for (int i = 0; !found; i++) {
                assertTrue(System.nanoTime() < deadline, "no path " + what);
                Thread.sleep(5);
                log.loop(() -> available[0] = pathfinder.isNewPathAvailable());
                assertEquals(available[0], log.flag(AVAILABLE));
                announced |= available[0];
                // Taking a path clears the next one's announcement if that comes at the same moment, so
                // after the first announcement also look without one now and then.
                if (!available[0] && !(announced && i % 50 == 0)) {
                    continue;
                }

                log.loop(() -> path[0] = pathfinder.getCurrentPath(CONSTRAINTS, STOP));
                List<Translation2d> points = path[0] == null ? List.of() : positions(path[0]);
                double[] flat =
                        points.stream()
                                .flatMapToDouble(point -> DoubleStream.of(point.getX(), point.getY()))
                                .toArray();
                assertArrayEquals(flat, log.with(POINTS).get(POINTS, new double[0]), 1e-9);
                found = !points.isEmpty() && wanted.test(points);
            }
        }

        private static boolean crossesTheBox(List<Translation2d> points) {
            return points.stream()
                    .anyMatch(point -> point.getX() > 4.2 && point.getX() < 5.8 && point.getY() < 2.8);
        }
    }

    private static List<Translation2d> positions(PathPlannerPath path) {
        return path.getAllPathPoints().stream()
                .map((PathPoint point) -> point.position)
                .collect(Collectors.toList());
    }

    static final class ReplayProcess {
        /** What the replayed log holds in the coming loop; null for a loop without the pathfinder. */
        private static double[] loggedPoints = null;

        private static boolean loggedAvailable = false;

        private ReplayProcess() {}

        public static void main(String[] args) {
            SeparateJvm.finish(ReplayProcess::check);
        }

        private static boolean updateTable(LogTable table) {
            table.setTimestamp(table.getTimestamp() + 20_000_000L);
            if (loggedPoints != null) {
                table.put(AVAILABLE, loggedAvailable);
                table.put(POINTS, loggedPoints);
            }
            return true;
        }

        private static void check() {
            Logger.setReplaySource(ReplayProcess::updateTable);
            LogCapture log = LogCapture.startLogger();
            LocalADStarAK pathfinder = new LocalADStarAK();
            boolean[] available = {true};
            PathPlannerPath[] path = new PathPlannerPath[1];
            Runnable loop =
                    () -> {
                        available[0] = pathfinder.isNewPathAvailable();
                        path[0] = pathfinder.getCurrentPath(CONSTRAINTS, STOP);
                    };
            log.loop(loop);
            assertFalse(available[0], "a log without the pathfinder has no path");
            assertNull(path[0]);

            loggedAvailable = true;
            loggedPoints = new double[] {1.0, 2.0, 3.0, 5.0, 6.0, 4.0};
            log.loop(loop);
            assertTrue(available[0]);
            assertEquals(
                    List.of(new Translation2d(1.0, 2.0), new Translation2d(3.0, 5.0), new Translation2d(6.0, 4.0)),
                    positions(path[0]));

            loggedAvailable = false;
            loggedPoints = new double[0];
            log.loop(loop);
            assertFalse(available[0]);
            assertNull(path[0], "no path that round");
        }
    }
}
