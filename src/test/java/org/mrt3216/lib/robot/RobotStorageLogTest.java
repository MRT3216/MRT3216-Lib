// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.FileTime;
import java.util.Arrays;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.littletonrobotics.junction.LogTable;
import org.mrt3216.lib.LogCapture;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.AlertSim;

/** What the log on the robot's storage deletes, when it stops, and what it tells the drive team. */
class RobotStorageLogTest {
    private static final long PLENTY = 5_000_000_000L;

    @TempDir Path folder;
    private long freeBytes = PLENTY;
    private boolean stickMounted = false;

    @BeforeEach
    void startHal() {
        HAL.initialize();
    }

    /** The alert is shared by every test in the JVM. */
    @AfterEach
    void turnTheAlertOff() {
        stickMounted = true;
        RobotStorageLog log = log(folder);
        log.start();
        putAt(log, 1);
        log.end();
        assertFalse(LogCapture.alertOn("Robot/NoUsbStick"));
    }

    private RobotStorageLog log(Path where) {
        return new RobotStorageLog(where, () -> freeBytes, () -> stickMounted);
    }

    private static void putAt(RobotStorageLog log, double secs) {
        log.putTable(new LogTable((long) (secs * 1e9)));
    }

    private void file(String name, int ageHours) throws IOException {
        Path file = Files.writeString(folder.resolve(name), "x");
        Files.setLastModifiedTime(
                file, FileTime.fromMillis(System.currentTimeMillis() - ageHours * 3_600_000L));
    }

    private List<String> names() throws IOException {
        try (Stream<Path> files = Files.list(folder)) {
            return files.map(file -> file.getFileName().toString()).sorted().toList();
        }
    }

    private static String alertText() {
        return Arrays.stream(AlertSim.getActive())
                .filter(alert -> alert.id.equals("Robot/NoUsbStick"))
                .findFirst()
                .orElseThrow()
                .text;
    }

    @Test
    void deletesTheOldestLogsAndNothingElseUntilThereIsSpace() throws IOException {
        file("oldest.wpilog", 4);
        file("old.wpilog", 3);
        file("new.wpilog", 1);
        file("Q1.summary.json", 9);
        // Each deleted log gives back 300 MB, so two have to go.
        RobotStorageLog log =
                new RobotStorageLog(
                        folder,
                        () -> {
                            try {
                                long left = names().stream().filter(n -> !n.startsWith("akit")).count();
                                return 500_000_000L + (4 - left) * 300_000_000L;
                            } catch (IOException e) {
                                throw new IllegalStateException(e);
                            }
                        },
                        () -> false);
        log.start();
        log.end();
        assertEquals(
                List.of("Q1.summary.json", "new.wpilog"),
                names().stream().filter(name -> !name.startsWith("akit")).toList());
    }

    @Test
    void deletesNothingWhenThereIsSpace() throws IOException {
        file("oldest.wpilog", 4);
        RobotStorageLog log = log(folder);
        log.start();
        log.end();
        assertTrue(names().contains("oldest.wpilog"));
        assertEquals(2, names().size());
    }

    @Test
    void stopsBeforeTheStorageIsFull() throws IOException {
        RobotStorageLog log = log(folder);
        log.start();
        putAt(log, 1);
        assertTrue(alertText().contains("saved on the robot, in " + folder), alertText());

        freeBytes = RobotStorageLog.FREE_MIN_BYTES - 1;
        putAt(log, 2);
        assertTrue(alertText().contains("no log is being saved"), alertText());
        long size = Files.size(folder.resolve(names().get(0)));
        for (int i = 3; i < 200; i++) {
            putAt(log, i);
        }
        log.end();
        assertEquals(size, Files.size(folder.resolve(names().get(0))));
    }

    @Test
    void writesNothingWhenTheStorageStartsFull() throws IOException {
        freeBytes = 0;
        RobotStorageLog log = log(folder);
        log.start();
        putAt(log, 1);
        log.end();
        assertTrue(names().isEmpty());
        assertTrue(alertText().contains("no log is being saved"), alertText());
    }

    @Test
    void aFolderThatCannotBeWrittenDoesNotThrow() throws IOException {
        // A file where the folder should be: also fails for root, unlike a read-only folder.
        Path blocked = Files.writeString(folder.resolve("blocked"), "x");
        RobotStorageLog log = log(blocked);
        log.start();
        putAt(log, 1);
        log.end();
        assertTrue(alertText().contains("no log is being saved"), alertText());
    }

    @Test
    void aStickInTimeClearsTheAlertAndALaterOneDoesNot() {
        RobotStorageLog late = log(folder);
        late.start();
        putAt(late, 1);
        stickMounted = true;
        putAt(late, 20);
        assertTrue(LogCapture.alertOn("Robot/NoUsbStick"));
        late.end();

        stickMounted = false;
        RobotStorageLog inTime = log(folder);
        inTime.start();
        putAt(inTime, 1);
        assertTrue(LogCapture.alertOn("Robot/NoUsbStick"));
        stickMounted = true;
        putAt(inTime, 5);
        assertFalse(LogCapture.alertOn("Robot/NoUsbStick"));
        stickMounted = false;
        putAt(inTime, 30);
        assertFalse(LogCapture.alertOn("Robot/NoUsbStick"));
        inTime.end();
    }
}
