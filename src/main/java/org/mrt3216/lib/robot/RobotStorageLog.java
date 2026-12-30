// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Comparator;
import java.util.function.BooleanSupplier;
import java.util.function.LongSupplier;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.util.Alert;

/**
 * The log on the robot's own storage, for a start without a USB stick. It never fills the storage:
 * it deletes the oldest logs before it starts, and stops while there is still space left. All of it
 * runs on AdvantageKit's log thread, never in the robot loop.
 */
final class RobotStorageLog extends WPILOGWriter {
    /** Old logs are deleted until this much is free. */
    static final long FREE_AT_START_BYTES = 1_000_000_000L;

    /** Logging stops below this. */
    static final long FREE_MIN_BYTES = 500_000_000L;

    private static final long CHECK_NANOS = 1_000_000_000L;

    /** Just under the 15 s AdvantageKit waits: a stick that mounts later gets no log. */
    private static final long STICK_WAIT_NANOS = 14_000_000_000L;

    // Static: Alert IDs are global per JVM.
    private static final Alert alert = new Alert("Robot/NoUsbStick", "", Alert.Level.MEDIUM);

    private final File folder;
    private final LongSupplier freeBytes;
    private final BooleanSupplier stickMounted;
    private boolean saving;
    private boolean stickMissing = true;
    private long firstNanos = -1;
    private long lastCheckNanos;

    RobotStorageLog(Path folder) {
        this(folder, folder.toFile()::getUsableSpace, RobotStorageLog::stickMounted);
    }

    RobotStorageLog(Path folder, LongSupplier freeBytes, BooleanSupplier stickMounted) {
        super(folder.toString());
        withNoCompression(); // the Logs site reads .wpilog, not .wpilogxz
        this.folder = folder.toFile();
        this.freeBytes = freeBytes;
        this.stickMounted = stickMounted;
    }

    /** Whether AdvantageKit can log to a stick right now: {@code /U} is a mounted, writable drive. */
    static boolean stickMounted() {
        try {
            return Files.isWritable(Path.of("/U"))
                    && Files.readString(Path.of("/proc/mounts")).contains(" /U ");
        } catch (IOException e) {
            return false;
        }
    }

    @Override
    public void start() {
        folder.mkdirs();
        File[] logs = folder.listFiles(file -> file.isFile() && file.getName().endsWith(".wpilog"));
        if (logs != null) {
            Arrays.sort(logs, Comparator.comparingLong(File::lastModified));
            for (int i = 0; i < logs.length && freeBytes.getAsLong() < FREE_AT_START_BYTES; i++) {
                logs[i].delete();
            }
        }
        saving = freeBytes.getAsLong() >= FREE_MIN_BYTES;
        if (saving) {
            super.start();
        }
        updateAlert();
    }

    @Override
    public void putTable(LogTable table) {
        long now = table.getTimestampNanos();
        if (firstNanos < 0) {
            firstNanos = now;
        }
        if (now - lastCheckNanos >= CHECK_NANOS) {
            lastCheckNanos = now;
            if (now - firstNanos < STICK_WAIT_NANOS && stickMounted.getAsBoolean()) {
                stickMissing = false;
            }
            if (freeBytes.getAsLong() < FREE_MIN_BYTES) {
                end();
            }
            updateAlert();
        }
        if (saving) {
            super.putTable(table);
        }
    }

    @Override
    public void end() {
        if (saving) {
            saving = false;
            super.end();
        }
    }

    private void updateAlert() {
        alert.setText(
                saving && !getFailedFault()
                        ? "No USB stick: the log is saved on the robot, in " + folder
                                + ". Ignore AdvantageKit's \"no data will be saved\"."
                        : "No USB stick, and no log is being saved: the robot's storage is nearly full"
                                + " or cannot be written.");
        alert.set(stickMissing);
    }
}
