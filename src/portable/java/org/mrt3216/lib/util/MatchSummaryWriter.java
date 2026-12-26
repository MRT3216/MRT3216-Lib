// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.channels.FileChannel;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.nio.file.StandardOpenOption;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Where {@link MatchSummary} puts its JSON. The interface keeps file IO out of the unit tests; {@link
 * #toDirectory} is the real one.
 */
public interface MatchSummaryWriter {
    /**
     * Writes one summary. May return before the file exists (the real writer uses a background
     * thread), and must never throw: a full or missing USB stick cannot be allowed to hurt the robot.
     *
     * @param fileName file name only, for example {@code Q12.summary.json}
     * @param json the whole file content
     */
    void write(String fileName, String json);

    /**
     * Writes into {@code directory} on a background thread: the content goes to a temporary file and
     * is then renamed over the final name, so power cut mid-write leaves the older complete file, not
     * half a file. Both steps are forced onto the disk, so a robot switched off after them keeps the
     * file. Does nothing if the directory does not exist (no USB stick), and does not create it.
     *
     * <p>A later write of the same name replaces this writer's own file, never one from before a
     * restart: when {@code Q12.summary.json} is already there at the first write, this writer uses
     * {@code Q12.boot2.summary.json} from then on. So make one writer when the robot code starts. A
     * second file also shows that the code restarted during that match.
     *
     * @param directory the log folder, for example {@code /U/logs}
     * @return the writer
     */
    static MatchSummaryWriter toDirectory(Path directory) {
        // One daemon thread, so writes happen in order and never keep the JVM alive.
        ExecutorService executor =
                Executors.newSingleThreadExecutor(
                        task -> {
                            Thread thread = new Thread(task, "MatchSummaryWriter");
                            thread.setDaemon(true);
                            return thread;
                        });
        // Only used on that thread: the name on disk for each name asked for.
        Map<String, String> namesThisBoot = new HashMap<>();
        return (fileName, json) ->
                executor.execute(
                        () -> {
                            try {
                                if (!Files.isDirectory(directory)) {
                                    return;
                                }
                                String name =
                                        namesThisBoot.computeIfAbsent(
                                                fileName, wanted -> freeName(directory, wanted));
                                Path target = directory.resolve(name);
                                Path temp = directory.resolve(name + ".tmp");
                                writeToDisk(temp, json);
                                try {
                                    Files.move(
                                            temp,
                                            target,
                                            StandardCopyOption.REPLACE_EXISTING,
                                            StandardCopyOption.ATOMIC_MOVE);
                                } catch (java.nio.file.AtomicMoveNotSupportedException e) {
                                    Files.move(
                                            temp,
                                            target,
                                            StandardCopyOption.REPLACE_EXISTING);
                                }
                                forceFolder(directory);
                            } catch (IOException | RuntimeException e) {
                                // Best effort: the summary is also in the log under Summary/.
                            }
                        });
    }

    /** Writes a file and waits until the disk has it: closing it only hands it to the system. */
    private static void writeToDisk(Path file, String text) throws IOException {
        try (FileChannel channel =
                FileChannel.open(
                        file,
                        StandardOpenOption.CREATE,
                        StandardOpenOption.TRUNCATE_EXISTING,
                        StandardOpenOption.WRITE)) {
            ByteBuffer bytes = ByteBuffer.wrap(text.getBytes(StandardCharsets.UTF_8));
            while (bytes.hasRemaining()) {
                channel.write(bytes);
            }
            channel.force(true);
        }
    }

    /** Puts a rename onto the disk. Not possible on Windows, where it is skipped. */
    private static void forceFolder(Path directory) {
        try (FileChannel channel = FileChannel.open(directory, StandardOpenOption.READ)) {
            channel.force(true);
        } catch (IOException e) {
            // The file is complete either way; only its new name may come later.
        }
    }

    /** The first of {@code Q12.summary.json}, {@code Q12.boot2.summary.json}, ... not in the folder. */
    private static String freeName(Path directory, String fileName) {
        String ending = fileName.endsWith(".summary.json") ? ".summary.json" : "";
        String start = fileName.substring(0, fileName.length() - ending.length());
        String name = fileName;
        for (int boot = 2; Files.exists(directory.resolve(name)); boot++) {
            name = start + ".boot" + boot + ending;
        }
        return name;
    }
}
