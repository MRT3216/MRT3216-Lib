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
import java.util.Arrays;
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
     * Writes into {@code directory} on a background thread. Does nothing if the directory does not
     * exist (no USB stick), and does not create it.
     *
     * <p>The content goes to a temporary file, is forced onto the disk, and is then renamed over the
     * final name. Where the file system renames in one step, a power cut mid-write leaves the older
     * complete file, not half a file. Where the folder can be forced onto the disk too, a robot
     * switched off after that keeps the new file. The rest is best effort: without a one-step rename a
     * power cut can lose both under the final name, and without a forced folder it can lose the
     * latest.
     *
     * <p>On a FAT stick the new name is only good once the file is forced again after its rename:
     * until then its folder entry has no size or place, for about 30 seconds on Linux, and a power cut
     * loses the old and the new summary. A cut in the moment between the rename and that is still
     * possible. An exFAT stick was not tried.
     *
     * <p>A write only replaces a file that still holds exactly what this writer last put there under
     * that name. Any other file stays, from before a restart or on another USB stick: when {@code
     * Q12.summary.json} is such a file, this writer uses the first free name of {@code
     * Q12.boot2.summary.json}, {@code Q12.boot3.summary.json} and so on. So make one writer when the
     * robot code starts. The number counts files, and does not prove a restart.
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
        record Written(String name, String text) {}
        // Only used on that thread: what was last written for each name asked for.
        Map<String, Written> lastWritten = new HashMap<>();
        return (fileName, json) ->
                executor.execute(
                        () -> {
                            try {
                                if (!Files.isDirectory(directory)) {
                                    return;
                                }
                                Written last = lastWritten.get(fileName);
                                // The stick may have been swapped since the last write.
                                String name =
                                        last != null && holds(directory.resolve(last.name()), last.text())
                                                ? last.name()
                                                : freeName(directory, fileName);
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
                                // The rename happened, whatever the disk says next: the next write replaces it.
                                lastWritten.put(fileName, new Written(name, json));
                                forceRenamed(target);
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

    /**
     * Puts a renamed file's size and place onto the disk under its new name. FAT keeps them in the
     * folder entry, which is new after a rename, and forcing the folder does not write them.
     */
    private static void forceRenamed(Path file) {
        try (FileChannel channel = FileChannel.open(file, StandardOpenOption.WRITE)) {
            channel.force(true);
        } catch (IOException e) {
            // Best effort, such as a stick pulled out just now: the system writes it later by itself. The
            // temporary file is gone by then, so there is nothing to keep.
        }
    }

    /** Puts a rename onto the disk. Not possible on Windows, where it is skipped. */
    private static void forceFolder(Path directory) {
        try (FileChannel channel = FileChannel.open(directory, StandardOpenOption.READ)) {
            channel.force(true);
        } catch (IOException e) {
            // Best effort: the file's content is on the disk, but a power cut may still undo its rename.
        }
    }

    /** Whether the file is there with exactly this text. One that cannot be read is not. */
    private static boolean holds(Path file, String text) {
        try {
            return Arrays.equals(Files.readAllBytes(file), text.getBytes(StandardCharsets.UTF_8));
        } catch (IOException e) {
            return false;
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
