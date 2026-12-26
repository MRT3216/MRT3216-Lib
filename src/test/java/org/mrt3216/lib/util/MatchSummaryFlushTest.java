// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import jdk.jfr.Recording;
import jdk.jfr.consumer.RecordedEvent;
import jdk.jfr.consumer.RecordingFile;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * That a summary is forced onto the disk and not left in memory, where a robot switched off seconds
 * later loses it. A test cannot cut the power, so this asks Java's flight recorder what was forced.
 *
 * <p>The recorder does not see renames, but the names tell: the file is forced under its temporary
 * name, so before the rename, and then under its own, so after it.
 */
class MatchSummaryFlushTest {
    @Test
    void theSummaryIsForcedToDiskBeforeAndAfterItsRenameAndThenTheFolder(@TempDir Path directory)
            throws Exception {
        Path recorded = directory.resolve("test.jfr");
        try (Recording recording = new Recording()) {
            recording.enable("jdk.FileForce").withoutThreshold();
            // An event with no path, as a profiler running beside the tests would add.
            recording.enable("jdk.JVMInformation");
            recording.start();
            MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
            writer.write("Q12.summary.json", "{}");
            // Writes happen in order, so once this one is there the first is over.
            writer.write("next.json", "{}");
            long deadline = System.nanoTime() + 60_000_000_000L;
            while (!Files.exists(directory.resolve("next.json"))) {
                assertTrue(System.nanoTime() < deadline, "never written");
                Thread.sleep(5);
            }
            recording.stop();
            recording.dump(recorded);
        }
        List<RecordedEvent> forced =
                RecordingFile.readAllEvents(recorded).stream()
                        // Another recording, such as a profiler's, adds its own events to this one.
                        .filter(event -> event.getEventType().getName().equals("jdk.FileForce"))
                        .filter(event -> event.getString("path") != null)
                        .filter(event -> event.getString("path").startsWith(directory.toString()))
                        .toList();
        // Under its temporary name, so before the rename.
        assertTrue(!forced.isEmpty(), "nothing was forced to disk");
        assertEquals(
                directory.resolve("Q12.summary.json.tmp").toString(), forced.get(0).getString("path"));
        assertTrue(forced.get(0).getBoolean("metaData"), "the file's size was not forced");
        // On a FAT stick the new name has no size or place on the disk before this.
        assertTrue(forced.size() >= 2, "the renamed file was not forced");
        assertEquals(directory.resolve("Q12.summary.json").toString(), forced.get(1).getString("path"));
        assertTrue(forced.get(1).getBoolean("metaData"), "the renamed file's size was not forced");
        // Windows cannot force a folder.
        if (!System.getProperty("os.name").startsWith("Windows")) {
            assertTrue(forced.size() >= 3, "the folder was not forced");
            assertEquals(directory.toString(), forced.get(2).getString("path"));
            assertTrue(forced.get(2).getBoolean("metaData"), "the folder's names were not forced");
        }
    }
}
