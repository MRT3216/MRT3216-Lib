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
 */
class MatchSummaryFlushTest {
    @Test
    void theSummaryIsForcedToDiskBeforeItsRenameAndTheFolderAfter(@TempDir Path directory)
            throws Exception {
        Path recorded = directory.resolve("test.jfr");
        try (Recording recording = new Recording()) {
            recording.enable("jdk.FileForce").withoutThreshold();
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
                        .filter(event -> event.getString("path").startsWith(directory.toString()))
                        .toList();
        // Under its temporary name, so before the rename.
        assertTrue(!forced.isEmpty(), "nothing was forced to disk");
        assertEquals(
                directory.resolve("Q12.summary.json.tmp").toString(), forced.get(0).getString("path"));
        // Windows cannot force a folder.
        if (!System.getProperty("os.name").startsWith("Windows")) {
            assertTrue(forced.size() >= 2, "the folder was not forced");
            assertEquals(directory.toString(), forced.get(1).getString("path"));
        }
    }
}
