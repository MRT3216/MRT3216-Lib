// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * What a restart of the robot code, or another USB stick, leaves on disk. Each writer from {@code toDirectory} stands for one
 * boot, because the robot makes exactly one when its code starts.
 */
class MatchSummaryRestartTest {
    private static final String KEY = "EV_QUALIFICATION12_0";

    @TempDir Path sticks;
    /** Where the robot sees the stick that is plugged in. */
    private Path directory;

    @BeforeEach
    void plugInAStick() throws Exception {
        directory = Files.createDirectory(sticks.resolve("U"));
    }
    private int fences = 0;

    /** Writes happen in order on one thread, so once a later file is there the earlier ones are over. */
    private void finish(MatchSummaryWriter writer) throws Exception {
        String name = "fence" + fences++ + ".txt";
        writer.write(name, "x");
        long deadline = System.nanoTime() + 60_000_000_000L;
        while (!Files.exists(directory.resolve(name))) {
            assertTrue(System.nanoTime() < deadline, "never written: " + name);
            Thread.sleep(5);
        }
    }

    private List<String> summaries() throws Exception {
        try (Stream<Path> files = Files.list(directory)) {
            return files.map(file -> file.getFileName().toString())
                    .filter(name -> !name.startsWith("fence"))
                    .sorted()
                    .toList();
        }
    }

    private String read(String name) throws Exception {
        return Files.readString(directory.resolve(name));
    }

    private MatchSummary boot(MatchSummaryWriter writer) {
        MatchSummary summary = new MatchSummary(0.03);
        summary.setOutput(writer, "match.summary.json");
        summary.startMatch(KEY);
        return summary;
    }

    @Test
    void aRestartKeepsTheSummaryFromBeforeIt() throws Exception {
        MatchSummaryWriter firstWriter = MatchSummaryWriter.toDirectory(directory);
        MatchSummary first = boot(firstWriter);
        first.recordBattery(6.1);
        first.recordBrownedOut(true);
        first.updateDriverStation(true, true, false, true, true);
        assertEquals("auto end", first.updateDriverStation(true, true, false, false, true));
        finish(firstWriter);
        String before = read(KEY + ".summary.json");
        assertTrue(before.contains("\"brownouts\":1"), before);

        MatchSummaryWriter secondWriter = MatchSummaryWriter.toDirectory(directory);
        MatchSummary second = boot(secondWriter);
        second.recordBattery(12.2);
        second.updateDriverStation(true, true, false, true, false);
        assertEquals("teleop end", second.updateDriverStation(true, true, false, false, false));
        finish(secondWriter);

        assertEquals(before, read(KEY + ".summary.json"));
        String after = read(KEY + ".boot2.summary.json");
        assertTrue(after.contains("\"minBatteryVolts\":12.2"), after);
        assertTrue(after.contains("\"brownouts\":0"), after);
        assertEquals(List.of(KEY + ".boot2.summary.json", KEY + ".summary.json"), summaries());
    }

    @Test
    void oneBootKeepsReplacingItsOwnFile() throws Exception {
        for (int boot = 1; boot <= 3; boot++) {
            MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
            writer.write("Q12.summary.json", boot + " auto end");
            writer.write("Q13.summary.json", boot + " next match");
            writer.write("Q12.summary.json", boot + " teleop end");
            finish(writer);
        }
        assertEquals(
                List.of(
                        "Q12.boot2.summary.json",
                        "Q12.boot3.summary.json",
                        "Q12.summary.json",
                        "Q13.boot2.summary.json",
                        "Q13.boot3.summary.json",
                        "Q13.summary.json"),
                summaries());
        assertEquals("1 teleop end", read("Q12.summary.json"));
        assertEquals("2 teleop end", read("Q12.boot2.summary.json"));
        assertEquals("3 teleop end", read("Q12.boot3.summary.json"));
    }

    @Test
    void aNameWithAnotherEndingGetsItsBootNumberToo() throws Exception {
        for (int boot = 1; boot <= 2; boot++) {
            MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
            writer.write("EV.1_Q12", boot + "");
            finish(writer);
        }
        assertEquals(List.of("EV.1_Q12", "EV.1_Q12.boot2"), summaries());
    }

    /** The other stick was in the robot for this match too, in another boot. */
    @Test
    void aStickSwappedDuringTheMatchKeepsWhatItHolds() throws Exception {
        MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
        writer.write("Q12.summary.json", "auto end");
        finish(writer);

        Path first = Files.move(directory, sticks.resolve("first"));
        Files.createDirectory(directory);
        Files.writeString(directory.resolve("Q12.summary.json"), "another boot's");
        writer.write("Q12.summary.json", "DS disconnect");
        writer.write("Q12.summary.json", "teleop end");
        finish(writer);
        assertEquals(List.of("Q12.boot2.summary.json", "Q12.summary.json"), summaries());
        assertEquals("another boot's", read("Q12.summary.json"));
        assertEquals("teleop end", read("Q12.boot2.summary.json"));

        // Back to the first one: what it holds is older than the last write, so it stays as well.
        Files.move(directory, sticks.resolve("second"));
        Files.move(first, directory);
        writer.write("Q12.summary.json", "E-stop");
        finish(writer);
        assertEquals("auto end", read("Q12.summary.json"));
        assertEquals("E-stop", read("Q12.boot2.summary.json"));
    }

    @Test
    void aStickPluggedInLateKeepsWhatItHolds() throws Exception {
        Path late = Files.move(directory, sticks.resolve("late"));
        Files.writeString(late.resolve("Q12.summary.json"), "another boot's");
        MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
        writer.write("Q12.summary.json", "auto end"); // no stick
        // The writer has no sign of a write it skipped, so give its thread the time for it.
        Thread.sleep(200);
        Files.move(late, directory);
        writer.write("Q12.summary.json", "teleop end");
        finish(writer);
        assertEquals(List.of("Q12.boot2.summary.json", "Q12.summary.json"), summaries());
        assertEquals("another boot's", read("Q12.summary.json"));
        assertEquals("teleop end", read("Q12.boot2.summary.json"));
    }

    /** A temporary file is what a power cut in the middle of a write leaves: it is not a summary. */
    @Test
    void aHalfWrittenFileFromTheLastBootIsReplaced() throws Exception {
        Files.writeString(directory.resolve("Q12.summary.json.tmp"), "{\"writtenAt\":\"au");
        MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
        writer.write("Q12.summary.json", "{}");
        finish(writer);
        assertEquals(List.of("Q12.summary.json"), summaries());
        assertEquals("{}", read("Q12.summary.json"));
    }
}
