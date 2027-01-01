// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.lang.ref.Reference;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * What a new match clears and what it keeps, which driver station changes are one event and not one
 * per loop, JSON for odd values, and a file writer that cannot write.
 */
class MatchSummaryEdgeTest {
    private static final String EMPTY =
            "{\"minBatteryVolts\":null,\"brownouts\":0,\"loopOverruns\":0,\"worstLoopSecs\":0.0,"
                    + "\"canDisconnects\":{},\"vision\":{},\"alertsRaised\":{},"
                    + "\"peakMotorTempCelsius\":{}}";

    private final MatchSummary summary = new MatchSummary(0.03);

    private void assertHas(String part) {
        String json = summary.toJson();
        assertTrue(json.contains(part), () -> "expected " + part + " in " + json);
    }

    @Test
    void aNewMatchStartsWithEverythingEmpty() {
        assertEquals(EMPTY, summary.toJson());
        summary.recordBattery(7.0);
        summary.recordBrownedOut(true);
        summary.recordLoopPeriod(0.5);
        summary.recordConnection("gyro", true);
        summary.recordConnection("gyro", false);
        summary.recordVision("front", 1, 1);
        summary.recordAlert("over", true);
        summary.recordAlert("over", false);
        summary.recordMotorTemperature("arm", 60.0);
        summary.startMatch("EVENT_QUALIFICATION1_1");
        // The alert is off by now, so it belongs to before the match.
        assertEquals(EMPTY, summary.toJson());
    }

    @Test
    void whatWasAlreadyWrongIsNotANewEventInTheNextMatch() {
        summary.recordAlert("Drive/GyroDisconnected", true);
        summary.recordConnection("gyro", true);
        summary.reset();
        summary.recordAlert("Drive/GyroDisconnected", true);
        assertHas("\"alertsRaised\":{}");
        // Connected before the match, dropped in it.
        summary.recordConnection("gyro", false);
        assertHas("\"canDisconnects\":{\"gyro\":1}");
    }

    @Test
    void aBrownoutThatRunsIntoTheNextMatchCountsThereToo() {
        summary.recordBrownedOut(true);
        summary.startMatch("EVENT_QUALIFICATION2_1");
        summary.recordBrownedOut(true);
        summary.recordBrownedOut(true);
        assertHas("\"brownouts\":1");
    }

    @Test
    void theWorstLoopIsNotTheLastOne() {
        summary.recordLoopPeriod(0.08);
        summary.recordLoopPeriod(0.02);
        assertHas("\"worstLoopSecs\":0.08");
    }

    @Test
    void aCameraThatOnlyRejectsIsListed() {
        summary.recordVision("side", 0, 2);
        assertHas("\"vision\":{\"side\":{\"accepted\":0,\"rejected\":2}}");
    }

    @Test
    void eachDriverStationChangeIsOneEvent() {
        List<String> written = new ArrayList<>();
        summary.setOutput((name, json) -> written.add(json), "m.json");
        assertNull(summary.updateDriverStation(true, true, false, false, false));
        assertNull(summary.updateDriverStation(true, true, false, false, false), "still disabled");
        assertEquals("E-stop", summary.updateDriverStation(true, true, true, false, false));
        assertNull(summary.updateDriverStation(true, true, true, false, false), "still E-stopped");
        assertEquals("DS disconnect", summary.updateDriverStation(true, false, true, false, false));
        assertNull(summary.updateDriverStation(true, false, true, false, false), "still gone");
        assertNull(summary.updateDriverStation(true, true, false, false, false));
        assertEquals("E-stop", summary.updateDriverStation(true, true, true, false, false));
        assertEquals(3, written.size());
    }

    @Test
    void theFileNameHasNoCharacterThatAFolderCannotHold() {
        List<String> names = new ArrayList<>();
        summary.setOutput((name, json) -> names.add(name), "m.json");
        summary.startMatch("../My Event:1_QUALIFICATION12_1");
        summary.updateDriverStation(true, true, false, true, false);
        summary.updateDriverStation(true, true, false, false, false);
        assertEquals(List.of(".._My_Event_1_QUALIFICATION12_1.summary.json"), names);
    }

    @Test
    void oddValuesStillMakeValidJson() {
        summary.recordLoopPeriod(Double.POSITIVE_INFINITY);
        assertHas("\"worstLoopSecs\":null");
        summary.recordMotorTemperature("a\nb\rc\td\u0001e", 30.0);
        assertHas("{\"a\\nb\\rc\\td\\u0001e\":30.0}");
    }

    // --- The file writer ---------------------------------------------------------------------

    /** Waits for a file that only holds {@code content} once it is complete. */
    private static void awaitFile(Path file, String content) throws Exception {
        long deadline = System.nanoTime() + 60_000_000_000L;
        while (!content.equals(readOrEmpty(file))) {
            assertTrue(System.nanoTime() < deadline, "never written: " + file);
            Thread.sleep(5);
        }
    }

    private static String readOrEmpty(Path file) {
        try {
            return Files.readString(file);
        } catch (IOException e) {
            return "";
        }
    }

    @Test
    void theFileIsUtf8AndItsThreadDoesNotKeepTheProgramAlive(@TempDir Path directory)
            throws Exception {
        // Kept to the end: the thread of a writer that was collected as garbage ends.
        MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
        writer.write("a.json", "{\"caf\u00e9\":1}");
        awaitFile(directory.resolve("a.json"), "{\"caf\u00e9\":1}");
        List<Thread> writers =
                Thread.getAllStackTraces().keySet().stream()
                        .filter(thread -> thread.getName().equals("MatchSummaryWriter"))
                        .toList();
        Reference.reachabilityFence(writer);
        assertTrue(!writers.isEmpty() && writers.stream().allMatch(Thread::isDaemon));
    }

    @Test
    void aWriteThatFailsLeavesTheOlderFileAndHurtsNobody(@TempDir Path directory) throws Exception {
        List<Throwable> uncaught = new CopyOnWriteArrayList<>();
        Thread.UncaughtExceptionHandler before = Thread.getDefaultUncaughtExceptionHandler();
        Thread.setDefaultUncaughtExceptionHandler(
                (thread, failure) -> {
                    if (thread.getName().equals("MatchSummaryWriter")) {
                        uncaught.add(failure);
                    }
                });
        try {
            MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(directory);
            writer.write("a.json", "older");
            awaitFile(directory.resolve("a.json"), "older");
            // A folder in the temporary file's place: the new content has nowhere to go first.
            Files.createDirectory(directory.resolve("a.json.tmp"));
            writer.write("a.json", "newer");
            // Writes happen in order, so once this one is there the failed one is over.
            writer.write("b.json", "next");
            awaitFile(directory.resolve("b.json"), "next");
            assertEquals("older", readOrEmpty(directory.resolve("a.json")));
            assertEquals(List.of(), uncaught);
        } finally {
            Thread.setDefaultUncaughtExceptionHandler(before);
        }
    }
}
