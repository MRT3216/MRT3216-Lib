// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** The counting rules, the JSON, and which driver station changes write a file. */
class MatchSummaryTest {
    /** Collects writes instead of touching the disk. */
    private static final class FakeWriter implements MatchSummaryWriter {
        final List<String> names = new ArrayList<>();
        final List<String> contents = new ArrayList<>();

        @Override
        public void write(String fileName, String json) {
            names.add(fileName);
            contents.add(json);
        }
    }

    @Test
    void tracksLowestBatteryAndIgnoresNoReading() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordBattery(12.4);
        s.recordBattery(7.1);
        s.recordBattery(0.0);
        s.recordBattery(11.0);
        assertTrue(s.toJson().contains("\"minBatteryVolts\":7.1"));
    }

    @Test
    void noBatteryReadingIsNullNotNaN() {
        assertTrue(new MatchSummary(0.03).toJson().contains("\"minBatteryVolts\":null"));
    }

    @Test
    void countsEachBrownoutOnce() {
        MatchSummary s = new MatchSummary(0.03);
        for (boolean b : new boolean[] {false, true, true, false, true}) {
            s.recordBrownedOut(b);
        }
        assertTrue(s.toJson().contains("\"brownouts\":2"));
    }

    @Test
    void countsOnlyLoopsLongerThanTheLimit() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordLoopPeriod(0.02);
        s.recordLoopPeriod(0.03);
        s.recordLoopPeriod(0.08);
        String json = s.toJson();
        assertTrue(json.contains("\"loopOverruns\":1"));
        assertTrue(json.contains("\"worstLoopSecs\":0.08"));
    }

    @Test
    void countsDisconnectsButNotADeviceThatNeverConnected() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordConnection("never", false);
        s.recordConnection("never", false);
        s.recordConnection("gyro", true);
        s.recordConnection("gyro", false);
        s.recordConnection("gyro", true);
        s.recordConnection("gyro", false);
        assertTrue(s.toJson().contains("\"canDisconnects\":{\"gyro\":2}"));
    }

    @Test
    void addsVisionCountsPerCamera() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordVision("front", 2, 1);
        s.recordVision("front", 1, 0);
        s.recordVision("back", 0, 4);
        assertTrue(
                s.toJson()
                        .contains(
                                "\"vision\":{\"back\":{\"accepted\":0,\"rejected\":4},"
                                        + "\"front\":{\"accepted\":3,\"rejected\":1}}"));
    }

    @Test
    void countsAnAlertEachTimeItTurnsOn() {
        MatchSummary s = new MatchSummary(0.03);
        for (boolean on : new boolean[] {true, true, false, true}) {
            s.recordAlert("Drive/GyroDisconnected", on);
        }
        assertTrue(s.toJson().contains("\"alertsRaised\":{\"Drive/GyroDisconnected\":2}"));
    }

    @Test
    void keepsPeakTemperaturePerMotor() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordMotorTemperature("a", 40.0);
        s.recordMotorTemperature("a", 71.5);
        s.recordMotorTemperature("a", 50.0);
        s.recordMotorTemperature("b", 0.0);
        assertTrue(s.toJson().contains("\"peakMotorTempCelsius\":{\"a\":71.5}"));
    }

    @Test
    void resetClearsCounts() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordBrownedOut(true);
        s.recordVision("front", 5, 5);
        s.reset();
        String json = s.toJson();
        assertTrue(json.contains("\"brownouts\":0"));
        assertTrue(json.contains("\"vision\":{}"));
    }

    @Test
    void escapesNamesInJson() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordMotorTemperature("a\"b\\c", 30.0);
        assertTrue(s.toJson().contains("{\"a\\\"b\\\\c\":30.0}"));
    }

    // updateDriverStation(fms, ds, estop, enabled, auto)

    @Test
    void writesWhenAutoEndsAndWhenTeleopEnds() {
        MatchSummary s = new MatchSummary(0.03);
        FakeWriter w = new FakeWriter();
        s.setOutput(w, "Q12.summary.json");
        assertNull(s.updateDriverStation(true, true, false, false, false));
        assertNull(s.updateDriverStation(true, true, false, true, true));
        assertEquals("auto end", s.updateDriverStation(true, true, false, false, true));
        assertNull(s.updateDriverStation(true, true, false, true, false));
        assertEquals("teleop end", s.updateDriverStation(true, true, false, false, false));
        assertEquals(List.of("Q12.summary.json", "Q12.summary.json"), w.names);
        assertTrue(w.contents.get(0).contains("\"writtenAt\":\"auto end\""));
    }

    @Test
    void autoEndingIntoTeleopInOneStepStillWrites() {
        MatchSummary s = new MatchSummary(0.03);
        FakeWriter w = new FakeWriter();
        s.setOutput(w, "m.json");
        s.updateDriverStation(true, true, false, true, true);
        assertEquals("auto end", s.updateDriverStation(true, true, false, true, false));
        assertEquals(1, w.names.size());
    }

    @Test
    void writesOnDriverStationDisconnectAndEStop() {
        MatchSummary s = new MatchSummary(0.03);
        FakeWriter w = new FakeWriter();
        s.setOutput(w, "m.json");
        s.updateDriverStation(true, true, false, true, false);
        assertEquals("DS disconnect", s.updateDriverStation(true, false, false, true, false));
        s.updateDriverStation(true, true, false, true, false);
        assertEquals("E-stop", s.updateDriverStation(true, true, true, false, false));
        assertEquals(2, w.names.size());
    }

    @Test
    void sameMatchKeepsCountsAndANewMatchClearsThemAndRenamesTheFile() {
        MatchSummary s = new MatchSummary(0.03);
        FakeWriter w = new FakeWriter();
        s.setOutput(w, "x.json");
        s.startMatch("Event_Qualification12_1");
        s.recordBrownedOut(true);
        // Disconnect during auto, then auto enabled again under the same match.
        s.updateDriverStation(true, true, false, true, true);
        s.updateDriverStation(true, false, false, false, false);
        s.startMatch("Event_Qualification12_1");
        assertTrue(s.toJson().contains("\"brownouts\":1"));
        assertEquals("Event_Qualification12_1.summary.json", w.names.get(0));

        s.startMatch("Event_Qualification13_1");
        assertTrue(s.toJson().contains("\"brownouts\":0"));
    }

    @Test
    void anAlertThatTurnedOnBeforeTheMatchWasIdentifiedStillCounts() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordAlert("Vision/Camera0/Disconnected", true); // first FMS loop, before startMatch
        s.startMatch("Event_Qualification1_1");
        s.recordAlert("Vision/Camera0/Disconnected", true);
        assertTrue(s.toJson().contains("\"alertsRaised\":{\"Vision/Camera0/Disconnected\":1}"));
    }

    @Test
    void writesWhenTheDropAlsoClearsTheFmsBit() {
        MatchSummary s = new MatchSummary(0.03);
        FakeWriter w = new FakeWriter();
        s.setOutput(w, "m.json");
        s.updateDriverStation(true, true, false, true, false);
        assertEquals("DS disconnect", s.updateDriverStation(false, false, false, false, false));
        assertEquals(1, w.names.size());
    }

    @Test
    void doesNotWriteOutsideAnFmsMatchOrWithoutAWriter() {
        MatchSummary s = new MatchSummary(0.03);
        FakeWriter w = new FakeWriter();
        s.setOutput(w, "m.json");
        s.updateDriverStation(false, true, false, true, false);
        assertEquals("teleop end", s.updateDriverStation(false, true, false, false, false));
        assertTrue(w.names.isEmpty());

        MatchSummary noWriter = new MatchSummary(0.03);
        noWriter.updateDriverStation(true, true, false, true, false);
        assertEquals("teleop end", noWriter.updateDriverStation(true, true, false, false, false));
    }

    @Test
    void firstReadingNeverWrites() {
        MatchSummary s = new MatchSummary(0.03);
        FakeWriter w = new FakeWriter();
        s.setOutput(w, "m.json");
        assertNull(s.updateDriverStation(true, false, true, false, false));
        assertTrue(w.names.isEmpty());
    }

    @Test
    void fileWriterReplacesTheFileAndSkipsAMissingDirectory(@TempDir Path dir) throws Exception {
        MatchSummaryWriter writer = MatchSummaryWriter.toDirectory(dir);
        writer.write("a.summary.json", "{\"v\":1}");
        writer.write("a.summary.json", "{\"v\":2}");
        Path file = dir.resolve("a.summary.json");
        for (int i = 0; i < 100 && !"{\"v\":2}".equals(readOrEmpty(file)); i++) {
            Thread.sleep(20);
        }
        assertEquals("{\"v\":2}", readOrEmpty(file));
        assertTrue(!Files.exists(dir.resolve("a.summary.json.tmp")));

        MatchSummaryWriter missing = MatchSummaryWriter.toDirectory(dir.resolve("nope"));
        missing.write("x.json", "{}"); // must not throw or create the folder
        Thread.sleep(100);
        assertTrue(!Files.exists(dir.resolve("nope")));
    }

    private static String readOrEmpty(Path file) {
        try {
            return Files.readString(file);
        } catch (java.io.IOException e) {
            return "";
        }
    }

    @Test
    void aListOfActiveAlertsCountsEachTimeOneTurnsOn() {
        MatchSummary s = new MatchSummary(0.03);
        s.recordAlert("Own/NotAnAlertObject", true);
        s.recordActiveAlerts("a", "b");
        s.recordActiveAlerts("a");
        s.recordActiveAlerts("a", "b");
        s.recordActiveAlerts();
        // The list says nothing about what was never in it: this one stayed on.
        s.recordAlert("Own/NotAnAlertObject", true);
        assertTrue(
                s.toJson()
                        .contains("\"alertsRaised\":{\"Own/NotAnAlertObject\":1,\"a\":1,\"b\":2}"),
                s.toJson());
    }
}
