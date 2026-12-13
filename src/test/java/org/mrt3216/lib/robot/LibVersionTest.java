// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Properties;
import org.junit.jupiter.api.Test;

class LibVersionTest {
    @Test
    void missingFileGivesUnknown() {
        LibVersion v = LibVersion.fromProperties(new Properties());
        assertEquals("unknown", v.sha());
        assertEquals("unknown", v.date());
        assertEquals("Unknown", v.dirty());
    }

    @Test
    void readsShaDateAndDirtyFlag() {
        Properties p = new Properties();
        p.setProperty("sha", "abc123");
        p.setProperty("date", "2026-12-10T07:00:00-07:00");
        p.setProperty("dirty", "1");
        LibVersion v = LibVersion.fromProperties(p);
        assertEquals("abc123", v.sha());
        assertEquals("2026-12-10T07:00:00-07:00", v.date());
        assertEquals("Uncommitted changes", v.dirty());
        p.setProperty("dirty", "0");
        assertEquals("All changes committed", LibVersion.fromProperties(p).dirty());
    }

    @Test
    void loadNeverThrowsWithoutTheFile() {
        // Lib's own build has no generated file.
        LibVersion.load();
    }
}
