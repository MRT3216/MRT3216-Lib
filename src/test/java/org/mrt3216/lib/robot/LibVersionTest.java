// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Properties;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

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

    @Test
    void loadReadsTheFileTheBuildPutsNextToTheClasses(@TempDir Path resources) throws Exception {
        Files.writeString(
                resources.resolve("mrtlib-version.properties"), "sha=abc123\ndate=2026-12-10\ndirty=0\n");
        URL classes = LibVersion.class.getProtectionDomain().getCodeSource().getLocation();
        URL[] robotJar = {resources.toUri().toURL(), classes};
        try (URLClassLoader loader =
                new URLClassLoader(robotJar, ClassLoader.getPlatformClassLoader())) {
            Object version =
                    loader.loadClass(LibVersion.class.getName()).getMethod("load").invoke(null);
            assertEquals(
                    new LibVersion("abc123", "2026-12-10", "All changes committed").toString(),
                    version.toString());
        }
    }
}
