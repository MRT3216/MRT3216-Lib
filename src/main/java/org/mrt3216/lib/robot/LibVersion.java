// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.robot;

import java.io.IOException;
import java.io.InputStream;
import java.util.Properties;

/**
 * Which MRT3216-Lib commit this build contains. {@code mrtlib.gradle} writes
 * {@code mrtlib-version.properties} into the robot's resources at build time; when it is missing
 * (for example in Lib's own unit tests) every value is "unknown".
 *
 * @param sha lib commit SHA
 * @param date lib commit date
 * @param dirty "All changes committed", "Uncommitted changes" or "Unknown"
 */
public record LibVersion(String sha, String date, String dirty) {
    /** Classpath location of the generated file. */
    public static final String RESOURCE = "/mrtlib-version.properties";

    /** @return the version of the lib in this build */
    public static LibVersion load() {
        Properties props = new Properties();
        try (InputStream in = LibVersion.class.getResourceAsStream(RESOURCE)) {
            if (in != null) {
                props.load(in);
            }
        } catch (IOException e) {
            // Fall through to "unknown": a missing version must never stop the robot.
        }
        return fromProperties(props);
    }

    /**
     * @param props the loaded properties (may be empty)
     * @return the version, with "unknown" for anything missing
     */
    static LibVersion fromProperties(Properties props) {
        String dirty =
                switch (props.getProperty("dirty", "")) {
                    case "0" -> "All changes committed";
                    case "1" -> "Uncommitted changes";
                    default -> "Unknown";
                };
        return new LibVersion(
                props.getProperty("sha", "unknown"), props.getProperty("date", "unknown"), dirty);
    }
}
