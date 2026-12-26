// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Transform3d;

/**
 * A camera that cannot be read says so on the Driver Station. In simulation that text goes to the
 * program's error output from native code, which only another process can read, so the camera runs in
 * a program of its own.
 */
class PhotonVisionReportTest {
    private static final long TIMEOUT_SECS = 120;

    /** The other program: one camera, one loop, one error. */
    static final class OneBadLoop {
        private OneBadLoop() {}

        public static void main(String[] args) {
            HAL.initialize();
            var camera =
                    new VisionIOPhotonVision(new CameraConfig("report-test", Transform3d.ZERO)) {
                        @Override
                        List<PhotonPipelineResult> readFrames() {
                            throw new UnsupportedOperationException("wrong version");
                        }
                    };
            camera.updateInputs(new VisionIO.VisionIOInputs());
            System.out.flush();
            System.err.flush();
            Runtime.getRuntime().halt(0);
        }
    }

    @Test
    void anUnreadableCameraIsReportedToTheDriverStation(@TempDir Path directory)
            throws IOException, InterruptedException {
        Path output = directory.resolve("output.txt");
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        command.addAll(List.of("-cp", System.getProperty("java.class.path"), OneBadLoop.class.getName()));
        Process process =
                new ProcessBuilder(command)
                        .directory(directory.toFile())
                        .redirectErrorStream(true)
                        .redirectOutput(output.toFile())
                        .start();
        boolean ended = process.waitFor(TIMEOUT_SECS, TimeUnit.SECONDS);
        if (!ended) {
            process.destroyForcibly().waitFor();
        }
        String text = Files.readString(output);
        assertTrue(ended, "the other program did not end:\n" + text);
        assertTrue(text.contains("Camera report-test is off: wrong version"), text);
    }
}
