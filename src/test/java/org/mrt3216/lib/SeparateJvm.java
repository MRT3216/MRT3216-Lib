// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;

/**
 * Runs a check in its own JVM. AdvantageKit's logger starts only once per JVM, so a check that reads
 * the log, replays one or starts a whole robot cannot share the JVM with the other tests.
 *
 * <p>The class that is run has a {@code main} that hands its check to {@link #finish}.
 */
public final class SeparateJvm {
    private static final long TIMEOUT_SECS = 120;
    private static final String PASSED = "separate JVM check passed";

    private SeparateJvm() {}

    /** A check, run by the other JVM's {@code main}. */
    @FunctionalInterface
    public interface Check {
        void run() throws Exception;
    }

    /** Runs {@code check}, reports how it went and ends this JVM whatever threads are left. */
    public static void finish(Check check) {
        int exitCode = 1;
        try {
            check.run();
            System.out.println(PASSED);
            exitCode = 0;
        } catch (Throwable failure) {
            failure.printStackTrace();
        } finally {
            System.out.flush();
            System.err.flush();
            Runtime.getRuntime().halt(exitCode);
        }
    }

    /** Fails, with everything the other JVM printed, unless the check in it passes. */
    public static void assertPasses(
            Class<?> main, Path directory, Map<String, String> environment, String... args)
            throws IOException, InterruptedException {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        // AdvantageKit leaves a file in the temporary folder for AdvantageScope to open.
        command.add("-Djava.io.tmpdir=" + directory);
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        // Commands v3 needs these; GradleRIO passes them to tests, the simulator and the robot.
        command.addAll(List.of("--add-opens", "java.base/jdk.internal.vm=ALL-UNNAMED"));
        command.addAll(List.of("--add-opens", "java.base/java.lang=ALL-UNNAMED"));
        command.addAll(List.of("-cp", System.getProperty("java.class.path"), main.getName()));
        command.addAll(List.of(args));
        Path output = Files.createTempFile("separate-jvm", ".txt");
        try {
            ProcessBuilder builder =
                    new ProcessBuilder(command)
                            .directory(directory.toFile())
                            .redirectErrorStream(true)
                            .redirectOutput(output.toFile());
            builder.environment().putAll(environment);
            Process process = builder.start();
            boolean exited = process.waitFor(TIMEOUT_SECS, TimeUnit.SECONDS);
            if (!exited) {
                process.destroyForcibly().waitFor();
            }
            // Not readString: that throws on a byte that is not UTF-8, and the output would be lost.
            String text = new String(Files.readAllBytes(output), StandardCharsets.UTF_8);
            assertTrue(exited, "the other JVM did not end:\n" + text);
            assertEquals(0, process.exitValue(), "the check in the other JVM failed:\n" + text);
            assertTrue(text.contains(PASSED), "the other JVM ended early:\n" + text);
        } finally {
            Files.deleteIfExists(output);
        }
    }
}
