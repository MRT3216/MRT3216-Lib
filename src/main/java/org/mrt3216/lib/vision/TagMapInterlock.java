// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import java.util.Optional;
import java.util.function.BooleanSupplier;
import org.wpilib.command2.button.Trigger;
import org.wpilib.fields.Field;
import org.wpilib.util.Alert;

/**
 * Keeps a practice tag map from steering the robot on a real field. It trips the first time the
 * robot is connected to a field (FMS attached) while a practice map is loaded, or at once when a
 * practice map was set but failed to load (see {@link TagMap#fusionBlocked}), and stays tripped
 * until the code restarts, so a dropped field connection mid-match cannot turn the practice map
 * back on. While tripped, vision poses are dropped ({@link TagMap#gate}) and commands that drive to
 * a tag from the map are disabled.
 *
 * <p>The interlock only sees the field connection when {@link #blocked} runs. A trigger from
 * {@link #guard} calls it on every event-loop pass, and so does the wrapper from {@link
 * TagMap#gate} each time vision reads the heading, so either wiring sees it every loop.
 *
 * <p>Tripping raises the high alert {@code Vision/TagMapBlocked} by itself; nothing else needs to
 * raise it.
 */
public final class TagMapInterlock {
    // Static: Alert IDs are global per JVM, so a second interlock (tests) must share it.
    private static final Alert blockedAlert =
            new Alert(
                    "Vision/TagMapBlocked",
                    "Practice tag map on a real field, or it failed to load: vision fusion and"
                            + " drive-to-tag are off until the code restarts.",
                    Alert.Level.HIGH);

    private final TagMap map;
    private final BooleanSupplier fmsAttached;
    private boolean tripped = false;

    public TagMapInterlock(TagMap map, BooleanSupplier fmsAttached) {
        this.map = map;
        this.fmsAttached = fmsAttached;
        blocked(); // catches a field connection that is already up
    }

    /** True once this interlock has raised the high alert (it stays raised until restart). */
    boolean alertRaised() {
        return tripped;
    }

    /** True once tripped. Checks the field connection on every call. */
    public boolean blocked() {
        if (!tripped && map.fusionBlocked(fmsAttached.getAsBoolean())) {
            tripped = true;
            blockedAlert.set(true); // stays up until restart, like the latch
        }
        return tripped;
    }

    /**
     * The button, but false once tripped: a {@code whileTrue} command bound to it is cancelled when
     * the interlock trips, even while the button is held, and cannot start again. The returned
     * trigger also checks the field connection on every event-loop pass while the button is not
     * held ({@code and} alone would skip the check), so a field connection that comes and goes
     * between presses still trips it.
     */
    public Trigger guard(Trigger button) {
        return button.or(
                        () -> {
                            blocked();
                            return false;
                        })
                .and(() -> !blocked());
    }

    /**
     * The tag layout that commands may drive to, or empty once tripped: a robot on a real field
     * must not drive to a tag position from a practice map.
     */
    public Optional<Field> fieldForDriving() {
        return blocked() ? Optional.empty() : Optional.of(map.field());
    }
}
