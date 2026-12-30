// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.auto;

import bline.commands.FollowPath;
import bline.path.Path;
import org.mrt3216.lib.util.AllianceFlipUtil;

/**
 * Makes the commands that follow BLine paths, on the side of the field of the robot's alliance. From
 * {@link AutoSetup#configureBLine}.
 *
 * <p>BLine's own flip is always half a turn about the field center, whatever its {@code
 * FlippingUtil.symmetryType} says. That is wrong on a mirrored field, so there the path is also
 * reflected across the width: the two together are the mirror image.
 *
 * <p>A command that an event marker starts ({@link FollowPath#registerEventTrigger(String,
 * org.wpilib.command3.Command)}) keeps running when the path ends or is cancelled, unlike with
 * PathPlanner. The auto has to end it: cancel it after the path, and in {@code whenCanceled}.
 */
public final class BLineFollower {
    private final FollowPath.Builder builder;

    BLineFollower(FollowPath.Builder builder) {
        this.builder = builder.withShouldFlip(AllianceFlipUtil::shouldFlip);
    }

    /** Follows a path from {@link BLinePaths}. The alliance is read each time the command starts. */
    public FollowPath build(Path path) {
        return builder.build(path)
                .withShouldMirror(
                        () ->
                                AllianceFlipUtil.shouldFlip()
                                        && AllianceFlipUtil.symmetry() == AllianceFlipUtil.Symmetry.MIRRORED);
    }
}
