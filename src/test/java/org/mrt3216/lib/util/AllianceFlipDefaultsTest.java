// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.pathplanner.lib.util.FlippingUtil;
import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.mrt3216.lib.SeparateJvm;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;

/** The field a robot flips about when it never calls {@link AllianceFlipUtil#configure}. */
class AllianceFlipDefaultsTest {
    /** Own JVM: other tests configure other fields. */
    @Test
    void withoutConfigureTheFieldIsTheRotational2026One(@TempDir Path directory) throws Exception {
        SeparateJvm.assertPasses(Defaults.class, directory, Map.of());
    }

    /** Run in its own JVM. */
    static final class Defaults {
        public static void main(String[] args) {
            SeparateJvm.finish(Defaults::check);
        }

        private static void check() {
            Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
            double length = AllianceFlipUtil.applyX(0.0, true);
            double width = AllianceFlipUtil.applyY(0.0, true);
            assertEquals(field.getFieldLength(), length, 0.01, "length");
            assertEquals(field.getFieldWidth(), width, 0.01, "width");
            // PathPlanner's own copy starts at the same field.
            assertEquals(FlippingUtil.fieldSizeX, length, 0.01, "PathPlanner's length");
            assertEquals(FlippingUtil.fieldSizeY, width, 0.01, "PathPlanner's width");
        }
    }
}
