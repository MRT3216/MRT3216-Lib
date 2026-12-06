// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class ModuleIOTalonFXTest {
    @Test
    void couplingRatioIsInWheelRotationsPerModuleRotation() {
        // Testy (SDS MK4i L2-style): kCoupleRatio 3.5714, drive ratio 6.746.
        // One full module rotation turns the wheel about 0.53 rotations.
        assertEquals(0.529, ModuleIOTalonFX.couplingRatio(3.5714285714285716, 6.746031746031747), 1e-3);
    }
}
