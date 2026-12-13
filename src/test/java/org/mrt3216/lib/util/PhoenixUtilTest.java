// Copyright (c) 2026 FRC Team 3216 (MRT3216)

package org.mrt3216.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.StatusCode;
import java.util.ArrayDeque;
import java.util.Deque;
import java.util.List;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;
import org.wpilib.util.Alert;

/** A Phoenix call that never succeeds must raise a sticky alert, never throw. */
class PhoenixUtilTest {
    /** Returns the given codes in order, then keeps returning the last one; counts calls. */
    private static final class Scripted implements Supplier<StatusCode> {
        private final Deque<StatusCode> codes;
        private StatusCode last;
        int calls;

        Scripted(StatusCode... codes) {
            this.codes = new ArrayDeque<>(List.of(codes));
        }

        @Override
        public StatusCode get() {
            calls++;
            if (!codes.isEmpty()) {
                last = codes.poll();
            }
            return last;
        }
    }

    @Test
    void okOnFirstTryStopsAndRaisesNoAlert() {
        Scripted call = new Scripted(StatusCode.OK);
        assertEquals(StatusCode.OK, PhoenixUtil.tryUntilOk("Test first try", 5, call));
        assertEquals(1, call.calls);
        assertNull(PhoenixUtil.failureAlertFor("Test first try"));
    }

    @Test
    void okOnARetryRaisesNoAlert() {
        Scripted call = new Scripted(StatusCode.RxTimeout, StatusCode.RxTimeout, StatusCode.OK);
        assertEquals(StatusCode.OK, PhoenixUtil.tryUntilOk("Test retry", 5, call));
        assertEquals(3, call.calls);
        assertNull(PhoenixUtil.failureAlertFor("Test retry"));
    }

    @Test
    void neverOkRaisesAStickyAlertAndReturnsTheStatus() {
        Scripted call = new Scripted(StatusCode.RxTimeout);
        StatusCode status = PhoenixUtil.tryUntilOk("Test drive CAN 99: config", 5, call);

        assertEquals(StatusCode.RxTimeout, status);
        assertEquals(5, call.calls);
        Alert alert = PhoenixUtil.failureAlertFor("Test drive CAN 99: config");
        assertTrue(alert.get());
        assertEquals(Alert.Level.HIGH, alert.getLevel());
        assertTrue(alert.getText().startsWith("Test drive CAN 99: config failed"));
        assertTrue(alert.getText().contains(StatusCode.RxTimeout.getName()));
    }

    @Test
    void aSecondFailureOfTheSameStepReusesTheAlert() {
        PhoenixUtil.tryUntilOk("Test repeat", 2, new Scripted(StatusCode.RxTimeout));
        Alert first = PhoenixUtil.failureAlertFor("Test repeat");
        PhoenixUtil.tryUntilOk("Test repeat", 2, new Scripted(StatusCode.EcuIsNotPresent));
        Alert second = PhoenixUtil.failureAlertFor("Test repeat");

        assertEquals(first, second);
        assertTrue(second.get());
        assertTrue(second.getText().contains(StatusCode.EcuIsNotPresent.getName()));
    }
}
