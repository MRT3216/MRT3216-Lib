// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.DisabledHeading.State;

/** What the cameras may do to the heading of a disabled robot that stands still. */
class DisabledHeadingTest {
    private DisabledHeading heading = new DisabledHeading(2);
    private double now = 100.0;

    private void loop(double yawRate) {
        now += 0.05;
        heading.update(now, true, yawRate);
    }

    /** Loops in which each camera says how far off the heading is, degrees; NaN for a camera that sees nothing. */
    private State sees(int count, double first, double second) {
        for (int i = 0; i < count; i++) {
            loop(0.0);
            double[] cameras = {first, second};
            for (int camera = 0; camera < 2; camera++) {
                if (!Double.isNaN(cameras[camera])) {
                    double robotDeg = 175.0;
                    heading.addSample(
                            camera, now, Math.toRadians(robotDeg + cameras[camera]), Math.toRadians(robotDeg));
                }
            }
        }
        return heading.decide(HeadingSource.GUESS, true);
    }

    private void assertTurns(double degrees) {
        assertEquals(State.AGREED, heading.state());
        assertEquals(degrees, Math.toDegrees(heading.correction().orElseThrow()), 1e-6);
    }

    @Test
    void eitherCameraIsEnough() {
        for (double degrees : new double[] {90.0, -90.0, 2.1, -2.1, 179.0}) {
            heading = new DisabledHeading(2);
            assertEquals(State.WAITING, sees(9, degrees, Double.NaN));
            sees(6, degrees, Double.NaN);
            assertTurns(degrees);
            heading = new DisabledHeading(2);
            sees(15, Double.NaN, degrees);
            assertTurns(degrees);
        }
    }

    @Test
    void aHeadingWithinTwoDegreesIsRight() {
        for (double degrees : new double[] {0.0, 1.9, -1.9}) {
            heading = new DisabledHeading(2);
            assertEquals(State.AGREED, sees(15, degrees, degrees));
            assertTrue(heading.correction().isEmpty());
        }
    }

    /** Also when the other one has only a single view, which is not enough to say anything by itself. */
    @Test
    void anotherCameraMayBeFourDegreesFromIt() {
        for (int views : new int[] {1, 15}) {
            for (double apart : new double[] {3.9, -3.9, 4.1, -4.1, 180.0}) {
                heading = new DisabledHeading(2);
                sees(15 - views, 179.0, Double.NaN);
                State state = sees(views, 179.0, 179.0 + apart);
                assertEquals(
                        Math.abs(apart) < 4.0 ? State.AGREED : State.CAMERAS_DISAGREE,
                        state,
                        apart + " apart, " + views + " views");
                assertEquals(Math.abs(apart) < 4.0, heading.correction().isPresent());
            }
        }
    }

    @Test
    void onlyOfARobotThatStandsStill() {
        for (double rate : new double[] {0.04, -0.04, 0.06, -0.06, Double.NaN}) {
            heading = new DisabledHeading(2);
            sees(15, 90.0, 90.0);
            loop(rate);
            boolean still = Math.abs(rate) < 0.05;
            assertEquals(still ? State.AGREED : State.OFF, heading.decide(HeadingSource.GUESS, true), "" + rate);
            assertEquals(still, heading.correction().isPresent());
            loop(0.0);
            assertEquals(
                    still ? State.AGREED : State.WAITING,
                    heading.decide(HeadingSource.GUESS, true),
                    "what was seen before it turned does not count");
        }
    }

    /** Until one view says otherwise, from whichever camera, also of a robot that moves. */
    @Test
    void howLongTheHeadingIsKnownToBeRight() {
        for (int camera = 0; camera < 2; camera++) {
            for (double off : new double[] {3.9, -3.9, 4.1, -4.1, 180.0, Double.NaN}) {
                for (double rate : new double[] {0.0, 1.0}) {
                    heading = new DisabledHeading(2);
                    sees(15, 0.0, 0.0);
                    assertTrue(!heading.isHeadingRight(2.0), "not before it was confirmed");
                    heading.headingConfirmed();
                    loop(rate);
                    assertTrue(heading.isHeadingRight(2.0));
                    heading.addSample(camera, now, Math.toRadians(175.0 + off), Math.toRadians(175.0));
                    assertEquals(Math.abs(off) < 4.0, heading.isHeadingRight(2.0), off + " off");
                    assertEquals(!(Math.abs(off) < 4.0), heading.isHeadingDoubted(2.0), off + " off");
                    loop(0.0);
                    heading.addSample(camera, now, 0.0, 0.0);
                    assertEquals(Math.abs(off) < 4.0, heading.isHeadingRight(2.0), "one good view is not enough");
                }
            }
        }
        assertTrue(heading.isHeadingDoubted(2.0));
        heading.headingConfirmed();
        assertTrue(!heading.isHeadingDoubted(2.0), "steady views deny it");
        double confirmed = now;
        heading.update(confirmed + 1.99, true, 0.0);
        assertTrue(heading.isHeadingRight(2.0));
        heading.update(confirmed + 2.01, true, 0.0);
        assertTrue(!heading.isHeadingRight(2.0), "too long ago");
        heading.headingConfirmed();
        heading.headingSet();
        assertTrue(!heading.isHeadingRight(2.0), "another heading");
        heading.headingConfirmed(); // turned by the cameras
        heading.addSample(0, now, 1.0, 0.0); // taken before, and measured against the old heading
        assertTrue(heading.isHeadingRight(2.0));
        heading.update(now, false, 0.0);
        heading.update(now, true, 0.0);
        assertTrue(!heading.isHeadingRight(2.0), "enabled in between");
        now = confirmed + 3.0;
        heading.update(now, true, 0.0);
        heading.addSample(0, now, 1.0, 0.0);
        heading.update(now + 1.99, true, 0.0);
        assertTrue(heading.isHeadingDoubted(2.0));
        heading.update(now + 2.01, true, 0.0);
        assertTrue(!heading.isHeadingDoubted(2.0), "too long ago");
        heading.update(now + 1.0, true, 0.0);
        heading.headingSet();
        assertTrue(!heading.isHeadingDoubted(2.0), "another heading");
    }

    @Test
    void theDriversHeadingIsOnlyEverConfirmed() {
        sees(15, 90.0, Double.NaN);
        assertEquals(State.CONTRADICTED, heading.decide(HeadingSource.DRIVER, false));
        assertEquals(State.CONTRADICTED, heading.decide(HeadingSource.DRIVER_CONFIRMED, false));
        assertTrue(heading.correction().isEmpty());
        heading = new DisabledHeading(2);
        sees(15, 1.0, Double.NaN);
        assertEquals(State.AGREED, heading.decide(HeadingSource.DRIVER, false));
        for (HeadingSource other : new HeadingSource[] {HeadingSource.AUTO, HeadingSource.CAMERAS}) {
            heading = new DisabledHeading(2);
            sees(15, 90.0, Double.NaN);
            assertEquals(State.AGREED, heading.decide(other, false), other.name());
            assertEquals(State.CONTRADICTED, heading.decide(other, true), other.name() + ", once enabled");
            assertTrue(heading.correction().isEmpty());
        }
    }
}
