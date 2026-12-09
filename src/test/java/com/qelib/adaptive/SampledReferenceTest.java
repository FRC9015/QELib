package com.qelib.adaptive;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class SampledReferenceTest {
    private static ReferenceSample state(double x, double y, double heading, double vx, double vy,
            double omega, double ax, double ay, double alpha) {
        return new ReferenceSample(new Pose2d(x, y, Rotation2d.fromRadians(heading)), vx, vy, omega, ax, ay, alpha);
    }

    private static ReferenceSample rest(double x, double heading) {
        return state(x, 0, heading, 0, 0, 0, 0, 0, 0);
    }

    private static SampledReference.Knot knot(double t, ReferenceSample sample) {
        return new SampledReference.Knot(t, sample);
    }

    @Test
    void preservesEndpointsAndClampsOnlyFiniteOutOfRangeTimes() {
        var start = rest(0, 0);
        var end = rest(2, 1);
        var path = new SampledReference(List.of(knot(0, start), knot(2, end)));
        assertEquals(2, path.durationSeconds());
        assertEquals(start, path.sample(-1));
        assertEquals(start, path.sample(0));
        assertEquals(end, path.sample(2));
        assertEquals(end, path.sample(10));
        assertThrows(IllegalArgumentException.class, () -> path.sample(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> path.sample(Double.POSITIVE_INFINITY));
    }

    @Test
    void quinticInterpolationMatchesIndependentRestToRestPolynomial() {
        var path = new SampledReference(List.of(knot(0, rest(0, 0)), knot(2, rest(2, 1))));
        for (int i = 1; i < 100; ++i) {
            double t = 2.0 * i / 100.0;
            double u = t / 2.0;
            double position = 10 * Math.pow(u, 3) - 15 * Math.pow(u, 4) + 6 * Math.pow(u, 5);
            double velocity = 30 * u * u - 60 * Math.pow(u, 3) + 30 * Math.pow(u, 4);
            double acceleration = 60 * u - 180 * u * u + 120 * Math.pow(u, 3);
            var actual = path.sample(t);
            assertEquals(2 * position, actual.pose().getX(), 1e-12);
            assertEquals(velocity, actual.vx(), 1e-12);
            assertEquals(acceleration / 2, actual.ax(), 1e-12);
            assertEquals(position, actual.pose().getRotation().getRadians(), 1e-12);
            assertEquals(velocity / 2, actual.omega(), 1e-12);
            assertEquals(acceleration / 4, actual.alpha(), 1e-12);
        }
    }

    @Test
    void derivativesAgreeWithFiniteDifferencesForGeneralKnots() {
        var a = state(0, 2, .2, .3, -.1, .2, .2, -.3, .1);
        var b = state(2, -1, 1, -.2, .4, -.1, -.1, .2, -.2);
        var path = new SampledReference(List.of(knot(0, a), knot(3, b)));
        double h = 1e-5;
        for (double t : new double[] {.1, .7, 1.5, 2.9}) {
            var before = path.sample(t - h);
            var at = path.sample(t);
            var after = path.sample(t + h);
            assertEquals(at.vx(), (after.pose().getX() - before.pose().getX()) / (2 * h), 1e-7);
            assertEquals(at.vy(), (after.pose().getY() - before.pose().getY()) / (2 * h), 1e-7);
            assertEquals(at.omega(), (after.pose().getRotation().getRadians()
                    - before.pose().getRotation().getRadians()) / (2 * h), 1e-7);
            assertEquals(at.ax(), (after.vx() - before.vx()) / (2 * h), 1e-7);
            assertEquals(at.ay(), (after.vy() - before.vy()) / (2 * h), 1e-7);
            assertEquals(at.alpha(), (after.omega() - before.omega()) / (2 * h), 1e-7);
        }
    }

    @Test
    void turnInPlaceAndDwellRetainDistinctTimeIntervals() {
        var path = new SampledReference(List.of(
                knot(0, rest(1, 0)), knot(1, rest(1, 0)),
                knot(2, rest(1, Math.PI / 2)), knot(3, rest(1, Math.PI / 2))));
        assertEquals(0, path.sample(.5).omega(), 1e-12);
        assertEquals(1, path.sample(1.5).pose().getX(), 1e-12);
        assertEquals(0, path.sample(1.5).vx(), 1e-12);
        assertEquals(Math.PI / 4, path.sample(1.5).pose().getRotation().getRadians(), 1e-12);
        assertTrue(path.sample(1.5).omega() > 0);
        assertEquals(0, path.sample(2.5).omega(), 1e-12);
    }

    @Test
    void unwrapsSmallHeadingCrossingAndPreservesOrderedFullTurnWithIntermediateKnots() {
        var wrap = new SampledReference(List.of(knot(0, rest(0, Math.toRadians(170))),
                knot(1, rest(0, Math.toRadians(-170)))));
        assertEquals(Math.PI, wrap.sample(.5).pose().getRotation().getRadians(), 1e-12);
        assertTrue(wrap.sample(.5).omega() > 0);
        var full = new SampledReference(List.of(knot(0, rest(0, 0)), knot(1, rest(0, Math.PI / 2)),
                knot(2, rest(0, Math.PI)), knot(3, rest(0, -Math.PI / 2)), knot(4, rest(0, 0))));
        assertEquals(7 * Math.PI / 4, full.sample(3.5).pose().getRotation().getRadians(), 1e-12);
    }

    @Test
    void copiesInputCollectionAndRejectsMalformedData() {
        var input = new ArrayList<>(List.of(knot(0, rest(0, 0)), knot(1, rest(1, 0))));
        var path = new SampledReference(input);
        input.clear();
        assertEquals(1, path.durationSeconds());
        assertThrows(IllegalArgumentException.class, () -> new SampledReference(List.of()));
        assertThrows(IllegalArgumentException.class, () -> new SampledReference(List.of(knot(0, rest(0, 0)))));
        assertThrows(IllegalArgumentException.class, () -> new SampledReference(List.of(knot(1, rest(0, 0)), knot(2, rest(1, 0)))));
        assertThrows(IllegalArgumentException.class, () -> new SampledReference(List.of(knot(0, rest(0, 0)), knot(0, rest(1, 0)))));
        assertThrows(IllegalArgumentException.class, () -> new SampledReference(List.of(knot(0, rest(0, 0)), knot(1, rest(0, Math.PI)))));
        assertThrows(IllegalArgumentException.class, () -> knot(Double.NaN, rest(0, 0)));
        assertThrows(IllegalArgumentException.class, () -> state(0, 0, 0, Double.NaN, 0, 0, 0, 0, 0));
        assertThrows(IllegalArgumentException.class, () -> state(Double.POSITIVE_INFINITY, 0, 0, 0, 0, 0, 0, 0, 0));
    }
}
