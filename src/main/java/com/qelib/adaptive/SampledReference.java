package com.qelib.adaptive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;
import java.util.Objects;

/**
 * An immutable, time-indexed reference with quintic Hermite interpolation.
 * Each knot specifies pose, velocity and acceleration. This keeps interpolation
 * derivatives consistent, including during stationary turns and waits.
 *
 * <p>This is a generic evaluation utility, NOT a Choreo file parser or a collision-
 * checking trajectory generator. Interpolation may overshoot between knots; any
 * generated motion still needs independent feasibility and collision validation.
 * Use the release-matched Choreo sampler for production Choreo trajectories.
 *
 * <p>Heading is unwrapped by the shortest change between consecutive knots.
 * Include intermediate knots for deliberate turns of pi or more; a single pair
 * of equivalent endpoint orientations cannot encode a whole revolution.
 */
public final class SampledReference implements MotionReference {
    public record Knot(double timeSeconds, ReferenceSample sample) {
        public Knot {
            if (!Double.isFinite(timeSeconds) || timeSeconds < 0.0) {
                throw new IllegalArgumentException("Knot time must be finite and nonnegative");
            }
            Objects.requireNonNull(sample, "sample");
        }
    }

    private final List<Knot> knots;
    private final double[] headings;

    public SampledReference(List<Knot> knots) {
        this.knots = List.copyOf(Objects.requireNonNull(knots, "knots"));
        if (this.knots.size() < 2 || this.knots.get(0).timeSeconds() != 0.0) {
            throw new IllegalArgumentException("At least two knots, starting at time zero, are required");
        }
        headings = new double[this.knots.size()];
        headings[0] = this.knots.get(0).sample().pose().getRotation().getRadians();
        for (int i = 1; i < this.knots.size(); ++i) {
            if (!(this.knots.get(i).timeSeconds() > this.knots.get(i - 1).timeSeconds())) {
                throw new IllegalArgumentException("Knot timestamps must be strictly increasing");
            }
            double previous = this.knots.get(i - 1).sample().pose().getRotation().getRadians();
            double current = this.knots.get(i).sample().pose().getRotation().getRadians();
            double delta = Math.atan2(Math.sin(current - previous), Math.cos(current - previous));
            if (Math.abs(delta) >= Math.PI - 1e-10) {
                throw new IllegalArgumentException("Ambiguous heading jump: insert intermediate knots");
            }
            headings[i] = headings[i - 1] + delta;
        }
    }

    @Override
    public double durationSeconds() {
        return knots.get(knots.size() - 1).timeSeconds();
    }

    /** Clamp finite times outside [0, duration] to the corresponding endpoint. */
    @Override
    public ReferenceSample sample(double timeSeconds) {
        if (!Double.isFinite(timeSeconds)) {
            throw new IllegalArgumentException("Sample time must be finite");
        }
        if (timeSeconds <= 0.0) return knots.get(0).sample();
        if (timeSeconds >= durationSeconds()) return knots.get(knots.size() - 1).sample();
        int low = 0;
        int high = knots.size() - 1;
        while (high - low > 1) {
            int mid = (low + high) >>> 1;
            if (knots.get(mid).timeSeconds() <= timeSeconds) low = mid;
            else high = mid;
        }
        Knot left = knots.get(low);
        Knot right = knots.get(high);
        double duration = right.timeSeconds() - left.timeSeconds();
        double u = (timeSeconds - left.timeSeconds()) / duration;
        ReferenceSample a = left.sample();
        ReferenceSample b = right.sample();
        double[] x = interpolate(a.pose().getX(), a.vx(), a.ax(), b.pose().getX(), b.vx(), b.ax(), duration, u);
        double[] y = interpolate(a.pose().getY(), a.vy(), a.ay(), b.pose().getY(), b.vy(), b.ay(), duration, u);
        double[] h = interpolate(headings[low], a.omega(), a.alpha(), headings[high], b.omega(), b.alpha(), duration, u);
        return new ReferenceSample(new Pose2d(x[0], y[0], Rotation2d.fromRadians(h[0])),
                x[1], y[1], h[1], x[2], y[2], h[2]);
    }

    private static double[] interpolate(double p0, double v0, double a0,
            double p1, double v1, double a1, double duration, double u) {
        double c0 = p0;
        double c1 = v0 * duration;
        double c2 = 0.5 * a0 * duration * duration;
        double d0 = p1 - c0 - c1 - c2;
        double d1 = v1 * duration - c1 - 2.0 * c2;
        double d2 = a1 * duration * duration - 2.0 * c2;
        double c3 = 10.0 * d0 - 4.0 * d1 + 0.5 * d2;
        double c4 = -15.0 * d0 + 7.0 * d1 - d2;
        double c5 = 6.0 * d0 - 3.0 * d1 + 0.5 * d2;
        double p = ((((c5 * u + c4) * u + c3) * u + c2) * u + c1) * u + c0;
        double v = ((((5.0 * c5 * u + 4.0 * c4) * u + 3.0 * c3) * u + 2.0 * c2) * u + c1) / duration;
        double a = (((20.0 * c5 * u + 12.0 * c4) * u + 6.0 * c3) * u + 2.0 * c2) / (duration * duration);
        return new double[] {p, v, a};
    }
}
