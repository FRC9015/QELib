package com.qelib.adaptive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/** Analytic fixture, independently evaluated instead of reusing the production interpolator. */
final class TestMotionReferences {
  private TestMotionReferences() {}

  static MotionReference restToRest(double x, double y, double startHeading,
      double headingChange, double duration) {
    return new MotionReference() {
      @Override
      public double durationSeconds() { return duration; }

      @Override
      public ReferenceSample sample(double timeSeconds) {
        double u = Math.max(0, Math.min(1, timeSeconds / duration));
        double s = u * u * u * (10 + u * (-15 + 6 * u));
        double ds = 30 * u * u * (1 - u) * (1 - u) / duration;
        double dds = (60 * u - 180 * u * u + 120 * u * u * u) / (duration * duration);
        return new ReferenceSample(
            new Pose2d(x * s, y * s, Rotation2d.fromRadians(startHeading + headingChange * s)),
            x * ds, y * ds, headingChange * ds, x * dds, y * dds, headingChange * dds);
      }
    };
  }
}
