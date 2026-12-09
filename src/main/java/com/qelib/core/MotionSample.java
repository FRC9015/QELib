package com.qelib.core;

import java.util.Objects;

/** Nominal field-relative pose and derivatives. alpha is angular acceleration, not clock rate. */
public record MotionSample(
    Pose2 pose, double vx, double vy, double omega, double ax, double ay, double alpha) {
  public MotionSample {
    Objects.requireNonNull(pose, "pose");
    if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)
        || !Double.isFinite(ax) || !Double.isFinite(ay) || !Double.isFinite(alpha)) {
      throw new IllegalArgumentException("Motion sample derivatives must be finite");
    }
  }
}
