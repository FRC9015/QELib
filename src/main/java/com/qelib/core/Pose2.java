package com.qelib.core;

/** Field-relative planar pose in meters and radians; contains no platform geometry types. */
public record Pose2(double xMeters, double yMeters, double headingRadians) {
  public Pose2 {
    if (!Double.isFinite(xMeters) || !Double.isFinite(yMeters)
        || !Double.isFinite(headingRadians)) {
      throw new IllegalArgumentException("Pose must be finite");
    }
  }
}
