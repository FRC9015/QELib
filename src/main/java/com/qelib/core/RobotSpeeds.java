package com.qelib.core;

/** Robot-relative planar velocity in meters/second and radians/second. */
public record RobotSpeeds(
    double vxMetersPerSecond, double vyMetersPerSecond, double omegaRadiansPerSecond) {
  public RobotSpeeds {
    if (!Double.isFinite(vxMetersPerSecond) || !Double.isFinite(vyMetersPerSecond)
        || !Double.isFinite(omegaRadiansPerSecond)) {
      throw new IllegalArgumentException("Speeds must be finite");
    }
  }

  public RobotSpeeds() { this(0.0, 0.0, 0.0); }

  public static RobotSpeeds fromFieldRelativeSpeeds(
      double fieldVx, double fieldVy, double omega, double headingRadians) {
    if (!Double.isFinite(headingRadians)) {
      throw new IllegalArgumentException("Heading must be finite");
    }
    double cos = Math.cos(headingRadians);
    double sin = Math.sin(headingRadians);
    return new RobotSpeeds(fieldVx * cos + fieldVy * sin,
        -fieldVx * sin + fieldVy * cos, omega);
  }
}
