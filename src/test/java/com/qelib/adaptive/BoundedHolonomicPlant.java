package com.qelib.adaptive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Deterministic chassis-level plant for algorithm tests. It bounds vector acceleration and angular
 * acceleration, and integrates at 5 ms. It does NOT model swerve steering, motor current, traction,
 * robot body contacts, or sensor firmware. Those require the later full-robot simulation layer.
 */
final class BoundedHolonomicPlant {
  private Pose2d truePose;
  private double vx;
  private double vy;
  private double omega;
  private boolean translationBlocked;
  private final double linearAcceleration;
  private final double angularAcceleration;

  BoundedHolonomicPlant(Pose2d initialPose) {
    this(initialPose, 2.5, 7.0);
  }

  BoundedHolonomicPlant(Pose2d initialPose, double linearAcceleration, double angularAcceleration) {
    truePose = initialPose;
    this.linearAcceleration = linearAcceleration;
    this.angularAcceleration = angularAcceleration;
  }

  Pose2d truePose() { return truePose; }

  ChassisSpeeds measuredRobotSpeeds() {
    return ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, truePose.getRotation());
  }

  void setTranslationBlocked(boolean blocked) {
    translationBlocked = blocked;
    if (blocked) { vx = 0; vy = 0; }
  }

  void shove(double dx, double dy, double dHeading) {
    truePose = new Pose2d(truePose.getX() + dx, truePose.getY() + dy,
        truePose.getRotation().plus(Rotation2d.fromRadians(dHeading)));
  }

  void step(ChassisSpeeds robotCommand, double dt) {
    int substeps = (int) Math.ceil(dt / 0.005);
    double h = dt / substeps;
    for (int i = 0; i < substeps; i++) {
      double c = truePose.getRotation().getCos();
      double s = truePose.getRotation().getSin();
      double targetVx = robotCommand.vxMetersPerSecond * c - robotCommand.vyMetersPerSecond * s;
      double targetVy = robotCommand.vxMetersPerSecond * s + robotCommand.vyMetersPerSecond * c;
      double dx = targetVx - vx;
      double dy = targetVy - vy;
      double difference = Math.hypot(dx, dy);
      double ratio = difference > linearAcceleration * h ? linearAcceleration * h / difference : 1;
      double nextVx = translationBlocked ? 0 : vx + dx * ratio;
      double nextVy = translationBlocked ? 0 : vy + dy * ratio;
      double nextOmega = omega + Math.max(-angularAcceleration * h,
          Math.min(angularAcceleration * h, robotCommand.omegaRadiansPerSecond - omega));
      truePose = new Pose2d(truePose.getX() + 0.5 * (vx + nextVx) * h,
          truePose.getY() + 0.5 * (vy + nextVy) * h,
          truePose.getRotation().plus(Rotation2d.fromRadians(0.5 * (omega + nextOmega) * h)));
      vx = nextVx;
      vy = nextVy;
      omega = nextOmega;
    }
  }
}
