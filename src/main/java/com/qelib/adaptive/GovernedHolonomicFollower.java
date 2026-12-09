package com.qelib.adaptive;

import com.qelib.core.GovernedFollower;
import com.qelib.core.MotionSample;
import com.qelib.core.Pose2;
import com.qelib.core.RobotSpeeds;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Objects;

/**
 * WPILib 2026 type adapter for the platform-independent governed follower.
 *
 * <p>All control math lives in {@link GovernedFollower}; this class only maps configuration,
 * references, poses and velocity types. Keep this adapter behind a year/platform integration boundary.
 *
 * <p>Scope: continuous stop-at-end motion with known pose and an unobstructed tracking corridor.
 * No obstacle sensing, replanning, module/current feasibility or localization quality checks are
 * implemented. Clock holding does not stop pose feedback. Call reset before every run.
 */
public final class GovernedHolonomicFollower {
  public record Config(
      double translationKp,
      double headingKp,
      double maxLinearSpeedMetersPerSecond,
      double maxAngularSpeedRadiansPerSecond,
      double maxLinearAccelerationMetersPerSecondSq,
      double maxAngularAccelerationRadiansPerSecondSq,
      double positionToleranceMeters,
      double headingToleranceRadians,
      double linearVelocityToleranceMetersPerSecond,
      double angularVelocityToleranceRadiansPerSecond,
      double settleTimeSeconds) {
    public Config {
      // Delegate validation to the same configuration used by the pure controller.
      new GovernedFollower.Config(translationKp, headingKp,
          maxLinearSpeedMetersPerSecond, maxAngularSpeedRadiansPerSecond,
          maxLinearAccelerationMetersPerSecondSq, maxAngularAccelerationRadiansPerSecondSq,
          positionToleranceMeters, headingToleranceRadians,
          linearVelocityToleranceMetersPerSecond, angularVelocityToleranceRadiansPerSecond,
          settleTimeSeconds);
    }

    private GovernedFollower.Config toCore() {
      return new GovernedFollower.Config(translationKp, headingKp,
          maxLinearSpeedMetersPerSecond, maxAngularSpeedRadiansPerSecond,
          maxLinearAccelerationMetersPerSecondSq, maxAngularAccelerationRadiansPerSecondSq,
          positionToleranceMeters, headingToleranceRadians,
          linearVelocityToleranceMetersPerSecond, angularVelocityToleranceRadiansPerSecond,
          settleTimeSeconds);
    }
  }

  /**
   * governedReference contains retimed feedforward derivatives before feedback and output limiting.
   * Its accelerations are telemetry, not guaranteed achieved accelerations or motor-force requests.
   * settled is latched for this run. A settled output is zero.
   */
  public record Output(
      ChassisSpeeds robotRelativeSpeeds,
      double virtualTimeSeconds,
      double rate,
      boolean settled,
      ReferenceSample governedReference) {}

  private final GovernedFollower core;

  public GovernedHolonomicFollower(
      MotionReference reference, ReferenceGovernor governor, Config config) {
    Objects.requireNonNull(reference, "reference");
    Objects.requireNonNull(config, "config");
    core = new GovernedFollower(new com.qelib.core.MotionReference() {
      @Override
      public double durationSeconds() { return reference.durationSeconds(); }

      @Override
      public MotionSample sample(double timeSeconds) {
        ReferenceSample sample = Objects.requireNonNull(reference.sample(timeSeconds), "sample");
        return new MotionSample(toCore(sample.pose()), sample.vx(), sample.vy(), sample.omega(),
            sample.ax(), sample.ay(), sample.alpha());
      }
    }, governor, config.toCore());
  }

  /** Seed command history from actual measured velocity; initial overspeed is rejected by the core. */
  public void reset(Pose2d currentPose, ChassisSpeeds measuredRobotSpeeds) {
    core.reset(toCore(currentPose), toCore(measuredRobotSpeeds));
  }

  public Output update(
      Pose2d currentPose,
      ChassisSpeeds measuredRobotSpeeds,
      double dtSeconds,
      double externalRateCap) {
    GovernedFollower.Output output = core.update(
        toCore(currentPose), toCore(measuredRobotSpeeds), dtSeconds, externalRateCap);
    RobotSpeeds speeds = output.robotRelativeSpeeds();
    MotionSample sample = output.governedReference();
    Pose2 pose = sample.pose();
    ReferenceSample governed = new ReferenceSample(
        new Pose2d(pose.xMeters(), pose.yMeters(), Rotation2d.fromRadians(pose.headingRadians())),
        sample.vx(), sample.vy(), sample.omega(), sample.ax(), sample.ay(), sample.alpha());
    return new Output(new ChassisSpeeds(speeds.vxMetersPerSecond(), speeds.vyMetersPerSecond(),
        speeds.omegaRadiansPerSecond()), output.virtualTimeSeconds(), output.rate(),
        output.settled(), governed);
  }

  public Output update(Pose2d pose, ChassisSpeeds measuredRobotSpeeds, double dtSeconds) {
    return update(pose, measuredRobotSpeeds, dtSeconds, 1.0);
  }

  private static Pose2 toCore(Pose2d pose) {
    Objects.requireNonNull(pose, "pose");
    return new Pose2(pose.getX(), pose.getY(), pose.getRotation().getRadians());
  }

  private static RobotSpeeds toCore(ChassisSpeeds speeds) {
    Objects.requireNonNull(speeds, "speeds");
    return new RobotSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond,
        speeds.omegaRadiansPerSecond);
  }
}
