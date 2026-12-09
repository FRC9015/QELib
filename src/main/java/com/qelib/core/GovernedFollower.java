package com.qelib.core;

import com.qelib.adaptive.ReferenceGovernor;
import java.util.Objects;

/**
 * Platform-independent experimental P-feedback follower using a governed reference clock.
 *
 * <p>Scope: continuous, stop-at-end references, known pose, and an unobstructed tracking corridor.
 * No WPILib dependencies, obstacle detection, replanning, module steering/traction/current limits, or localization quality
 * monitoring is implemented here. Chassis acceleration limits alone do not establish swerve-module
 * feasibility. A recovery supervisor and drivetrain setpoint generator must enforce those contracts.
 *
 * <p>Feedforward and feedback are composed in the field frame. Vector acceleration limiting is also
 * performed in that frame, then output is converted once to robot-relative speeds. Call reset before
 * the first update and whenever beginning a new run. Use one thread per instance.
 */
public final class GovernedFollower {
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
      nonnegative(translationKp, "translationKp");
      nonnegative(headingKp, "headingKp");
      requirePositive(maxLinearSpeedMetersPerSecond,
          "maxLinearSpeedMetersPerSecond");
      requirePositive(maxAngularSpeedRadiansPerSecond,
          "maxAngularSpeedRadiansPerSecond");
      requirePositive(maxLinearAccelerationMetersPerSecondSq,
          "maxLinearAccelerationMetersPerSecondSq");
      requirePositive(maxAngularAccelerationRadiansPerSecondSq,
          "maxAngularAccelerationRadiansPerSecondSq");
      requirePositive(positionToleranceMeters, "positionToleranceMeters");
      requirePositive(headingToleranceRadians, "headingToleranceRadians");
      requirePositive(linearVelocityToleranceMetersPerSecond,
          "linearVelocityToleranceMetersPerSecond");
      requirePositive(angularVelocityToleranceRadiansPerSecond,
          "angularVelocityToleranceRadiansPerSecond");
      nonnegative(settleTimeSeconds, "settleTimeSeconds");
      if (headingToleranceRadians > Math.PI) {
        throw new IllegalArgumentException("headingToleranceRadians must be <= pi");
      }
    }
  }

  /**
   * governedReference contains retimed feedforward derivatives before feedback and output limiting.
   * Its accelerations are telemetry, not guaranteed achieved accelerations or motor force requests.
   * settled is latched for this run. A settled output is zero.
   */
  public record Output(
      RobotSpeeds robotRelativeSpeeds,
      double virtualTimeSeconds,
      double rate,
      boolean settled,
      MotionSample governedReference) {}

  private final MotionReference reference;
  private final ReferenceGovernor governor;
  private final Config config;
  private final double duration;
  private final MotionSample finalSample;
  private boolean initialized;
  private boolean settled;
  private double settledSeconds;
  private double previousFieldVx;
  private double previousFieldVy;
  private double previousOmega;

  public GovernedFollower(
      MotionReference reference, ReferenceGovernor governor, Config config) {
    this.reference = Objects.requireNonNull(reference, "reference");
    this.governor = Objects.requireNonNull(governor, "governor");
    this.config = Objects.requireNonNull(config, "config");
    duration = reference.durationSeconds();
    requirePositive(duration, "reference duration");
    validateSample(reference.sample(0.0));
    finalSample = validateSample(reference.sample(duration));
    if (Math.hypot(finalSample.vx(), finalSample.vy()) > 1e-9
        || Math.abs(finalSample.omega()) > 1e-9) {
      throw new IllegalArgumentException("This follower requires a stop-at-end reference");
    }
  }

  /**
   * Seed the limiter with the measured initial robot velocity, converted to the field frame.
   * Initial speeds must satisfy the configured speed envelope; overspeed recovery belongs to the
   * drivetrain supervisor. This avoids pretending simultaneous hard speed and acceleration limits
   * can both be satisfied by an instantaneous jump from an out-of-envelope initial state.
   */
  public void reset(Pose2 currentPose, RobotSpeeds measuredRobotSpeeds) {
    validatePose(currentPose);
    validateSpeeds(measuredRobotSpeeds);
    if (Math.hypot(measuredRobotSpeeds.vxMetersPerSecond(),
            measuredRobotSpeeds.vyMetersPerSecond()) > config.maxLinearSpeedMetersPerSecond()
        || Math.abs(measuredRobotSpeeds.omegaRadiansPerSecond())
            > config.maxAngularSpeedRadiansPerSecond()) {
      throw new IllegalArgumentException("Initial measured speeds exceed configured speed envelope");
    }
    double heading = currentPose.headingRadians();
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    previousFieldVx = measuredRobotSpeeds.vxMetersPerSecond() * cos
        - measuredRobotSpeeds.vyMetersPerSecond() * sin;
    previousFieldVy = measuredRobotSpeeds.vxMetersPerSecond() * sin
        + measuredRobotSpeeds.vyMetersPerSecond() * cos;
    previousOmega = measuredRobotSpeeds.omegaRadiansPerSecond();
    governor.reset();
    settled = false;
    settledSeconds = 0.0;
    initialized = true;
  }

  public Output update(
      Pose2 currentPose,
      RobotSpeeds measuredRobotSpeeds,
      double dtSeconds,
      double externalRateCap) {
    if (!initialized) throw new IllegalStateException("Call reset before update");
    validatePose(currentPose);
    validateSpeeds(measuredRobotSpeeds);
    validateDt(dtSeconds);
    validateCap(externalRateCap);
    if (settled) {
      return new Output(new RobotSpeeds(), duration, 0.0, true, stoppedReference(finalSample));
    }

    double time = Math.min(duration, governor.virtualTimeSeconds());
    double rate = 0.0;
    double rateDerivative = 0.0;
    if (time < duration) {
      MotionSample before = validateSample(reference.sample(time));
      double positionError = Math.hypot(before.pose().xMeters() - currentPose.xMeters(),
          before.pose().yMeters() - currentPose.yMeters());
      double headingError = wrapRadians(
          before.pose().headingRadians() - currentPose.headingRadians());
      ReferenceGovernor.Step step = governor.step(
          dtSeconds, positionError, headingError, externalRateCap);
      time = Math.min(duration, step.virtualTimeSeconds());
      rate = step.rate();
      rateDerivative = step.rateDerivative();
    }

    boolean terminal = time >= duration;
    MotionSample nominal = terminal ? finalSample : validateSample(reference.sample(time));
    MotionSample governed;
    if (terminal) {
      rate = 0.0;
      governed = stoppedReference(nominal);
    } else {
      governed = validateSample(new MotionSample(nominal.pose(),
          rate * nominal.vx(), rate * nominal.vy(), rate * nominal.omega(),
          rate * rate * nominal.ax() + rateDerivative * nominal.vx(),
          rate * rate * nominal.ay() + rateDerivative * nominal.vy(),
          rate * rate * nominal.alpha() + rateDerivative * nominal.omega()));
    }

    double ex = governed.pose().xMeters() - currentPose.xMeters();
    double ey = governed.pose().yMeters() - currentPose.yMeters();
    double eHeading = wrapRadians(governed.pose().headingRadians()
        - currentPose.headingRadians());
    double fieldVx = governed.vx() + config.translationKp() * ex;
    double fieldVy = governed.vy() + config.translationKp() * ey;
    double omega = governed.omega() + config.headingKp() * eHeading;
    requireFinite(fieldVx, "requested field vx");
    requireFinite(fieldVy, "requested field vy");
    requireFinite(omega, "requested omega");
    double speed = Math.hypot(fieldVx, fieldVy);
    requireFinite(speed, "requested translation speed");
    if (speed > config.maxLinearSpeedMetersPerSecond()) {
      double scale = config.maxLinearSpeedMetersPerSecond() / speed;
      fieldVx *= scale;
      fieldVy *= scale;
    }
    omega = clamp(omega, -config.maxAngularSpeedRadiansPerSecond(),
        config.maxAngularSpeedRadiansPerSecond());

    double maxDeltaV = config.maxLinearAccelerationMetersPerSecondSq() * dtSeconds;
    double maxDeltaOmega = config.maxAngularAccelerationRadiansPerSecondSq() * dtSeconds;
    requireFinite(maxDeltaV, "linear command step limit");
    requireFinite(maxDeltaOmega, "angular command step limit");
    double dvx = fieldVx - previousFieldVx;
    double dvy = fieldVy - previousFieldVy;
    double deltaNorm = Math.hypot(dvx, dvy);
    if (deltaNorm > maxDeltaV) {
      double scale = maxDeltaV / deltaNorm;
      fieldVx = previousFieldVx + dvx * scale;
      fieldVy = previousFieldVy + dvy * scale;
    }
    omega = clamp(omega, previousOmega - maxDeltaOmega,
        previousOmega + maxDeltaOmega);

    boolean withinGoalTolerance = terminal
        && Math.hypot(ex, ey) <= config.positionToleranceMeters()
        && Math.abs(eHeading) <= config.headingToleranceRadians()
        && Math.hypot(measuredRobotSpeeds.vxMetersPerSecond(),
            measuredRobotSpeeds.vyMetersPerSecond()) <= config.linearVelocityToleranceMetersPerSecond()
        && Math.abs(measuredRobotSpeeds.omegaRadiansPerSecond())
            <= config.angularVelocityToleranceRadiansPerSecond();
    settledSeconds = withinGoalTolerance ? settledSeconds + dtSeconds : 0.0;
    // Latching completion must not introduce a velocity discontinuity larger than our rate limits.
    boolean canOutputZero = Math.hypot(previousFieldVx, previousFieldVy) <= maxDeltaV
        && Math.abs(previousOmega) <= maxDeltaOmega;
    if (withinGoalTolerance && settledSeconds >= config.settleTimeSeconds() && canOutputZero) {
      settled = true;
      fieldVx = 0.0;
      fieldVy = 0.0;
      omega = 0.0;
    }
    previousFieldVx = fieldVx;
    previousFieldVy = fieldVy;
    previousOmega = omega;
    RobotSpeeds output = RobotSpeeds.fromFieldRelativeSpeeds(
        fieldVx, fieldVy, omega, currentPose.headingRadians());
    validateSpeeds(output);
    return new Output(output, time, rate, settled, governed);
  }

  public Output update(Pose2 pose, RobotSpeeds measuredRobotSpeeds, double dtSeconds) {
    return update(pose, measuredRobotSpeeds, dtSeconds, 1.0);
  }

  private static MotionSample stoppedReference(MotionSample sample) {
    return new MotionSample(sample.pose(), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  }

  private static MotionSample validateSample(MotionSample sample) {
    Objects.requireNonNull(sample, "reference sample");
    validatePose(sample.pose());
    requireFinite(sample.vx(), "reference vx");
    requireFinite(sample.vy(), "reference vy");
    requireFinite(sample.omega(), "reference omega");
    requireFinite(sample.ax(), "reference ax");
    requireFinite(sample.ay(), "reference ay");
    requireFinite(sample.alpha(), "reference angular acceleration");
    return sample;
  }

  private static void validatePose(Pose2 pose) {
    Objects.requireNonNull(pose, "pose");
    requireFinite(pose.xMeters(), "pose x");
    requireFinite(pose.yMeters(), "pose y");
    requireFinite(pose.headingRadians(), "pose heading");
  }

  private static void validateSpeeds(RobotSpeeds speeds) {
    Objects.requireNonNull(speeds, "speeds");
    requireFinite(speeds.vxMetersPerSecond(), "measured/output vx");
    requireFinite(speeds.vyMetersPerSecond(), "measured/output vy");
    requireFinite(speeds.omegaRadiansPerSecond(), "measured/output omega");
  }

  private static void nonnegative(double value, String name) {
    requireFinite(value, name);
    if (value < 0.0) throw new IllegalArgumentException(name + " must be nonnegative");
  }

  private void validateDt(double dtSeconds) {
    requirePositive(dtSeconds, "dtSeconds");
    if (dtSeconds > governor.config().maxDtSeconds()) {
      throw new IllegalArgumentException("Controller interval exceeded configured maxDtSeconds");
    }
  }

  private static void validateCap(double cap) {
    requireFinite(cap, "externalRateCap");
    if (cap < 0.0 || cap > 1.0) {
      throw new IllegalArgumentException("externalRateCap must be in [0,1]");
    }
  }

  private static double wrapRadians(double radians) {
    return Math.atan2(Math.sin(radians), Math.cos(radians));
  }

  private static double clamp(double value, double min, double max) {
    return Math.max(min, Math.min(max, value));
  }

  private static void requireFinite(double value, String name) {
    if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
  }

  private static void requirePositive(double value, String name) {
    requireFinite(value, name);
    if (value <= 0.0) throw new IllegalArgumentException(name + " must be positive");
  }

}
