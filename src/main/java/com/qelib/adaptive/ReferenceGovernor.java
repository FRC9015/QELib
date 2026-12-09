package com.qelib.adaptive;

/**
 * Experimental tracking-error governor for a trajectory's virtual clock.
 *
 * <p>This is a heuristic reference-timing policy, not a collision-avoidance controller. Error
 * thresholds and the external cap set a target rate: rate slew limits mean the clock can continue
 * advancing while slowing down. Holding this clock does not stop pose feedback or the drivetrain.
 * Instances are mutable and intended for one control-loop thread and one follower.
 */
public final class ReferenceGovernor {
  public record Config(
      double softPositionMeters,
      double hardPositionMeters,
      double softHeadingRadians,
      double hardHeadingRadians,
      double maxRateRisePerSecond,
      double maxRateFallPerSecond,
      double maxDtSeconds) {
    public Config {
      requireFinite(softPositionMeters, "softPositionMeters");
      requireFinite(hardPositionMeters, "hardPositionMeters");
      requireFinite(softHeadingRadians, "softHeadingRadians");
      requireFinite(hardHeadingRadians, "hardHeadingRadians");
      requirePositive(maxRateRisePerSecond, "maxRateRisePerSecond");
      requirePositive(maxRateFallPerSecond, "maxRateFallPerSecond");
      requirePositive(maxDtSeconds, "maxDtSeconds");
      if (softPositionMeters < 0.0 || hardPositionMeters <= softPositionMeters) {
        throw new IllegalArgumentException("Position thresholds require 0 <= soft < hard");
      }
      if (softHeadingRadians < 0.0 || hardHeadingRadians <= softHeadingRadians
          || hardHeadingRadians > Math.PI) {
        throw new IllegalArgumentException("Heading thresholds require 0 <= soft < hard <= pi");
      }
    }
  }

  /** Values after this update; rateDerivative is the finite-step change in rate / dt. */
  public record Step(double virtualTimeSeconds, double rate, double rateDerivative) {}

  private final Config config;
  private double virtualTimeSeconds;
  private double rate;

  public ReferenceGovernor(Config config) {
    this.config = java.util.Objects.requireNonNull(config, "config");
    reset();
  }

  /**
   * Start a new reference at time zero and rate zero. With small tracking error, the clock ramps up
   * without requiring any measured robot motion, including when the first nominal velocity is zero.
   */
  public void reset() {
    virtualTimeSeconds = 0.0;
    rate = 0.0;
  }

  /**
   * Advance the clock using tracking error against its current reference.
   *
   * @param dtSeconds actual controller interval, in (0, configured maxDtSeconds]
   * @param positionErrorMeters nonnegative translation-error magnitude
   * @param headingErrorRadians signed heading error; normalized to the shortest local angle
   * @param externalRateCap target upper bound in [0,1], not an emergency-stop override
   */
  public Step step(
      double dtSeconds,
      double positionErrorMeters,
      double headingErrorRadians,
      double externalRateCap) {
    validateDt(dtSeconds);
    requireFinite(positionErrorMeters, "positionErrorMeters");
    requireFinite(headingErrorRadians, "headingErrorRadians");
    validateCap(externalRateCap);
    if (positionErrorMeters < 0.0) {
      throw new IllegalArgumentException("positionErrorMeters must be nonnegative");
    }
    double headingError = Math.abs(wrapRadians(headingErrorRadians));
    double target = Math.min(externalRateCap,
        Math.min(errorScale(positionErrorMeters, config.softPositionMeters(),
                config.hardPositionMeters()),
            errorScale(headingError, config.softHeadingRadians(), config.hardHeadingRadians())));
    double nextRate = clamp(target,
        Math.max(0.0, rate - config.maxRateFallPerSecond() * dtSeconds),
        Math.min(1.0, rate + config.maxRateRisePerSecond() * dtSeconds));
    // Piecewise-linear rate over this interval, hence trapezoidal integration.
    double nextTime = virtualTimeSeconds + 0.5 * (rate + nextRate) * dtSeconds;
    requireFinite(nextTime, "updated virtual time");
    double derivative = (nextRate - rate) / dtSeconds;
    requireFinite(derivative, "updated rate derivative");
    rate = nextRate;
    virtualTimeSeconds = nextTime;
    return new Step(virtualTimeSeconds, rate, derivative);
  }

  public double virtualTimeSeconds() {
    return virtualTimeSeconds;
  }

  public double rate() {
    return rate;
  }

  public Config config() {
    return config;
  }

  void validateDt(double dtSeconds) {
    requirePositive(dtSeconds, "dtSeconds");
    if (dtSeconds > config.maxDtSeconds()) {
      throw new IllegalArgumentException("Controller interval exceeded configured maxDtSeconds");
    }
  }

  static void validateCap(double cap) {
    requireFinite(cap, "externalRateCap");
    if (cap < 0.0 || cap > 1.0) {
      throw new IllegalArgumentException("externalRateCap must be in [0,1]");
    }
  }

  private static double errorScale(double error, double soft, double hard) {
    if (error <= soft) return 1.0;
    if (error >= hard) return 0.0;
    return (hard - error) / (hard - soft);
  }

  static double wrapRadians(double radians) {
    return Math.atan2(Math.sin(radians), Math.cos(radians));
  }

  static double clamp(double value, double min, double max) {
    return Math.max(min, Math.min(max, value));
  }

  static void requireFinite(double value, String name) {
    if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
  }

  static void requirePositive(double value, String name) {
    requireFinite(value, name);
    if (value <= 0.0) throw new IllegalArgumentException(name + " must be positive");
  }
}
