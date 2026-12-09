package com.qelib.adaptive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class GovernedHolonomicFollowerTest {
  static GovernedHolonomicFollower.Config config() {
    return new GovernedHolonomicFollower.Config(2.5, 4.0, 2.5, 4.0, 3.0, 8.0,
        0.05, 0.04, 0.08, 0.08, 0.15);
  }

  static GovernedHolonomicFollower controller(MotionReference reference) {
    return new GovernedHolonomicFollower(reference, new ReferenceGovernor(ReferenceGovernorTest.config()), config());
  }

  @Test
  void updateRequiresExplicitReset() {
    var controller = controller(TestMotionReferences.restToRest(2, 0, 0, 0, 3));
    assertThrows(IllegalStateException.class,
        () -> controller.update(new Pose2d(), new ChassisSpeeds(), 0.02, 1));
  }

  @Test
  void retimingDerivativesObeyChainRule() {
    var reference = TestMotionReferences.restToRest(2, 1, 0, 0.6, 4);
    var controller = controller(reference);
    Pose2d pose = reference.sample(0).pose();
    controller.reset(pose, new ChassisSpeeds());
    double previousRate = 0;
    for (int i = 0; i < 60; i++) {
      var result = controller.update(pose, new ChassisSpeeds(), 0.02, i < 35 ? 1 : 0.25);
      ReferenceSample nominal = reference.sample(result.virtualTimeSeconds());
      ReferenceSample scaled = result.governedReference();
      double rateDerivative = (result.rate() - previousRate) / 0.02;
      assertEquals(result.rate() * nominal.vx(), scaled.vx(), 1e-10);
      assertEquals(result.rate() * nominal.vy(), scaled.vy(), 1e-10);
      assertEquals(result.rate() * nominal.omega(), scaled.omega(), 1e-10);
      assertEquals(result.rate() * result.rate() * nominal.ax() + rateDerivative * nominal.vx(), scaled.ax(), 1e-9);
      assertEquals(result.rate() * result.rate() * nominal.ay() + rateDerivative * nominal.vy(), scaled.ay(), 1e-9);
      assertEquals(result.rate() * result.rate() * nominal.alpha() + rateDerivative * nominal.omega(), scaled.alpha(), 1e-9);
      pose = nominal.pose();
      previousRate = result.rate();
    }
  }

  @Test
  void fieldFrameLimitsRemainBoundedAcrossChangingRobotHeading() {
    var reference = TestMotionReferences.restToRest(8, 5, 0, Math.PI, 2);
    var controller = controller(reference);
    var pose = new Pose2d();
    controller.reset(pose, new ChassisSpeeds());
    double[] previousField = {0, 0, 0};
    for (int i = 0; i < 150; i++) {
      pose = new Pose2d(-0.2, -0.15, Rotation2d.fromRadians(i * 0.04));
      var out = controller.update(pose, new ChassisSpeeds(), 0.02, 1);
      assertOutputBounds(out, pose, previousField);
    }
  }

  @Test
  void completionRequiresActualMeasuredRestAndSettlingDwell() {
    var reference = TestMotionReferences.restToRest(0.1, 0, 0, 0, 0.3);
    var controller = controller(reference);
    Pose2d pose = reference.sample(0).pose();
    controller.reset(pose, new ChassisSpeeds());
    GovernedHolonomicFollower.Output out = null;
    for (int i = 0; i < 150; i++) {
      out = controller.update(pose, new ChassisSpeeds(0.2, 0, 0), 0.02, 1);
      assertFalse(out.settled(), "A moving robot must not count as settled");
      pose = reference.sample(out.virtualTimeSeconds()).pose();
    }
    assertEquals(reference.durationSeconds(), out.virtualTimeSeconds(), 1e-12);
    for (int i = 0; i < 7; i++) {
      out = controller.update(pose, new ChassisSpeeds(), 0.02, 1);
      assertFalse(out.settled(), "A single favorable sample must not end the command");
    }
    for (int i = 0; i < 30 && !out.settled(); i++) {
      out = controller.update(pose, new ChassisSpeeds(), 0.02, 1);
    }
    assertTrue(out.settled());
    assertEquals(0, out.robotRelativeSpeeds().vxMetersPerSecond, 0);
    assertEquals(0, out.robotRelativeSpeeds().vyMetersPerSecond, 0);
    assertEquals(0, out.robotRelativeSpeeds().omegaRadiansPerSecond, 0);
  }

  @Test
  void wrongFinalHeadingCannotFinishEvenWithZeroTranslationError() {
    var reference = TestMotionReferences.restToRest(0, 0, 0, Math.PI / 2, 1);
    var controller = controller(reference);
    controller.reset(new Pose2d(), new ChassisSpeeds());
    for (int i = 0; i < 300; i++) {
      var out = controller.update(new Pose2d(), new ChassisSpeeds(), 0.02, 1);
      assertFalse(out.settled());
    }
  }

  @Test
  void headingErrorAcrossPlusMinusPiUsesShortRotation() {
    // A reference with an already-completed orientation demand must turn +2 deg, not -358 deg.
    var reference = TestMotionReferences.restToRest(0, 0, Math.toRadians(-179), 0, 1);
    var controller = controller(reference);
    Pose2d observed = new Pose2d(0, 0, Rotation2d.fromDegrees(179));
    controller.reset(observed, new ChassisSpeeds());
    var out = controller.update(observed, new ChassisSpeeds(), 0.02, 1);
    assertTrue(out.robotRelativeSpeeds().omegaRadiansPerSecond > 0);
    assertTrue(out.robotRelativeSpeeds().omegaRadiansPerSecond < 0.2);
  }

  @Test
  void explicitPauseDoesNotEraseFeedbackErrorCorrection() {
    var reference = TestMotionReferences.restToRest(2, 0, 0, 0, 4);
    var controller = controller(reference);
    Pose2d displaced = new Pose2d(0, 0.25, new Rotation2d());
    controller.reset(displaced, new ChassisSpeeds());
    var out = controller.update(displaced, new ChassisSpeeds(), 0.02, 0);
    assertEquals(0, out.virtualTimeSeconds(), 0);
    assertTrue(out.robotRelativeSpeeds().vyMetersPerSecond < 0);
  }

  @Test
  void invalidPoseSpeedAndOverspeedAreRejected() {
    var controller = controller(TestMotionReferences.restToRest(2, 0, 0, 0, 3));
    assertThrows(IllegalArgumentException.class,
        () -> controller.reset(new Pose2d(), new ChassisSpeeds(3, 0, 0)));
    controller.reset(new Pose2d(), new ChassisSpeeds());
    assertThrows(IllegalArgumentException.class,
        () -> controller.update(new Pose2d(Double.NaN, 0, new Rotation2d()), new ChassisSpeeds(), 0.02, 1));
    assertThrows(IllegalArgumentException.class,
        () -> controller.update(new Pose2d(), new ChassisSpeeds(0, Double.POSITIVE_INFINITY, 0), 0.02, 1));
  }

  @Test
  void movingEndpointReferenceIsExplicitlyUnsupported() {
    MotionReference movingEnd = new MotionReference() {
      public double durationSeconds() { return 1; }
      public ReferenceSample sample(double t) {
        return new ReferenceSample(new Pose2d(t, 0, new Rotation2d()), 1, 0, 0, 0, 0, 0);
      }
    };
    assertThrows(IllegalArgumentException.class, () -> controller(movingEnd));
  }

  /** Checks field-vector limits; separately clamping x and y would fail the norm assertions. */
  static void assertOutputBounds(GovernedHolonomicFollower.Output out, Pose2d pose,
      double[] previousField) {
    var command = out.robotRelativeSpeeds();
    assertTrue(Double.isFinite(command.vxMetersPerSecond));
    assertTrue(Double.isFinite(command.vyMetersPerSecond));
    assertTrue(Double.isFinite(command.omegaRadiansPerSecond));
    assertTrue(Math.hypot(command.vxMetersPerSecond, command.vyMetersPerSecond) <= 2.5 + 1e-9);
    assertTrue(Math.abs(command.omegaRadiansPerSecond) <= 4 + 1e-9);
    double c = pose.getRotation().getCos();
    double s = pose.getRotation().getSin();
    double vx = c * command.vxMetersPerSecond - s * command.vyMetersPerSecond;
    double vy = s * command.vxMetersPerSecond + c * command.vyMetersPerSecond;
    assertTrue(Math.hypot(vx - previousField[0], vy - previousField[1]) <= 3 * 0.02 + 1e-9);
    assertTrue(Math.abs(command.omegaRadiansPerSecond - previousField[2]) <= 8 * 0.02 + 1e-9);
    previousField[0] = vx;
    previousField[1] = vy;
    previousField[2] = command.omegaRadiansPerSecond;
  }
}
