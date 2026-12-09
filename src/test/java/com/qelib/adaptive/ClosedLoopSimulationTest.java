package com.qelib.adaptive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

/**
 * Closed-loop algorithm tests. The controller is production code; truth advances through an
 * independent acceleration-bounded chassis plant. Normal tests use ideal observed pose/speed;
 * the negative control explicitly separates physically blocked truth from false encoder estimates.
 * These are not full swerve dynamics or collision-avoidance tests.
 */
class ClosedLoopSimulationTest {
  private static final double DT = 0.02;
  private enum Fault { NONE, SIDE_SHOVE, BACKWARD_SHOVE, OBSERVED_STALL, CONFIRMED_STALL, BLIND_SLIP }
  private record Run(boolean settled, double wallSeconds, double virtualSeconds,
      Pose2d truth, Pose2d estimate, double minimumStallRate, double stallPhaseAdvance) {}

  private static Run run(MotionReference reference, Fault fault) {
    var physicalPlant = new BoundedHolonomicPlant(reference.sample(0).pose());
    // The second plant is used only as intentionally wrong odometry for the blind-slip test.
    var odometryPlant = new BoundedHolonomicPlant(reference.sample(0).pose());
    var follower = GovernedHolonomicFollowerTest.controller(reference);
    follower.reset(reference.sample(0).pose(), new ChassisSpeeds());
    double[] previousField = {0, 0, 0};
    GovernedHolonomicFollower.Output out = null;
    double minimumStallRate = 1;
    double phaseAtStall = 0;
    double phaseAtRelease = 0;
    Pose2d estimate = reference.sample(0).pose();
    int i;
    for (i = 0; i < 1500; i++) {
      if (i == 70 && fault == Fault.SIDE_SHOVE) physicalPlant.shove(0, 0.60, 0.18);
      if (i == 70 && fault == Fault.BACKWARD_SHOVE) physicalPlant.shove(-0.65, 0, 0);
      boolean inStall = i >= 60 && i < 160;
      boolean normalStall = fault == Fault.OBSERVED_STALL || fault == Fault.CONFIRMED_STALL;
      physicalPlant.setTranslationBlocked((normalStall && inStall) || (fault == Fault.BLIND_SLIP && i >= 60));
      BoundedHolonomicPlant observedPlant = fault == Fault.BLIND_SLIP ? odometryPlant : physicalPlant;
      estimate = observedPlant.truePose();
      double externalCap = fault == Fault.CONFIRMED_STALL && inStall ? 0 : 1;
      out = follower.update(estimate, observedPlant.measuredRobotSpeeds(), DT, externalCap);
      GovernedHolonomicFollowerTest.assertOutputBounds(out, estimate, previousField);
      if (i == 60) phaseAtStall = out.virtualTimeSeconds();
      if (i == 159) phaseAtRelease = out.virtualTimeSeconds();
      if (inStall) minimumStallRate = Math.min(minimumStallRate, out.rate());
      physicalPlant.step(out.robotRelativeSpeeds(), DT);
      odometryPlant.step(out.robotRelativeSpeeds(), DT);
      if (out.settled()) break;
    }
    return new Run(out.settled(), (i + 1) * DT, out.virtualTimeSeconds(),
        physicalPlant.truePose(), estimate, minimumStallRate, phaseAtRelease - phaseAtStall);
  }

  private static void assertReachedGoal(MotionReference reference, Run run) {
    assertTrue(run.settled(), "Failed to settle within 30 simulated seconds");
    Pose2d goal = reference.sample(reference.durationSeconds()).pose();
    assertTrue(run.truth().getTranslation().getDistance(goal.getTranslation()) <= 0.06,
        "True final position must match the goal");
    assertTrue(Math.abs(goal.getRotation().minus(run.truth().getRotation()).getRadians()) <= 0.05,
        "True final heading must match the goal");
  }

  @Test
  void followsRestToRestTranslationWithIndependentPlant() {
    var reference = TestMotionReferences.restToRest(4, 1, 0, 0, 5);
    assertReachedGoal(reference, run(reference, Fault.NONE));
  }

  @Test
  void followsTranslationAndHeadingChangeTogether() {
    var reference = TestMotionReferences.restToRest(3, 1, 0.3, 1.0, 5);
    assertReachedGoal(reference, run(reference, Fault.NONE));
  }

  @Test
  void completesRotationWithoutTranslation() {
    var reference = TestMotionReferences.restToRest(0, 0, 0, Math.PI / 2, 3);
    assertReachedGoal(reference, run(reference, Fault.NONE));
  }

  @Test
  void recoversFromObservedSidewaysAndHeadingShove() {
    var reference = TestMotionReferences.restToRest(4, 0, 0, 0, 5);
    assertReachedGoal(reference, run(reference, Fault.SIDE_SHOVE));
  }

  @Test
  void recoversFromObservedBackwardShove() {
    var reference = TestMotionReferences.restToRest(4, 0, 0, 0, 5);
    assertReachedGoal(reference, run(reference, Fault.BACKWARD_SHOVE));
  }

  @Test
  void poseErrorSlowsReferenceDuringObservableBlockageThenResumes() {
    var reference = TestMotionReferences.restToRest(4, 0, 0, 0, 5);
    var result = run(reference, Fault.OBSERVED_STALL);
    assertReachedGoal(reference, result);
    assertTrue(result.minimumStallRate() < 0.5,
        "Reference rate should fall when physical progress stops");
    assertTrue(result.stallPhaseAdvance() < 1.5,
        "Virtual phase should advance less than the two-second wall-time blockage");
  }

  @Test
  void supervisorPauseRampsDownAndRestartsWithoutLostGoal() {
    var reference = TestMotionReferences.restToRest(4, 0, 0, 0, 5);
    var result = run(reference, Fault.CONFIRMED_STALL);
    assertReachedGoal(reference, result);
    assertEquals(0, result.minimumStallRate(), 1e-12);
    assertTrue(result.stallPhaseAdvance() < 0.2,
        "Only the bounded deceleration of the virtual clock should advance the reference");
  }

  @Test
  void blindWheelSlipIsNegativeControl_falseEstimatedSuccessDoesNotMeanTrueSuccess() {
    var reference = TestMotionReferences.restToRest(4, 0, 0, 0, 5);
    var result = run(reference, Fault.BLIND_SLIP);
    assertTrue(result.settled(), "Controller can be fooled by plausible but incorrect odometry");
    Pose2d goal = reference.sample(reference.durationSeconds()).pose();
    assertTrue(result.estimate().getTranslation().getDistance(goal.getTranslation()) < 0.06);
    assertTrue(result.truth().getTranslation().getDistance(goal.getTranslation()) > 2.0,
        "This expected negative result documents the need for independent localization/contact evidence");
  }
}
